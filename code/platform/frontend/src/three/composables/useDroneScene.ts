import * as THREE from 'three'
import { nextTick, onBeforeUnmount, ref, shallowRef, watch, type Ref } from 'vue'
import { useThreeView } from '@/three/composables/useThreeView'
import { buildCorridorScene, createTrail } from '@/three/scenes/platform'
import { createRobotActor, type RobotActor } from '@/three/robotActor'
import { TrackHeading } from '@/three/fpv'
import { PosGuard } from '@/three/telemetry'
import {
  applyViewFeel,
  buildReplicaScene,
  isSplatPresenting,
  MESH_VIEW_FEEL,
  replicaViewPreset,
  type ReplicaScene,
} from '@/three/scenes/replica'
import { createRoofReference, heightBandColor, type RoofRef } from '@/three/roofReference'
import { installTravelScroll } from '@/three/sceneViewpoints'
import type { MeshInfo, SplatInfo } from '@/three/sceneOptions'

/**
 * 无人机 3D 场景 + 机体/轨迹叠加（M3′：回放视图用；训练配置/场景管理用 useScenePreview）。
 * 走廊与 Replica 两套独立场景（票据 15），位姿低通插值 + 双轨迹线互不污染。
 */
export type DroneSceneMode = 'corridor' | 'replica'

export interface Enu {
  e: number
  n: number
  u: number
}

export function useDroneScene(container: Ref<HTMLElement | null>, mode: Ref<DroneSceneMode>) {
  const view = useThreeView(container)
  const replicaOk = ref<boolean | null>(null)
  const fps = ref(0)
  const follow = ref(true) // 票34：回放跟随机体（judge 实锤：固定机位下机体出画不可辨）
  // 票84b:当前实景包围盒(行程滚轮步长自适应基准)
  const sceneBbox = shallowRef<THREE.Box3 | null>(null)

  // 机体真模型（票34）：回放任务均为无人机链路（票40 已剔除无遥测 kind），固定 x500；
  // 朝向/俯仰与监控同口径（轨迹航向 + 爬升角推算），机体 layer 1 防 FPV 场景自遮挡
  let actor: RobotActor | null = null
  const trackHeading = new TrackHeading()
  let trailCorridor: ReturnType<typeof createTrail> | null = null
  let trailReplica: ReturnType<typeof createTrail> | null = null
  let replica: ReplicaScene | null = null
  let roofLayer: ReturnType<typeof createRoofReference> | null = null
  // 票64:当前场景屋顶参照(meta.physics.obb.roof_m);HUD/图例读数同源
  const roofInfo = shallowRef<RoofRef | null>(null)
  // 票49：句柄外露（回放视图呈现切换需要 setPresent/loadSplat）
  const replicaHandle = shallowRef<ReplicaScene | null>(null)
  const posGuard = new PosGuard()
  const followTarget = new THREE.Vector3()
  let followInited = false

  /** 票据 29：切换 Replica 实景资产（回放按任务场景换 glb 即换景），轨迹随场景重置。
   *  票49：带 splat 信息时回放同样可切 splat 呈现。
   *  票64：带 roof 参照（meta.physics.obb）时挂屋顶参考面+轨迹按高染色。 */
  async function selectReplica(url: string, splat?: SplatInfo, mesh?: MeshInfo, roof?: RoofRef | null,
                               groundZ?: number | null, ground?: string | null): Promise<void> {
    await nextTick()
    const renderer = view.renderer.value
    if (!renderer) return
    trailReplica?.reset()
    roofLayer?.dispose()
    roofLayer = null
    roofInfo.value = roof ?? null
    replica?.dispose()
    replica = buildReplicaScene(renderer, url, splat, mesh, groundZ ?? null, ground ?? null)
    replicaHandle.value = replica
    trailReplica = createTrail(replica.scene, {
      renderer: view.renderer,
      // 票64:高度染色仅 roof 场景启用(0..2×roof 色带,超顶暖色)
      colorFor: roof ? (p, out) => heightBandColor(p.y, roof.roofM, out) : undefined,
    })
    if (roof) roofLayer = createRoofReference(replica.scene, roof)
    const bbox = await replica.load()
    sceneBbox.value = bbox
    replicaOk.value = bbox !== null
    if (bbox && mode.value === 'replica') applyCamera('replica')
  }

  const enuToScene = (p: Enu) => new THREE.Vector3(p.e, p.u, -p.n)
  const lerpTarget: Enu = { e: 0, n: 0, u: 0 }
  const lerpCurrent: Enu = { e: 0, n: 0, u: 0 }
  let lerpHas = false

  function applyCamera(m: DroneSceneMode) {
    const cam = view.camera.value
    const ctl = view.controls.value
    const r = view.renderer.value
    if (!cam || !ctl || !r) return
    if (m === 'corridor') {
      applyViewFeel(cam, ctl, MESH_VIEW_FEEL) // 票49：走廊还原广角/极角
      ctl.target.set(0, 0, -100)
      cam.position.set(30, 150, -45)
      ctl.minDistance = 10
      ctl.maxDistance = 400
      r.toneMappingExposure = 1.05
    } else if (replica) {
      // 票49 present-aware 取景：splat 就绪用楼心预设+照片感手感，重应用不再拽回 mesh 陡俯视
      // 票51：手感取 replica.viewFeel（纯 splat 场景按 bbox 派生，不再借用南楼常量）
      const splat = isSplatPresenting(replica)
      applyViewFeel(cam, ctl, splat ? replica.viewFeel : MESH_VIEW_FEEL)
      const preset = replicaViewPreset(replica)
      ctl.target.copy(preset.target)
      cam.position.copy(preset.position)
      r.toneMappingExposure = 1.28
    }
  }

  /** 推一个新位姿目标（实时样本或回放样本）；渲染帧内做低通插值。
   * 带 t 时过野值护栏（票34：>60m/s 位置跳变丢弃，机体原地保持）。
   * opts.segBreak（票68）：段间交接（新轨迹实例首样本）——机体 snap 到新出生点、
   * 轨迹断线（不与上一实例连成 dive 线），不做低通滑翔。
   * opts.snapAfterGap（票68 续）：本次 snap 是交棒爬升收敛点——断线处若离上段末点
   * 远（省略爬升段的水平分量，实测可达 101m），虚线直连补连续性。
   * 票68 续二：轨迹改为按样本推入（原每帧推入，160fps 下 1200 点环形只留 ~8s，
   * 旧轨迹被冲掉）；断线/虚线消费内联在样本时刻。 */
  function pushSample(p: Enu, t = 0, opts: { segBreak?: boolean; snapAfterGap?: boolean } = {}) {
    if (t > 0 && !posGuard.accept(t, p)) return
    const scenePos = enuToScene(p)
    const trail = mode.value === 'corridor' ? trailCorridor : trailReplica
    if (opts.segBreak) {
      trackHeading.reset(scenePos)
      if (opts.snapAfterGap && trail) {
        const from = trail.lastPoint()
        if (from && from.distanceTo(scenePos) > 15) trail.connect(from, scenePos)
      }
      trail?.break()
    }
    if (!lerpHas || opts.segBreak) {
      lerpCurrent.e = p.e
      lerpCurrent.n = p.n
      lerpCurrent.u = p.u
      lerpHas = true
    }
    lerpTarget.e = p.e
    lerpTarget.n = p.n
    lerpTarget.u = p.u
    trail?.push(scenePos)
  }

  function resetTrails() {
    trailCorridor?.reset()
    trailReplica?.reset()
    lerpHas = false
    trackHeading.reset(new THREE.Vector3(0, 0, 0))
    posGuard.reset()
    followInited = false
  }

  /** 票34：回放相机平滑跟随机体（平移保持用户轨道偏移，可随时关闭）。
   * 距离向机型级期望值收敛（复用监控口径）；单帧位移钳制 25m：即便护栏放过异常样本，相机也不瞬移。 */
  function stepFollow(pos: THREE.Vector3, dt: number) {
    const cam = view.camera.value
    const ctl = view.controls.value
    if (!cam || !ctl) return
    if (!followInited) {
      ctl.target.copy(pos)
      followInited = true
      return
    }
    followTarget.lerpVectors(ctl.target, pos, 0.12)
    let dx = followTarget.x - ctl.target.x
    let dy = followTarget.y - ctl.target.y
    let dz = followTarget.z - ctl.target.z
    const jump = Math.hypot(dx, dy, dz)
    if (jump > 25) {
      const k = 25 / jump
      dx *= k
      dy *= k
      dz *= k
    }
    ctl.target.set(ctl.target.x + dx, ctl.target.y + dy, ctl.target.z + dz)
    cam.position.x += dx
    cam.position.y += dy
    cam.position.z += dz
    // 距离收敛：跟随不改变取景关系时仍可能是场景级远景，向机体级近景收
    const dir = tmpDist.copy(cam.position).sub(ctl.target)
    const want = mode.value === 'replica' ? 7 : 20
    const d = dir.length() || 1
    const next = d + (want - d) * Math.min(1, dt * 2.5)
    cam.position.copy(ctl.target).addScaledVector(dir.divideScalar(d), next)
  }
  const tmpDist = new THREE.Vector3()

  void (async () => {
    await nextTick()
    const scene = view.scene.value
    const renderer = view.renderer.value
    if (!scene || !renderer) return
    buildCorridorScene(scene)
    view.camera.value?.layers.enable(1) // 票34：机体模型层（本视图无 FPV，统一口径）
    view.camera.value?.layers.enable(2) // 票47：轨迹线层（本视图无 FPV，主相机需开 layer 2 才见轨迹）
    actor = createRobotActor(scene, 'x500')
    trailCorridor = createTrail(scene, { renderer: view.renderer })

    replica = buildReplicaScene(renderer)
    replicaHandle.value = replica
    trailReplica = createTrail(replica.scene, { renderer: view.renderer })
    void replica.load().then((bbox) => {
      replicaOk.value = bbox !== null
      if (bbox && mode.value === 'replica') applyCamera('replica')
    })

    view.setRenderHook((r2) => {
      const sc = mode.value === 'replica' && replica ? replica.scene : scene
      if (sc) r2.render(sc, view.camera.value!)
    })
    applyCamera(mode.value)

    const k = 0.12
    view.onFrame((dt) => {
      if (!actor) return
      lerpCurrent.e += (lerpTarget.e - lerpCurrent.e) * k
      lerpCurrent.n += (lerpTarget.n - lerpCurrent.n) * k
      lerpCurrent.u += (lerpTarget.u - lerpCurrent.u) * k
      const pos = enuToScene(lerpCurrent)
      trackHeading.push(pos, dt) // 航向 + 爬升俯仰推算（票34，与监控同口径）
      actor.setPose(pos, trackHeading.headingDeg(), trackHeading.pitchRad())
      if (follow.value) stepFollow(pos, dt)
      // 票68 续二:轨迹推入已移到 pushSample(按样本);帧循环只做插值/机体/跟随
    })

    let frames = 0
    let acc = 0
    view.onFrame((dt) => {
      frames += 1
      acc += dt
      if (acc >= 0.5) {
        fps.value = Math.round(frames / acc)
        frames = 0
        acc = 0
      }
    })
  })()

  watch(mode, (m) => {
    applyCamera(m)
    resetTrails()
    if (m === 'corridor') {
      // 票64:走廊无屋顶参照语义,切回时清参考面与图例状态
      roofLayer?.dispose()
      roofLayer = null
      roofInfo.value = null
    }
  })

  // 票97 追加:机体 actor 随渲染场景走——走廊与 replica 两套独立场景只画当前一套,
  // actor 恒挂走廊场景时 replica 实景下机体不入画(用户实测「模型没加载」根因)。
  watch([mode, replicaHandle], () => {
    const target = mode.value === 'replica' && replica ? replica.scene : view.scene.value
    if (target) actor?.attachTo(target)
  })

  // 票84b:行程滚轮(Sketchfab 手感;走廊/replica 同一套,场景级 bbox 喂步长)——
  // renderer 就绪才挂(容器装载是异步的,setup 时可能尚无画布)
  let removeTravelScroll: (() => void) | null = null
  watch(view.renderer, (r) => {
    removeTravelScroll?.()
    removeTravelScroll = null
    const ctl = view.controls.value
    if (!r || !ctl) return
    removeTravelScroll = installTravelScroll(r.domElement, ctl, () => {
      const cam = view.camera.value
      if (!cam || !ctl) return null
      return { camera: cam, controls: ctl, bounds: sceneBbox.value }
    })
  })

  onBeforeUnmount(() => {
    removeTravelScroll?.()
    view.setRenderHook(null)
    actor?.dispose()
    actor = null
    roofLayer?.dispose()
    roofLayer = null
    replica?.dispose()
    replica = null
  })

  return { view, replicaOk, fps, follow, pushSample, resetTrails, selectReplica, replicaHandle, roofInfo, sceneBbox }
}

import * as THREE from 'three'
import { nextTick, onBeforeUnmount, ref, shallowRef, watch, type Ref } from 'vue'
import { useThreeView } from '@/three/composables/useThreeView'
import { buildCorridorScene } from '@/three/scenes/platform'
import {
  applyViewFeel,
  buildReplicaScene,
  isSplatPresenting,
  MESH_VIEW_FEEL,
  replicaViewPreset,
  type ReplicaScene,
} from '@/three/scenes/replica'
import { presentMode, type PresentMode } from '@/three/scenes/presentMode'
import { createCollisionLayer, loadSavedCollisionMode, type CollisionLayer, type CollisionStyle } from '@/three/collisionLayer'
import { createWorldAxesGizmo, loadSavedWorldAxes } from '@/three/worldAxesGizmo'
import {
  buildViewpointMarkers,
  installTravelScroll,
  makeCameraTween,
  relaxOrbitRange,
  updateMarkerScale,
  viewpointFlyPose,
  type MarkerScaleOpts,
  type SceneViewpoint,
} from '@/three/sceneViewpoints'
import type { CollisionManifestDTO } from '@/api/client'
import type { MeshInfo, SplatInfo } from '@/three/sceneOptions'

/**
 * 静态场景预览（M3′ 视图接线：训练配置 3D 预览 / 场景管理详情 / 航线编辑器 3D 侧）。
 * 复用票据 14/15 的走廊程序化场景与 Replica glb 场景，仅俯视轨道相机，不带 FPV/小地图。
 * 3D 效果冻结（票据 16），本组合式函数只做「选场景 → 渲染」接线。
 */
export type PreviewMode = 'corridor' | 'replica'

export function useScenePreview(
  container: Ref<HTMLElement | null>,
  mode: Ref<PreviewMode>,
  opts: {
    corridorCamera?: { target: [number, number, number]; position: [number, number, number] }
    /** 票92:观察点编号牌缩放档(编辑器传小档——大场景全景下默认档牌径达 8m 遮航线)。 */
    markerScale?: MarkerScaleOpts
  } = {},
) {
  const view = useThreeView(container)
  const replicaOk = ref<boolean | null>(null)
  const fps = ref(0)
  // 票据 46：当前实景包围盒（x/z 居中、地面 y=0，replica.load 产物）——编辑器 fit 全景 / 2D 俯视底图共用
  const sceneBbox = shallowRef<THREE.Box3 | null>(null)

  let replica: ReplicaScene | null = null
  let loadSeq = 0 // 票56:装载序号守卫(与 MonitorView 同形;装载中切景旧结果不得回写)

  // —— 票52:碰撞图层随预览复用(编辑器/训练配置/场景管理共享)。场景 id 取 glb 文件名
  // (scene_assets 的 glb 均以场景名命名);换景重建实例,开着则自动重挂。
  // 票64:跨会话/跨场景记忆(与监控页同 key),首次无记录默认半透明开。 ——
  const collisionMode = ref<'off' | CollisionStyle>(loadSavedCollisionMode())
  const collisionManifest = ref<CollisionManifestDTO | null>(null)
  let collision: CollisionLayer | null = null

  // —— 票83:世界轴 gizmo 开关(红=Y竖直/蓝=X/绿=Z,原点,恒显透建筑)。
  // 长度按当前场景 bbox 对角自适应;localStorage 记忆,缺省关。 ——
  const worldAxes = ref<boolean>(loadSavedWorldAxes())
  let gizmo: ReturnType<typeof createWorldAxesGizmo> | null = null
  function attachGizmo(bbox: THREE.Box3 | null): void {
    const sc = getActiveScene()
    if (!sc) return
    gizmo?.parent?.remove(gizmo)
    const diag = bbox ? bbox.min.distanceTo(bbox.max) : 20
    gizmo = createWorldAxesGizmo(Math.min(15, Math.max(2, diag * 0.3)))
    gizmo.visible = worldAxes.value
    sc.add(gizmo)
  }
  function setWorldAxes(v: boolean): void {
    worldAxes.value = v
    try {
      localStorage.setItem('sim2real.world-gizmo', v ? '1' : '0')
    } catch { /* 隐私模式等:仅会话内生效 */ }
    if (gizmo) gizmo.visible = v
  }

  // —— 票84:场景观察点——节点上屏(marker sprite)+列表点击 fly-to+双击模型面聚焦。
  // 场景局部 ENU 点经 modelMatrix 落位;换景重挂(同 attachGizmo);双击=orbit target
  // 移到命中点(相机原位),隧道内即可环绕/放大。 ——
  const viewpoints = shallowRef<SceneViewpoint[]>([])
  let markerGroup: THREE.Group | null = null
  function attachViewpoints(): void {
    const rep = replica
    markerGroup?.parent?.remove(markerGroup)
    markerGroup = null
    if (!rep || !viewpoints.value.length) return
    markerGroup = buildViewpointMarkers(viewpoints.value, rep.modelMatrix)
    rep.scene.add(markerGroup)
  }
  function setViewpoints(list: SceneViewpoint[]): void {
    viewpoints.value = list
    attachViewpoints()
  }
  const tweenCamera = makeCameraTween(view)
  // 票84 v1.2:节点屏幕等比缩放(Sketchfab 手感)——每帧按视距调 sprite 尺寸;票92 编辑器小档
  view.onFrame(() => updateMarkerScale(markerGroup, view.camera.value, opts.markerScale))
  /** 视点 fly-to:显式机位(camera_enu+target_enu)直取;否则 target=视点,机位沿当前
   *  视线方位退 dist(俯仰钳斜视,正下方俯角不保留)。 */
  function flyToViewpoint(i: number): void {
    const rep = replica
    const cam = view.camera.value
    const ctl = view.controls.value
    const v = viewpoints.value[i]
    if (!rep || !cam || !ctl || !v) return
    const span = sceneBbox.value ? sceneBbox.value.getSize(new THREE.Vector3()).length() : 40
    const dist = Math.min(30, Math.max(4, span * 0.12))
    const pose = viewpointFlyPose(v, rep.modelMatrix, cam.position, ctl.target, dist)
    relaxOrbitRange(ctl, pose) // 原位自转 pivot≈机位:放宽 min/max 距离界(防弹回/拉回)
    tweenCamera(pose.target, pose.position)
  }
  /** 画布 NDC 坐标(canvas 客户端坐标→[-1,1]²)。 */
  function pointerNdc(r: THREE.WebGLRenderer, e: { clientX: number; clientY: number }): THREE.Vector2 {
    const rect = r.domElement.getBoundingClientRect()
    return new THREE.Vector2(
      ((e.clientX - rect.left) / rect.width) * 2 - 1,
      -((e.clientY - rect.top) / rect.height) * 2 + 1,
    )
  }
  let downAt: [number, number] | null = null
  function onCanvasDown(e: PointerEvent): void {
    downAt = [e.clientX, e.clientY]
  }
  function onCanvasClick(e: MouseEvent): void {
    if (!downAt) return
    const dx = e.clientX - downAt[0]
    const dy = e.clientY - downAt[1]
    downAt = null
    if (dx * dx + dy * dy > 25) return // 拖拽轨道不算点击
    const r = view.renderer.value
    const cam = view.camera.value
    if (!r || !cam || !markerGroup || mode.value !== 'replica') return
    const ray = new THREE.Raycaster()
    ray.setFromCamera(pointerNdc(r, e), cam)
    const hits = ray.intersectObjects(markerGroup.children, false)
    const idx = hits[0]?.object.userData.viewpointIndex
    if (typeof idx === 'number') flyToViewpoint(idx)
  }
  /** 双击聚焦:双击模型表面任意点 → orbit target 移到该点(相机原位);隧道内即可旋转/放大。 */
  function onCanvasDblClick(e: MouseEvent): void {
    const r = view.renderer.value
    const cam = view.camera.value
    const rep = replica
    if (!r || !cam || !rep || mode.value !== 'replica') return
    const model = rep.model
    if (!model) return
    const ray = new THREE.Raycaster()
    ray.setFromCamera(pointerNdc(r, e), cam)
    const hits = ray.intersectObject(model, true)
    if (!hits.length) return
    tweenCamera(hits[0].point.clone(), cam.position.clone(), 0.5)
  }

  function attachCollision(r: ReplicaScene, url: string): void {
    collision?.dispose()
    const sceneId = url.split('/').pop()?.replace(/\.glb$/, '') ?? ''
    collision = createCollisionLayer(r.scene, sceneId, () => r.modelMatrix)
    collisionManifest.value = null
    if (collisionMode.value !== 'off') void setCollisionMode(collisionMode.value)
  }

  /** 碰撞图层开关(off/transparent/wireframe)。按需加载,失败/无碰撞几何自动回关。 */
  async function setCollisionMode(m: 'off' | CollisionStyle): Promise<void> {
    collisionMode.value = m
    if (!collision || m === 'off') {
      collision?.hide()
      return
    }
    // 碰撞块在 layer 2(票50 口径):监控页相机自行 enable(2),预览组合式在这里补——
    // 否则开关开着而相机只渲染 layer 0,图层不可见(票52 首轮 probe 实锤)
    view.camera.value?.layers.enable(2)
    try {
      const n = await collision.show(m)
      collisionManifest.value = collision.manifest
      if (n === 0) collisionMode.value = 'off'
    } catch (e) {
      console.warn('[preview] 碰撞图层加载失败:', e)
      collisionMode.value = 'off'
    }
  }

  /** 切换 Replica 实景资产（场景管理：office_0 / hotel_0 / 重建产物换 glb 即换景，零改码）。
   *  票49：带 splat 信息时编辑器同样自动获得 splat 呈现（跟随全局 presentMode，无切换控件）。 */
  async function selectReplica(url: string, splat?: SplatInfo, mesh?: MeshInfo, groundZ?: number | null,
                               ground?: string | null): Promise<void> {
    const seq = ++loadSeq
    await nextTick()
    const renderer = view.renderer.value
    if (!renderer) return
    replica?.dispose()
    const rep = buildReplicaScene(renderer, url, splat, mesh, groundZ ?? null, ground ?? null)
    replica = rep
    const bbox = await rep.load()
    if (seq !== loadSeq) {
      rep.dispose()
      return
    }
    // 票64:碰撞图层挂载必须在 load 之后——默认档非 off 时 attach 即 show,show 内
    // syncMatrix 需要已定型的 modelMatrix(load 产物),装载前挂会 throw 回退 off
    // (默认开首验实锤:编辑器恒「关」的根因)。
    attachCollision(rep, url)
    sceneBbox.value = bbox
    attachGizmo(bbox)
    attachViewpoints() // 票84:换景重挂观察点节点(modelMatrix 此时已定型)
    replicaOk.value = bbox !== null
    if (bbox && mode.value === 'replica') applyCamera('replica')
    // 票58:装载即按全局模式收敛可见性(会话可能残留 wireframe/splat)
    rep.setPresent(presentMode.value)
    // 票51/58:splat 默认档场景(meshless 或 meta.mesh 声明)自动进 splat
    if (rep.splatDefault && presentMode.value === 'mesh') presentMode.value = 'splat'
    // 票49:splat/wireframe 档时后台预载,就绪后把预览带到楼心预设;失败回退 mesh(票58 有控件后补齐回退)
    if (rep.hasSplat && (presentMode.value === 'splat' || presentMode.value === 'wireframe')) {
      void rep.loadSplat().then((ok) => {
        if (!ok) {
          presentMode.value = 'mesh'
          rep.setPresent('mesh')
          return
        }
        if (mode.value === 'replica') applyCamera('replica')
      })
    }
    presentCaps.value = { splat: rep.hasSplat, mesh: rep.hasMesh }
  }

  // —— 票58:编辑器呈现三档(与监控/回放同款;相机不打扰,用户工作位保留) ——
  const presentCaps = ref({ splat: false, mesh: false })
  let presentSeq = 0
  /** 切换呈现;失败自动回退 mesh 并返回 false(视图层提示)。 */
  async function setPresentMode(m: PresentMode): Promise<boolean> {
    const seq = ++presentSeq
    presentMode.value = m
    const rep = replica
    if (!rep) return true
    rep.setPresent(m)
    if ((m === 'splat' || m === 'wireframe') && !rep.splatReady) {
      const ok = await rep.loadSplat()
      if (seq !== presentSeq) return ok // 装载中又被切换,以最新意图为准
      if (!ok) {
        presentMode.value = 'mesh'
        rep.setPresent('mesh')
        return false
      }
    }
    return true
  }

  function applyCamera(m: PreviewMode) {
    const cam = view.camera.value
    const ctl = view.controls.value
    const r = view.renderer.value
    if (!cam || !ctl || !r) return
    if (m === 'corridor') {
      applyViewFeel(cam, ctl, MESH_VIEW_FEEL) // 票49：走廊还原广角/极角
      const t = opts.corridorCamera?.target ?? [0, 0, -100]
      const p = opts.corridorCamera?.position ?? [30, 150, -45]
      ctl.target.set(...t)
      cam.position.set(...p)
      ctl.minDistance = 10
      ctl.maxDistance = 400
      r.toneMappingExposure = 1.05
    } else if (replica) {
      // 票49 present-aware 取景：编辑器/预览跟随全局呈现模式（splat 就绪用楼心预设+照片感手感）
      // 票51：手感取 replica.viewFeel（纯 splat 场景按 bbox 派生）
      const splat = isSplatPresenting(replica)
      applyViewFeel(cam, ctl, splat ? replica.viewFeel : MESH_VIEW_FEEL)
      const preset = replicaViewPreset(replica)
      ctl.target.copy(preset.target)
      cam.position.copy(preset.position)
      r.toneMappingExposure = 1.28
    }
  }

  /** 票183：回到缺省视角（观察点 fly-to/双击聚焦的反向一键）。位姿=场景装载缺省
   *  （applyCamera 同源：走廊=corridorCamera 配方 / 实景=replicaViewPreset 含 splat 楼心预设）；
   *  同槽 0.01s 自环 tween 替换在飞转场（makeCameraTween 单槽），防其覆盖缺省位姿。 */
  function resetView(): void {
    const cam = view.camera.value
    const ctl = view.controls.value
    if (!cam || !ctl) return
    applyCamera(mode.value)
    tweenCamera(ctl.target.clone(), cam.position.clone(), 0.01)
  }

  let initialized = false
  let removeTravelScroll: (() => void) | null = null

  /** 当前生效渲染场景（票据 33：走廊=共享 scene；实景=replica.scene——航线叠加需挂到生效场景）。 */
  function getActiveScene(): THREE.Scene | null {
    return mode.value === 'replica' && replica ? replica.scene : view.scene.value
  }

  /** 票92:当前实景网格根节点(射线拾取/点面加点/地面吸附的几何源;走廊或未装载=null)。
   *  mesh 呈现关闭(visible=false,splat 档)仍可射线命中——three raycast 不查 visible。 */
  function getReplicaModel(): THREE.Object3D | null {
    return mode.value === 'replica' ? (replica?.model ?? null) : null
  }

  async function init() {
    if (initialized) return
    const scene = view.scene.value
    const renderer = view.renderer.value
    if (!scene || !renderer) return
    initialized = true
    buildCorridorScene(scene)
    replica = buildReplicaScene(renderer)
    void replica.load().then((bbox) => {
      // 票64:同 selectReplica——碰撞图层挂载待 modelMatrix 定型(默认档非 off 即 show)
      attachCollision(replica!, 'replica_office_0') // init 默认实景(与 buildReplicaScene 默认 url 同源)
      sceneBbox.value = bbox
      attachGizmo(bbox)
      attachViewpoints()
      replicaOk.value = bbox !== null
      if (bbox && mode.value === 'replica') applyCamera('replica')
    })
    // 票84:观察点节点拾取(点击,拖拽豁免)+双击聚焦(模型面命中→orbit target)
    renderer.domElement.addEventListener('pointerdown', onCanvasDown)
    renderer.domElement.addEventListener('click', onCanvasClick)
    renderer.domElement.addEventListener('dblclick', onCanvasDblClick)
    // 票84b:行程滚轮(Sketchfab 手感;原位 pivot 下原生 dolly 前进死路)
    removeTravelScroll = installTravelScroll(renderer.domElement, view.controls.value!, () => {
      const cam = view.camera.value
      const ctl = view.controls.value
      if (!cam || !ctl) return null
      return { camera: cam, controls: ctl, bounds: sceneBbox.value }
    })
    // 票84 探针:?debugCam=1 时暴露相机/target 实况(数值对质用,不带参数零开销)
    if (new URLSearchParams(location.search).has('debugCam')) {
      ;(window as unknown as { __previewCam: () => unknown }).__previewCam = () => ({
        cam: view.camera.value?.position.toArray().map((v) => +v.toFixed(2)),
        target: view.controls.value?.target.toArray().map((v) => +v.toFixed(2)),
        bbox: sceneBbox.value
          ? {
              min: sceneBbox.value.min.toArray().map((v) => +v.toFixed(2)),
              max: sceneBbox.value.max.toArray().map((v) => +v.toFixed(2)),
            }
          : null,
        modelMatrix: replica?.modelMatrix?.elements.map((v) => +v.toFixed(3)),
      })
    }
    view.setRenderHook((r2) => {
      const sc = mode.value === 'replica' && replica ? replica.scene : scene
      if (sc) r2.render(sc, view.camera.value!)
    })
    applyCamera(mode.value)
  }

  // 容器可能在挂载后才出现（如 v-if 面板）；useThreeView 的 onMounted 只跑一次，需在容器出现时补初始化
  watch(
    container,
    (el) => {
      if (el && !initialized) void init()
    },
    { immediate: true },
  )

  watch(mode, (m) => {
    attachGizmo(sceneBbox.value) // 走廊↔实景切换时活动场景更换,gizmo 随挂
    applyCamera(m)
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

  /** 当前预览渲染一帧并截图（dataURL）——AI 语义标注/材质建议的图像输入（票据 18）。
   *  同帧 render + toDataURL，无需 preserveDrawingBuffer。 */
  function captureStill(): string | null {
    const r = view.renderer.value
    const cam = view.camera.value
    if (!r || !cam) return null
    const sc = (mode.value === 'replica' && replica ? replica.scene : view.scene.value) ?? null
    if (!sc) return null
    r.render(sc, cam)
    return r.domElement.toDataURL('image/png')
  }

  onBeforeUnmount(() => {
    removeTravelScroll?.()
    view.setRenderHook(null)
    // 票84:画布事件随卸载摘除(renderer.domElement 一并移除,双保险)
    const dom = view.renderer.value?.domElement
    dom?.removeEventListener('pointerdown', onCanvasDown)
    dom?.removeEventListener('click', onCanvasClick)
    dom?.removeEventListener('dblclick', onCanvasDblClick)
    markerGroup?.parent?.remove(markerGroup)
    markerGroup = null
    collision?.dispose()
    collision = null
    replica?.dispose()
    replica = null
  })

  return {
    view,
    replicaOk,
    fps,
    sceneBbox,
    selectReplica,
    captureStill,
    getActiveScene,
    getReplicaModel, // 票92:编辑器点面加点/地面吸附/朝向拾取的几何源
    // 票52:碰撞图层复用 API
    collisionMode,
    collisionManifest,
    setCollisionMode,
    // 票83:世界轴 gizmo 开关
    worldAxes,
    setWorldAxes,
    // 票84:场景观察点(节点标注/fly-to/双击聚焦)
    viewpoints,
    setViewpoints,
    flyToViewpoint,
    // 票183:回到缺省视角一键
    resetView,
    // 票58:呈现三档 API
    presentCaps,
    setPresentMode,
  }
}

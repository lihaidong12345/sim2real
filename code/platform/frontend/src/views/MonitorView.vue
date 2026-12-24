<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import * as THREE from 'three'
import { api, type CollisionManifestDTO, type SceneAssetDTO, type TaskDTO } from '@/api/client'
import LineChart, { type ChartSeries } from '@/components/dog/LineChart.vue'
import { useTrainMetrics, type TrainMetricRow } from '@/composables/useTrainMetrics'
import { cssVar } from '@/lib/theme'
import Icon from '@/components/Icon.vue'
import PalantirFrame from '@/components/PalantirFrame.vue'
import MissionBriefing from '@/components/MissionBriefing.vue'
import PresentBar from '@/components/PresentBar.vue'
import { usePresentationStore } from '@/stores/presentation'
import { useTaskStore } from '@/stores/tasks'
import { installShellDebug, protoShellRequested } from '@/three/protoShell'
import { useThreeView } from '@/three/composables/useThreeView'
import { buildCorridorScene, createTrail } from '@/three/scenes/platform'
import { createRobotActor, type RobotActor, type RobotModelId } from '@/three/robotActor'
import {
  applyViewFeel,
  buildReplicaScene,
  isSplatPresenting,
  MESH_VIEW_FEEL,
  replicaViewPreset,
  type ReplicaScene,
} from '@/three/scenes/replica'
import { createDualView, DUAL_LAYOUT, type DualView } from '@/three/dualview'
import { createCollisionLayer, loadSavedCollisionMode, saveCollisionMode, type CollisionLayer } from '@/three/collisionLayer'
import { createDefectDecalLayer, type DefectDecalLayer } from '@/three/defectDecals'
import { createClimbSuppress } from '@/three/climbSuppress'
import { createRoofReference, heightBandColor, heightLegendGradient, type RoofRef } from '@/three/roofReference'

import { DemoPilot, TrackHeading } from '@/three/fpv'
import { Minimap } from '@/three/minimap'
import {
  PosGuard,
  spawnOffsetFrom,
  subscribeTaskStream,
  subscribeTelemetry,
  withSpawnOffset,
  type SpawnOffset,
  type TelemetrySample,
} from '@/three/telemetry'
import { defaultReplicaOption, sceneOptions, taskSceneOption, type SceneOption } from '@/three/sceneOptions'
import { installTravelScroll, makeCameraTween, relaxOrbitRange, viewpointFlyPose, type SceneViewpoint } from '@/three/sceneViewpoints'
import {
  installOcclusionDirector,
  type DirectorStatus,
  type DirectorVariantKey,
  type OcclusionDirector,
} from '@/three/occlusionDirector'
import { useStageFullscreen } from '@/three/useStageFullscreen'
import { presentMode, wireVariant, type PresentMode } from '@/three/scenes/presentMode'
import { createQuadCameras, palantirDarken, palantirExposure, proto3dMode, renderQuad, shouldDarken, type QuadCameras } from '@/three/proto3d'
import { ElMessage } from 'element-plus'
import { ASSESS_LABEL, pct, useTrainingDiagnosis } from '@/composables/useTrainingDiagnosis'
import { useYoloPanel } from '@/composables/useYoloPanel'

/* —— 【原型·票97】遮蔽判定(监控页按用户 2026-10-05 反馈收敛):左窗=3D 俯视全局视角恒定,
 *  不做 spring 拉近、不飞进隧道——遮蔽时的「相机视角」角色归右窗 FPV(业界口径=遮蔽→onboard PiP):
 *  检测仍打碰撞凸包,触发后仅 FPV 徽标+状态 chip,左窗零扰动。刀3×刀1 叠加的完整宿主=遥操作页。
 *  仅 URL 带 ?variant=spring|cut|both 时挂载;不带参数=生产行为零改动。 —— */
const route = useRoute()
const router = useRouter()
/* —— 【原型·票121】外壳 / 任务简报 / 演示模式（query 门控，生产零改动） —— */
const presentation = usePresentationStore()
const taskStore = useTaskStore() // 票 192 方向 B：任务面正源（活列表即时化）
const briefThumb = ref<string | null>(null)
const chromeOn = computed(() => presentation.chrome)
const presenting = computed(() => presentation.presenting)
const briefTask = computed(() => tasks.value.find((t) => t.id === selected.value) ?? null)
const monitorReadout = computed(
  () =>
    `HDG ${hud.value.hdg.toFixed(0).padStart(3, '0')}° · ALT ${hud.value.alt.toFixed(1)}m · ` +
    `SPD ${hud.value.speed.toFixed(1)}m/s · T+${hud.value.t.toFixed(1)}s`,
)

function enterBriefing() {
  presentation.closeBriefing()
}
function skipBriefing() {
  presentation.skipBriefing()
}
function openBriefReplay() {
  const id = selected.value
  const chrome = presentation.chrome
  presentation.closeBriefing()
  if (id) void router.push({ path: '/replay', query: { task: id, ...(chrome ? { proto: 'chrome' } : {}) } })
}
/* —— 【原型·票105】3D 视口暗色化：?proto3d=scene|filter|grid|full ——
 * scene=改 Three.js 场景本身；filter=CSS 后处理；grid=scene+四分屏；full=scene（推荐）。
 * 不带参数=生产零改动。 */
const proto = proto3dMode()
const protoDark = proto === 'scene' || proto === 'grid' || proto === 'full'
const protoFilter = proto === 'filter'
const protoGrid = proto === 'grid'
const QUAD_LABELS = ['3D 俯视 · 自由视角', '第一人称 · 机载相机', '顶视 · 全局态势', '后视 · 机体跟随']
let quadCams: QuadCameras | null = null
const quadActor = new THREE.Vector3()
function protoActorPos(): THREE.Vector3 {
  if (demoOn.value && demoPilot) return demoPilot.position(quadActor)
  return lerpHas ? quadActor.copy(enuToScene(lerpCurrent)) : quadActor.set(0, 0, 0)
}
const protoVariant = computed<DirectorVariantKey | null>(() => {
  const v = route.query.variant
  return v === 'spring' || v === 'cut' || v === 'both' ? v : null
})
const directorStatus = ref<DirectorStatus>({ state: 'follow', occluded: false, hold: 0, armDist: null, tunnelVp: null })
let director: OcclusionDirector | null = null

/** 射线靶=碰撞凸包(kept 件;airfiller 无物理排除)。碰撞层未装载返回 null(本轮不判定)。 */
function protoColliders(): THREE.Object3D[] | null {
  if (mode.value !== 'replica' || !replica || !collisionLayer?.manifest) return null
  const group = replica.scene.getObjectByName('collisionLayer')
  if (!group) return null
  return group.children.filter((c) => (c as THREE.Mesh).userData?.kind !== 'airfiller')
}

/** 原型需要碰撞凸包当射线靶:碰撞层关着时静默开半透明(不写 localStorage 记忆)。
 *  任务/场景切换时全状态复位。注册点在 applyCollisionMode 之后(引用其后声明的绑定)。 */

// 相机表现全部收敛(2026-10-05 用户反馈:左窗恒全局,勿与右窗 FPV 角色重叠)——
// 进/出隧道不动机位、不碰跟随锚定;徽标/chip 由 directorStatus 驱动。
function onDirectorTunnel(): void {
  /* 监控页零相机动作 */
}

// 【原型·票97】探针钩子(照 __monitorDebug 惯例;冒烟/实勘用,正式实现时随原型一起退役)
if (typeof window !== 'undefined') {
  ;(window as unknown as Record<string, unknown>).__protoDirectorDebug = {
    colliderCount: () => protoColliders()?.length ?? -1,
    status: () => directorStatus.value,
    cam: () => view.camera.value?.position.toArray().map((v) => +v.toFixed(1)),
    drone: () => (lerpHas ? enuToScene(lerpCurrent).toArray().map((v) => +v.toFixed(1)) : null),
  }
}

/* —— 票 183:参考件余量刀(口径注记块;监控页相机跟随/观察点/图层开关/状态条已被
      票 34/84/50/95/64 既有刀前置覆盖,唯一缺件=注记块;逐页改写非照搬,零回退) —— */
const notesOpen = ref(true)

const container = ref<HTMLElement | null>(null)
const minimapCanvas = ref<HTMLCanvasElement | null>(null)
// 票97 追加:3D 舞台全屏(场景管理/训练监控/仿真回放/航线编辑器四页同款)
const { fsActive, toggleFs } = useStageFullscreen(container)
const view = useThreeView(container)

const tasks = computed<TaskDTO[]>(() => taskStore.list) // 票 192 方向 B：正源式活列表（下拉标签随 task.state 即时翻转，190 留观小疣/193 30s 回读过渡面就此消解）
const selected = ref<string>('')
const mode = ref<'corridor' | 'replica'>('corridor')
const live = ref(false)
const hud = ref({ phase: '—', speed: 0, alt: 0, t: 0, hdg: 0 })
const fps = ref(0)
const replicaOk = ref<boolean | null>(null)

/* —— 票据 29/40：场景-任务级联。sceneFilter 为一级过滤（''=全部场景），任务确定后 3D 锁定归属场景；
 * realFeed = 所选任务有真遥测在喂（实时 WS / 回放样本），有真数据时演示航线让位。 —— */
const scenes = ref<SceneAssetDTO[]>([])
const sceneOpts = computed(() => sceneOptions(scenes.value))
const sceneFilter = ref('')
const boundOption = computed(() => {
  const task = tasks.value.find((t) => t.id === selected.value) ?? null
  return taskSceneOption(task, sceneOpts.value)
})
const boundTask = computed(() => tasks.value.find((t) => t.id === selected.value) ?? null)
/** 票84:生效场景选项(显式筛选优先于任务级联,同 applyActiveScene 口径)——观察点 chips 数据源。 */
const activeOption = computed(
  () => (sceneFilter.value ? sceneOpts.value.find((o) => o.name === sceneFilter.value) : null) ?? boundOption.value,
)

/* —— C33/票39：定位源标注。室内场景（meta.flight.ring_kind=indoor）M3/M2b 走 EV 视觉定位
 * 注入（仿真等效完美 VIO，gz 真值喂 EKF2，非真实 VIO），其余场景 GPS。 —— */
const positioningLabel = computed(() => {
  const opt = boundOption.value
  if (!opt) return ''
  if (opt.renderer !== 'replica') return 'GPS'
  const raw = scenes.value.find((s) => s.name === opt.name)
  const flight = raw?.meta?.flight as { ring_kind?: string } | undefined
  return flight?.ring_kind === 'indoor' ? 'EV·视觉（仿真）' : 'GPS'
})
const realFeed = ref(false)
/** 票92:YOLO 微调任务无飞行语义——双视口 stage(3D 俯视+第一人称)整块隐藏,
 *  界面让给下方 epoch/曲线面板;选回无人机任务自动恢复(v-show,canvas 生命周期不动)。 */
const isYoloTask = computed(() => boundTask.value?.kind === 'yolo_finetune')
// 票57前排查：demo 航线仅在「未选任务」的浏览态兜底；选中任务但无遥测（failed/m4f 旧 trace
// 404）曾让示例环顶着任务名义乱飞——用户实锤「进入监控就有路线且不是预定那条」。
const feedMissing = ref(false)
const demoOn = computed(
  () => mode.value === 'replica' && replicaOk.value === true && !realFeed.value && !boundTask.value,
)

// —— SEMANTIC 覆层（M4′ GLM①）：跟随当前生效场景（票据 29：绑任务/手动覆盖均精确按名匹配）——
interface SemAnnotationView {
  scene: string
  sceneType: string
  summary: string
  elements: Array<{ label: string }>
  appliedAt: string
}
const semAnnotation = ref<SemAnnotationView | null>(null)

async function loadSemantic() {
  try {
    const opt = boundOption.value
    if (!opt) {
      semAnnotation.value = null
      return
    }
    if (!scenes.value.length) scenes.value = await api.listSceneAssets().catch(() => [])
    const target = scenes.value.find((s) => s.status === 'ready' && s.name === opt.name)
    const meta = target?.meta as
      | {
          ai_annotation?: {
            annotation?: { scene_type?: string; summary?: string; elements?: Array<{ label: string }> }
            applied_at?: string
          }
        }
      | undefined
    semAnnotation.value = meta?.ai_annotation?.annotation
      ? {
          scene: target!.name,
          sceneType: meta.ai_annotation.annotation.scene_type ?? '—',
          summary: meta.ai_annotation.annotation.summary ?? '',
          elements: meta.ai_annotation.annotation.elements ?? [],
          appliedAt: meta.ai_annotation.applied_at ?? '',
        }
      : null
  } catch {
    semAnnotation.value = null
  }
}
watch(boundOption, () => void loadSemantic(), { immediate: true })

// —— 票67：本地系轨迹出生平移。m2b/m3 trace 原点=出生点（PX4 本地系），后端随样本/
// 回放下发 spawn_enu（世界系 ENU，接力=seg1 出生）；场景绘制前加此平移，enuToScene
// 纯换轴即可让轨迹落位（爬升柱画在出生点正上方而非楼质心）。走廊/世界系 trace
// spawn_enu=null → 零补偿，行为不回退。HUD 速度/高度仍用本地样本值，不受平移影响。
// 状态与平移实现在 three/telemetry.ts 单源（ReplayView 同款）。
let spawnOff: SpawnOffset = null
function applySpawnOffset(v: [number, number, number] | null | undefined) {
  spawnOff = spawnOffsetFrom(v)
}
const enuToScene = (p: { e: number; n: number; u: number }) => {
  const q = withSpawnOffset(p, spawnOff)
  return new THREE.Vector3(q.e, q.u, -q.n)
}

// —— 机体真模型（票34）：统一走 robotActor（glb 加载+占位回退+layer1 防 FPV 自遮挡）；
// M2a/M2b/M3/M4F=x500；M4 按 params.robot（b2/go2，缺省 b2）静态呈现——
// m4 训练闭环无实时遥测（票19 定性），呈现等级如实标注（切票拍板）。
let actor: RobotActor | null = null
let actorModel: RobotModelId | null = null

function useActorModel(id: RobotModelId) {
  if (actorModel === id) return
  actor?.dispose()
  actor = corridorScene ? createRobotActor(corridorScene, id) : null
  actorModel = actor ? id : null
  syncActorScene()
}

/** 票97 追加:机体 actor 随渲染场景挂载——走廊与 replica 两套独立场景只画当前一套,
 *  actor 恒挂走廊场景时 replica 实景(监控 kannonzaki 等)机体不入画=「模型没加载」根因。 */
function syncActorScene() {
  const target = mode.value === 'replica' && replica ? replica.scene : corridorScene
  if (actor && target) actor.attachTo(target)
}

/** 票34：M4 静态呈现近景机位——总览机位（150m 高）下机体不可辨（judge 实锤），近景对准场内机体。 */
function frameStaticRobot() {
  const cam = view.camera.value
  const ctl = view.controls.value
  const r = view.renderer.value
  if (!cam || !ctl || !r) return
  ctl.target.set(0, 0.55, 0)
  cam.position.set(2.6, 1.8, 3.4)
  ctl.minDistance = 1.0
  ctl.maxDistance = 30
  r.toneMappingExposure = 1.4 // 走廊场景偏暗（票16 遗留），近景呈现提亮一档
}
let trailCorridor: ReturnType<typeof createTrail> | null = null // 走廊场景轨迹线
let trailReplica: ReturnType<typeof createTrail> | null = null // Replica 场景轨迹线（演示航线）
let roofLayer: ReturnType<typeof createRoofReference> | null = null // 票64:屋顶包络参考面
const roofInfo = ref<RoofRef | null>(null) // 票64:HUD/图例读数同源
let closeTelemetry: (() => void) | null = null
let replayTimer: number | undefined
let prev: { e: number; n: number; u: number } | null = null
let lastT = 0

let corridorScene: THREE.Scene | null = null
let replica: ReplicaScene | null = null
let replicaBBox: THREE.Box3 | null = null
let dual: DualView | null = null
let minimap: Minimap | null = null
const trackHeading = new TrackHeading()
let demoPilot: DemoPilot | null = null
const mapTrail: (THREE.Vector3 | null)[] = [] // 小地图前景轨迹（scene 坐标，有界；null=断线哨兵，票68）
const tmpV = new THREE.Vector3()
const tmpLook = new THREE.Vector3()

// 位姿低通插值（票据 07：最新目标 + RAF 平滑）
const lerpTarget = { e: 0, n: 0, u: 0 }
const lerpCurrent = { e: 0, n: 0, u: 0 }
let lerpHas = false
const posGuard = new PosGuard()

// —— 票34：跟随机体相机（默认开）。总览机位下 1.35m 机体不可辨（judge 实锤）——
// 目标平滑跟随 + 距离向机型级期望值收敛；M4 静态呈现自动让位近景机位。
const followCam = ref(true)
const FOLLOW_DIST_M = { corridor: 22, replica: 9 } as const
let followEase = false
const followTarget = new THREE.Vector3()

function stepFollowCam(pos: THREE.Vector3, dt: number) {
  const cam = view.camera.value
  const ctl = view.controls.value
  if (!cam || !ctl) return
  if (!followEase) {
    followTarget.copy(ctl.target)
    followEase = true
  }
  followTarget.lerp(pos, 1 - Math.exp(-3 * dt))
  const dir = tmpFollowDir.copy(cam.position).sub(followTarget)
  const want = mode.value === 'replica' ? FOLLOW_DIST_M.replica : FOLLOW_DIST_M.corridor
  const d = dir.length() || 1
  const next = d + (want - d) * Math.min(1, dt * 2.5) // 距离快速收敛到机型级近景（judge 实锤：收敛慢则截在远景）
  cam.position.copy(followTarget).addScaledVector(dir.divideScalar(d), next)
  ctl.target.copy(followTarget)
}
const tmpFollowDir = new THREE.Vector3()

// —— 覆层几何（与 dualview GL scissor 共用同一常量）——
// 票49：splat 模式深度小窗连 DOM 覆层一起隐藏
const depthInsetHidden = computed(
  () =>
    mode.value === 'replica' &&
    presentMode.value !== 'mesh' &&
    splatHas.value &&
    (presentMode.value === 'splat' || meshHas.value), // 票58:线框叠 splat 同样无深度着色源
)

/* 票 107：≤md(1024) 双视口上下堆叠（上=3D 俯视全宽，下=FPV 全宽）。
 * BP_MD=断点字面值（与 main.css --bp-md / DESIGN_TOKENS.md 同源）；stacked 态下
 * 覆层几何按「上视口占比 topPct」重排，GL 侧由 DUAL_LAYOUT.stacked 驱动。 */
const BP_MD = 1024
const TOP_PCT = (1 - DUAL_LAYOUT.rightFraction) * 100
const stackedMode = ref(false)
let stackedMq: MediaQueryList | null = null
function applyStackedMq(ev: MediaQueryList | MediaQueryListEvent) {
  stackedMode.value = ev.matches
  DUAL_LAYOUT.stacked = ev.matches
}

const depthStyle = computed(() =>
  stackedMode.value
    ? {
        left: `${DUAL_LAYOUT.depthInset.x}px`,
        top: `calc(${TOP_PCT}% + ${DUAL_LAYOUT.depthInset.y}px)`,
        width: `${DUAL_LAYOUT.depthInset.w}px`,
        height: `${DUAL_LAYOUT.depthInset.h}px`,
      }
    : {
        left: `calc(${TOP_PCT}% + ${DUAL_LAYOUT.depthInset.x}px)`,
        top: `${DUAL_LAYOUT.depthInset.y}px`,
        width: `${DUAL_LAYOUT.depthInset.w}px`,
        height: `${DUAL_LAYOUT.depthInset.h}px`,
      },
)
const rightPaneLeft = computed(() => `${TOP_PCT}%`)
/* 票 107：分隔发丝线（并排=竖线在 leftPaneLeft；stacked=横线在上视口底缘） */
const paneDividerStyle = computed(() =>
  stackedMode.value
    ? { top: `${TOP_PCT}%`, bottom: 'auto', left: '0', width: '100%', height: '1px' }
    : { left: rightPaneLeft.value },
)

const taskOptions = computed(() =>
  tasks.value
    // 票91 刀7:yolo_finetune 纳入(监控页消费 epoch 进度+曲线;此前 yolo 任务零消费=「无遥测」孤儿)
    .filter((t) => ['m2a', 'm2b', 'm3', 'm4f', 'm4', 'yolo_finetune'].includes(t.kind)) // 票34：m4 纳入（静态机体呈现）
    // 票据 40 级联：按场景过滤（''=全部场景）
    .filter((t) => !sceneFilter.value || taskSceneOption(t, sceneOpts.value)?.name === sceneFilter.value)
    .map((t) => ({
      id: t.id,
      label: `${t.name}（${t.kind === 'yolo_finetune' ? 'yolo' : t.kind} · ${t.status === 'running' ? '运行中' : t.status === 'done' ? '已完成' : t.status}）`,
      running: t.status === 'running',
    })),
)

/* 演示模式控制条的数据源：任务/场景/跟随；进入演示不重建页面，只切布局。 */
watch(
  [() => boundTask.value?.name, () => activeOption.value?.name, mode, followCam],
  () => {
    presentation.setPresentBar({
      task: boundTask.value?.name ?? '',
      scene: activeOption.value?.name ?? (mode.value === 'corridor' ? '走廊' : '实景'),
      follow: followCam.value,
      hasFollow: true,
      hasPlayback: false,
      playing: false,
    })
  },
  { immediate: true },
)

function pushTrail(p: THREE.Vector3 | null, target: ReturnType<typeof createTrail> | null) {
  if (p === null) {
    // 票68 断线哨兵：小地图轨迹在此断笔（3D 线由 createTrail.break() 断）
    if (mapTrail.length && mapTrail[mapTrail.length - 1] !== null) mapTrail.push(null)
    return
  }
  target?.push(p)
  const last = mapTrail[mapTrail.length - 1]
  if (!last || last.distanceToSquared(p) > 0.01) {
    mapTrail.push(p.clone())
    if (mapTrail.length > 300) mapTrail.shift()
  }
}

function onSample(s: TelemetrySample) {
  if (s.spawn_enu !== undefined) applySpawnOffset(s.spawn_enu) // 票67：实时样本自带出生平移
  // 票68 续（2026-09-28 拍板）：交棒后的落地爬升段在 3D 显示层抑制——机体保持上段
  // 末巡航点，爬升收敛后 snap 到位并出交接标注；真值 HUD 不受影响（照常走下面的更新）。
  const sup = relaySuppress.feed(s)
  if (sup.pass) {
    // 断线+snap 语义触发：任务起始样本（seg_break）或爬升完成点（sup.snap）
    if (s.seg_break || sup.snap) {
      // 票68 续：snap 落点若离上段末点远(省略爬升段的水平分量,实测可达 101m)——
      // 虚线直连补连续性;近距(≤15m)不画,免噪
      if (sup.snap) {
        const trail = mode.value === 'replica' ? trailReplica : trailCorridor
        const from = trail?.lastPoint() ?? null
        const to = enuToScene(s.pos)
        if (from && from.distanceTo(to) > 15) trail?.connect(from, to)
      }
      trailCorridor?.break()
      trailReplica?.break()
      pushTrail(null, null)
      trackHeading.reset(enuToScene(s.pos))
    }
    if (!posGuard.accept(s.t, s.pos)) return // 票34：野值样本丢弃，机体原地保持（票据32 SPD 同口径）
    if (s.seg_break || sup.snap || !lerpHas) {
      lerpCurrent.e = s.pos.e
      lerpCurrent.n = s.pos.n
      lerpCurrent.u = s.pos.u
      lerpHas = true
    }
    lerpTarget.e = s.pos.e
    lerpTarget.n = s.pos.n
    lerpTarget.u = s.pos.u
    pushTrailByMode(enuToScene(s.pos))
  }
  if (sup.relay) showRelayLabel(`第 ${++relayOrdinal} 次交棒·落地重生（爬升已省略）`)

  const dt = lastT ? s.t - lastT : 0
  // 票据 29：真遥测在 replica 场景同样驱动 HUD（演示回退时由 DemoPilot 接管）
  // 票据 32：稀疏回放样本 dt 抖动曾致 SPD 尖峰（7853045 m/s，并误传 GLM 诊断）——
  // 近重复时间戳跳过 + 限幅 60 m/s + EMA 平滑
  if (dt >= 0.02 && prev) {
    const raw = Math.min(Math.hypot(s.pos.e - prev.e, s.pos.n - prev.n) / dt, 60)
    hud.value.speed = hud.value.speed ? hud.value.speed * 0.7 + raw * 0.3 : raw
  }
  prev = { ...s.pos }
  lastT = s.t
  hud.value.t = s.t
  hud.value.phase = s.phase
  hud.value.alt = s.pos.u
  // FPV 航向来自轨迹（v1 trace 无姿态字段，票据 15）
  if (corridorScene) trackHeading.push(enuToScene(s.pos), dt > 0 ? dt : 0.016)
}

/** 遥测轨迹入当前场景的轨迹线（票据 29：replica 实景同样记录任务航迹）。 */
function pushTrailByMode(p: THREE.Vector3) {
  pushTrail(p, mode.value === 'replica' ? trailReplica : trailCorridor)
}

// —— 票68 续：交棒爬升段抑制 + 交接标注（回放/实时同款，纯逻辑见 three/climbSuppress）——
const relaySuppress = createClimbSuppress()
const relayLabel = ref('')
let relayOrdinal = 0 // 交接序号（attach 时清零；回放页按样本数组数，监控流只能顺序计数）
let relayLabelTimer: number | undefined
function showRelayLabel(text: string) {
  relayLabel.value = text
  window.clearTimeout(relayLabelTimer)
  relayLabelTimer = window.setTimeout(() => (relayLabel.value = ''), 6000)
}

function attachLive(taskId: string) {
  closeTelemetry?.()
  closeTaskStream?.()
  clearPhotoTimers()
  closeTaskStream = subscribeTaskStream(taskId, (ev) => {
    if (ev.type === 'task.photo_trigger') onPhotoTrigger(ev.payload as Parameters<typeof onPhotoTrigger>[0])
    else if (ev.type === 'task.state') {
      // 票189 终局态自愈(182 同族)：附着任务终局即翻回放——此前只消费拍照事件，
      // 终局后「实时推送中」绿点与冻结画面滞留，需手动重选任务才进回放
      const to = (ev.payload as { to?: string } | undefined)?.to
      if (to === 'done' || to === 'failed' || to === 'cancelled') void attachReplay(taskId)
    }
  })
  feedMissing.value = false
  relaySuppress.reset()
  relayOrdinal = 0
  closeTelemetry = subscribeTelemetry(
    taskId,
    (s) => {
      onSample(s)
    },
    (connected) => {
      live.value = connected
      realFeed.value = connected
    },
  )
  live.value = true
  realFeed.value = true
}

async function attachReplay(taskId: string) {
  closeTelemetry?.()
  closeTelemetry = null
  closeTaskStream?.()
  closeTaskStream = null
  clearPhotoTimers()
  live.value = false
  realFeed.value = false
  feedMissing.value = false
  try {
    const replay = await api.getTelemetry(taskId)
    if (!replay.samples.length) {
      feedMissing.value = true
      hud.value.phase = '无遥测（无可回放数据）'
      return
    }
    realFeed.value = replay.samples.length > 0
    applySpawnOffset(replay.spawn_enu) // 票67：回放整轨的出生平移（拼接帧原点段）
    // 回放起播前重置轨迹：取数窗口内 demo 兜底若画过弧段（同景切换不换场景不重置），
    // 残段会与真轨迹混叠（票57前排查实锤），这里按任务清场
    trailCorridor?.reset()
    trailReplica?.reset()
    mapTrail.length = 0
    relaySuppress.reset() // 票68 续：抑制态随任务清场
    relayOrdinal = 0
    let idx = 0
    window.clearInterval(replayTimer)
    replayTimer = window.setInterval(() => {
      if (idx >= replay.samples.length) {
        window.clearInterval(replayTimer)
        return
      }
      const s = replay.samples[idx]
      onSample({ t: s.t, kind: 'drone', pos: s.pos, phase: s.phase, raw: { lat: 0, lon: 0, alt: s.pos.u }, seg_break: s.seg_break })
      idx += 1
    }, 40) // ~25Hz 重放
  } catch (e) {
    // 票57前排查：404（trace 缺失/方言不可解析）曾静默吞掉 → demo 航线顶着任务名义乱飞
    feedMissing.value = true
    hud.value.phase = '无遥测（无可回放数据）'
    console.warn('[monitor] 回放数据加载失败:', e)
  }
}

function onSelect(id: string) {
  selected.value = id
  stopYoloPoll() // 票91 刀7:换任务停 yolo 轮询(非 yolo 任务不消费)
  closeTaskStream?.()
  closeTaskStream = null
  clearPhotoTimers()
  trailCorridor?.reset()
  trailReplica?.reset()
  mapTrail.length = 0
  prev = null
  lastT = 0
  spawnOff = null // 票67：换任务清出生平移，待新任务样本/回放载荷重设
  hud.value.speed = 0 // 票据 32：换任务清掉上一任务的 EMA 残留
  posGuard.reset() // 票34：野值护栏按任务重置
  followEase = false
  realFeed.value = false
  feedMissing.value = false // 票57前排查：换任务清无遥测标注
  const task = tasks.value.find((t) => t.id === id)
  if (!task) return
  if (task.kind === 'yolo_finetune') {
    // 票91 刀7:YOLO 微调无实时遥测(进度走 progress.csv 轮询)——不订阅 WS/回放,
    // 3D 保持当前场景,epoch 进度+P/R/mAP/loss 曲线在下方 YOLO 面板呈现
    closeTelemetry?.()
    closeTelemetry = null
    window.clearInterval(replayTimer)
    live.value = false
    realFeed.value = false
    feedMissing.value = false
    followCam.value = false
    hud.value.phase = 'YOLO 微调（无实时遥测 · 曲线见下方面板）'
    hud.value.alt = 0
    startYoloPoll(task)
    return
  }
  if (task.kind === 'm4') {
    // 票34：M4 训练闭环无实时遥测（票19 定性）——不订阅 WS/回放，
    // 走廊场景静态呈现 B2/Go2 机体（按 params.robot 选型），界面如实标注
    closeTelemetry?.()
    closeTelemetry = null
    window.clearInterval(replayTimer)
    live.value = false
    followCam.value = false // 静态机体用近景机位，跟随无意义
    useActorModel(task.params?.robot === 'go2' ? 'go2' : 'b2')
    if (mode.value !== 'corridor') switchMode('corridor')
    frameStaticRobot() // 近景对准场内机体（judge 实锤：总览机位下不可辨）
    lerpTarget.e = lerpCurrent.e = 0 // 场内原地站立
    lerpTarget.n = lerpCurrent.n = 0
    lerpTarget.u = lerpCurrent.u = 0
    lerpHas = true
    hud.value.phase = '训练闭环（无实时遥测）'
    hud.value.alt = 0
    return
  }
  // 票49/58：splat/线框取景下不强制跟随（跟随每帧把相机拽回 1.5m 机体旁，覆盖楼心取景；用户可手动重开）
  if (presentMode.value === 'mesh') followCam.value = true
  useActorModel('x500')
  if (task.status === 'running') attachLive(id)
  else if (task.status === 'done' || task.status === 'failed') void attachReplay(id)
  else {
    // cancelled/queued：无 trace 产物（API 404 实锤），机体静置 + 明确标注，
    // 不再让 demo 航线顶着任务名义兜底乱飞（票57前排查用户实锤）。
    // 日期制(2026-10-04)：failed 移入上方回放分支——停滞/failsafe 收尾任务证据已回拷，
    // 此前落在「无遥测」分支且机体画在场景原点=(0,0) 地图中心，用户实勘误读为
    // 「出生点在地图中间」（t62-demo 实飞失败实勘：出生点下发正确，显示假象）；
    // attachReplay 内 404（真无 trace）自行回退「无遥测」标注。
    feedMissing.value = true
    hud.value.phase = '无遥测（任务未完成）'
  }
  void applyActiveScene() // 票据 29：场景跟随任务
}

/** 票34：跟随机体开关（模板用）。 */
function toggleFollow() {
  followCam.value = !followCam.value
  followEase = false
}

/* —— 票49/58：呈现切换（mesh|splat|wireframe）。splat 未就绪先等加载，失败自动回退 mesh 并提示。 —— */
const splatHas = ref(false)
const meshHas = ref(false)
const splatReadyUi = ref(false)
/** 票58：wireframe 档变体名（meta.mesh.variants；无 mesh 信息时前端兜底序列）。 */
const wireVariantNames = computed(() => {
  const names = boundOption.value?.mesh?.variants
  return names?.length ? names : ['variant_coarse', 'variant_mid', 'variant_fine']
})
const WIRE_LABELS = ['粗', '中', '细']

async function setPresentMode(m: PresentMode) {
  presentMode.value = m
  if (!replica) return
  replica.setPresent(m)
  if ((m === 'splat' || m === 'wireframe') && !replica.splatReady) {
    const ok = await replica.loadSplat()
    splatReadyUi.value = ok
    if (!ok) {
      presentMode.value = 'mesh'
      replica.setPresent('mesh')
      ElMessage.warning('splat 呈现加载失败，已回退 mesh')
      return
    }
  } else {
    splatReadyUi.value = replica.splatReady
  }
  applyFpvDepthInset()
  applyPresentCamera(m)
}

/** 票49 相机配方：进入 splat 时切楼心 eye-level 预设（mesh 预设陡俯视落在楼顶欠观测区）；切回不打扰用户。
 *  跟随随机体自动关闭（跟随每帧把相机拽回 1.5m 机体旁，会覆盖楼心取景；用户可手动重开）。 */
function applyPresentCamera(m: PresentMode) {
  const cam = view.camera.value
  const ctl = view.controls.value
  if (!cam || !ctl || !replica) return
  if (m === 'splat' && replica.splatReady && replica.splatViewPreset) {
    followCam.value = false
    followEase = false
    applyViewFeel(cam, ctl, replica.viewFeel) // 票51:按场景取手感(纯 splat 按 bbox 派生)
    ctl.target.copy(replica.splatViewPreset.target)
    cam.position.copy(replica.splatViewPreset.position)
  } else if (m === 'wireframe') {
    // 票58：线框=结构检查模式，保留用户视野只切手感；叠 splat 时跟随必关（每帧拽回机体旁）
    followCam.value = false
    followEase = false
    if (replica.splatReady) {
      applyViewFeel(cam, ctl, replica.viewFeel)
      // 票58:线框=结构检查档,splat 防爆框的 minDistance(楼尺度 ~229m)放宽到 30m,
      // 否则 50m 视距判据不可达(OrbitControls 会把近机位钳出)
      ctl.minDistance = Math.min(ctl.minDistance, 30)
    }
  } else if (m === 'mesh') {
    applyViewFeel(cam, ctl, replica.meshViewFeel) // 切回 mesh 还原广角/极角（不打扰用户视野位;票58:outdoor 场景用派生手感）
  }
}

/** 票84:观察点相机预设(监控看隧道内部)——orbit target 移到视点,机位沿当前视线方位
 *  保留;跳转后跟随机体自动关闭(每帧拽回机体旁会覆盖视点取景,与回放同口径)。 */
const tweenCamera = makeCameraTween(view)
function flyToViewpoint(v: SceneViewpoint) {
  const cam = view.camera.value
  const ctl = view.controls.value
  if (!cam || !ctl || !replica) return
  followCam.value = false
  followEase = false
  const dist = Math.min(30, Math.max(5, cam.position.distanceTo(ctl.target)))
  const pose = viewpointFlyPose(v, replica.modelMatrix, cam.position, ctl.target, dist)
  relaxOrbitRange(ctl, pose) // 原位自转 pivot≈机位:放宽 min/max 距离界(防弹回/拉回)
  tweenCamera(pose.target, pose.position)
}

/** 票58：三档循环 splat→mesh→线框（只提供场景支持的档：splat 需 splat 资产，线框需 glb）。 */
function togglePresent() {  const order: PresentMode[] = ['splat', 'mesh']
  if (meshHas.value) order.push('wireframe')
  const next = order[(order.indexOf(presentMode.value) + 1) % order.length] ?? 'splat'
  void setPresentMode(next)
}

/** 票58：wireframe 档粗/中/细变体切换（重应用可见性即可，无需重载）。 */
function onWireVariant(i: number) {
  wireVariant.value = i
  replica?.setPresent(presentMode.value)
}

/* —— 票50：碰撞体叠加图层。三档循环 关→半透明→线框；按需加载（首次开启才拉清单+obj），
 *  换景随 loadReplicaScene 重建（图层实例绑定场景），模式保持。
 *  票64：跨会话/跨场景记忆（localStorage），首次无记录默认半透明开；程序性回退不写存储。 —— */
type CollisionMode = 'off' | 'transparent' | 'wireframe'
const COLLISION_LABEL: Record<CollisionMode, string> = { off: '关', transparent: '半透明', wireframe: '线框' }
const collisionMode = ref<CollisionMode>(loadSavedCollisionMode() as CollisionMode)
const collisionManifest = ref<CollisionManifestDTO | null>(null)
let collisionLayer: CollisionLayer | null = null

async function applyCollisionMode(m: CollisionMode) {
  if (!collisionLayer || m === 'off') {
    collisionLayer?.hide()
    collisionManifest.value = null
    return
  }
  try {
    const n = await collisionLayer.show(m)
    collisionManifest.value = collisionLayer.manifest // 票52:报告面板数据源
    if (n === 0) {
      ElMessage.warning('该场景无碰撞几何（collision 目录为空）')
      collisionMode.value = 'off'
      collisionManifest.value = null
    }
  } catch (e) {
    console.warn('[monitor] 碰撞图层加载失败:', e)
    ElMessage.warning('碰撞几何加载失败（见控制台）')
    collisionMode.value = 'off'
    collisionManifest.value = null
  }
}

function cycleCollisionMode() {
  collisionMode.value = collisionMode.value === 'off' ? 'transparent'
    : collisionMode.value === 'transparent' ? 'wireframe' : 'off'
  saveCollisionMode(collisionMode.value) // 票64:用户手动切换才写记忆
  void applyCollisionMode(collisionMode.value)
}

// 【原型·票97】碰撞层自动开(射线靶)+任务/场景切换复位(引用其后声明的绑定,故注册在此)
watch([protoVariant, mode, selected], () => {
  director?.reset()
  if (protoVariant.value && mode.value === 'replica' && collisionMode.value === 'off') {
    collisionMode.value = 'transparent'
    void applyCollisionMode('transparent')
  }
})

/** 票99:图层图例——碰撞层(kept 青绿/停用红)×视觉线框(中性灰)两开同屏判读;
 *  用户实测「两开非常混乱」+把红色停用件读作「盖住」,颜色语义一张卡讲清。空数组=不渲染。 */
const layerLegendItems = computed(() => {
  const items: { swatch: string; label: string }[] = []
  if (mode.value === 'replica' && collisionMode.value !== 'off') {
    items.push({ swatch: 'rgba(77, 191, 170, 0.85)', label: '碰撞·保留块（有物理）' })
    if (collisionManifest.value?.chunks.some((c) => c.kind === 'airfiller'))
      items.push({ swatch: 'rgba(255, 90, 82, 0.55)', label: '碰撞·停用块（无物理，已放开）' })
  }
  if (mode.value === 'replica' && presentMode.value === 'wireframe')
    items.push({ swatch: 'rgba(209, 213, 219, 0.9)', label: '视觉网格线框（无物理，对质用）' })
  return items
})

/* —— 票95 刀1：缺陷贴花图层（「真实缺陷长相」，与检出红球标注共存：贴花=墙上的缺陷本体，
 *  红球=检出位置）。按需加载（首次开启才拉实例清单+纹理）；换景随 loadReplicaScene 重建
 *  （实例绑定场景）；开关纯会话态（默认关，演示时按需开）。 —— */
const decalsOn = ref(false)
let decalLayer: DefectDecalLayer | null = null

async function toggleDecals() {
  decalsOn.value = !decalsOn.value
  if (!decalLayer || !decalsOn.value) {
    decalLayer?.hide()
    return
  }
  try {
    const n = await decalLayer.show()
    if (n === 0) {
      ElMessage.warning('该场景无合成缺陷实例')
      decalsOn.value = false
    }
  } catch (e) {
    console.warn('[monitor] 贴花层加载失败:', e)
    ElMessage.warning('贴花层加载失败（见控制台）')
    decalsOn.value = false
  }
}

/* —— 票95 刀2：拍摄点编译层展开的前端执行端。任务事件流推 task.photo_trigger（后端按
 *  实时轨迹世界位置判到点），此处按拍摄点位姿截帧（机体不入画，票94 口径）→
 *  /api/defects/ingest（YOLO 推理→反投影→实例匹配→检出缓存，报告页「实拍」）。
 *  语义按票87：hover=1+2N 帧按 600ms 间隔，arrive=1 帧，timer v1 按 arrive 单帧（挂账）。
 *  截帧要求监控页开着且 replica 场景（浏览器画布语义的固有约束，票94 定案）。 —— */
let closeTaskStream: (() => void) | null = null
let photoTimers: number[] = []
const photoLog = ref('')

function captureAtPhoto(p: {
  point_id: string
  pos_enu: number[]
  tgt_enu: number[]
  trig: string
  param: number
}) {
  const r = view.renderer.value
  if (!r || mode.value !== 'replica' || !replica) {
    photoLog.value = `${p.point_id} 触发，但无 replica 场景可截（走廊/未装载）`
    return
  }
  const mainCam = view.camera.value
  const tmp = new THREE.PerspectiveCamera(60, mainCam ? mainCam.aspect : 16 / 9, 0.1, 2500)
  tmp.position.set(p.pos_enu[0], p.pos_enu[2], -p.pos_enu[1])
  tmp.lookAt(new THREE.Vector3(p.tgt_enu[0], p.tgt_enu[2], -p.tgt_enu[1]))
  tmp.updateProjectionMatrix()
  // 机体不入画（票94 口径）：临时隐藏 actor，渲染后恢复
  actor?.setVisible(false)
  r.render(replica.scene, tmp)
  actor?.setVisible(true)
  const dataUrl = r.domElement.toDataURL('image/png')
  const dir = new THREE.Vector3(p.tgt_enu[0] - p.pos_enu[0], p.tgt_enu[2] - p.pos_enu[2], -(p.tgt_enu[1] - p.pos_enu[1])).normalize()
  const scene = boundOption.value?.name
  if (!scene) return
  void api
    .defectIngest({
      scene,
      image: dataUrl,
      pos_enu: [...p.pos_enu],
      dir_enu: [dir.x, -dir.z, dir.y],
      vfov_deg: 60,
    })
    .then((out) => {
      const brief = out.detections.length
        ? out.detections
            .slice(0, 3)
            .map((d) => `${d.class} ${Math.round(d.conf * 100)}%${d.instance_id ? `→${d.instance_id}` : ''}`)
            .join(' · ')
        : '无检出'
      photoLog.value = `${p.point_id} 已回灌 ${brief}（报告「实拍」）`
    })
    .catch((e: Error) => {
      photoLog.value = `${p.point_id} 回灌失败: ${e.message}`
    })
}

/* 票95 用户实测(2026-10-05):实拍全 0 检出根因之一=缺陷贴花层默认关——截出来的洞壁没有
 * 缺陷纹理,YOLO 无从检出。触发期间临时开启(用户开关状态在收尾帧后还原);另一根因
 * (机位/TGT 未对准缺陷实例,如 0-t62-demo P1 背对 D1)属航线数据,建议见票98/95 纪要。 */
let photoDecalRestore = false
async function ensurePhotoDecals(): Promise<void> {
  if (decalsOn.value || !decalLayer) return
  try {
    const n = await decalLayer.show()
    if (n > 0) {
      decalsOn.value = true
      photoDecalRestore = true
    }
  } catch {
    /* 贴花装不上=裸墙照截(检出与否交给 YOLO) */
  }
}
function releasePhotoDecals(): void {
  if (!photoDecalRestore) return
  photoDecalRestore = false
  decalsOn.value = false
  decalLayer?.hide()
}

function onPhotoTrigger(p: { point_id: string; pos_enu: number[]; tgt_enu: number[]; trig: string; param: number }) {
  // 拍摄动作可见化(用户实测反馈「没有拍摄动作」——静默离屏截帧无感知):toast + 状态栏 chip
  const frames = p.trig === 'hover' && p.param > 0 ? 1 + 2 * Math.floor(p.param) : 1
  ElMessage.success(`到点拍摄 · ${p.point_id}（${p.trig === 'hover' && p.param > 0 ? `hover ×${frames} 帧` : p.trig}）`)
  void ensurePhotoDecals().then(() => {
    captureAtPhoto(p)
    if (frames > 1) {
      // 票87 hover 语义：1+2N 帧按 600ms 间隔（悬停窗口内连拍，多帧多检出机会）
      for (let k = 1; k < frames; k++) {
        photoTimers.push(window.setTimeout(() => captureAtPhoto(p), 600 * k))
      }
    }
    photoTimers.push(window.setTimeout(releasePhotoDecals, 600 * frames + 500))
  })
}

function clearPhotoTimers() {
  for (const t of photoTimers) window.clearTimeout(t)
  photoTimers = []
  releasePhotoDecals() // 换任务/卸载打断拍摄连拍时,把临时借用的贴花层还回去
}

// 票95 刀3:链路确定性验证钩子——真飞到点触发有实飞断言(编译层展开+P1 触发两轮实锤),
// 但飞行可达性有方差(贴障绕障=票97 边界);此钩子允许 probe 在回放场景上直接调用
// 截帧→回灌,对「截帧位姿渲染→YOLO→实例匹配→报告」段做确定性 e2e。
if (typeof window !== 'undefined') {
  ;(window as unknown as Record<string, unknown>).__monitorDebug = {
    captureAtPhoto: (p: Parameters<typeof onPhotoTrigger>[0]) => captureAtPhoto(p),
    photoLog,
  }
}

/** 票49：splat 模式 FPV 深度着色无源 → 深度小窗隐藏；mesh/走廊恢复。 */
function applyFpvDepthInset() {
  dual?.setDepthInsetVisible(!(mode.value === 'replica' && presentMode.value === 'splat' && replica?.hasSplat))
}

/** 场景切换：两套场景完全独立（票据 15 反馈②：不共场景不共光照），各自相机预设/曝光/FPV 景深。 */
function switchMode(m: 'corridor' | 'replica') {
  mode.value = m
  followEase = false // 票34：相机预设重置后跟随目标重新锚定
  syncActorScene() // 票97 追加:actor 随场景挂载(replica 渲染 replica.scene)
  const cam = view.camera.value
  const ctl = view.controls.value
  const r = view.renderer.value
  if (!cam || !ctl || !r || !dual) return
  if (m === 'corridor') {
    // 陡角俯视初始机位（复测：初始即俯视图），沿走廊 N 轴布线
    applyViewFeel(cam, ctl, MESH_VIEW_FEEL) // 票49：走廊还原广角/极角
    ctl.target.set(0, 0, -100)
    cam.position.set(30, 150, -45)
    ctl.minDistance = 10
    ctl.maxDistance = 400
    r.toneMappingExposure = 1.05
    dual.setFpvRange(0.5, 150)
    minimap?.setSide(140)
    applyFpvDepthInset()
  } else {
    if (!replica) return
    // 票49 present-aware 取景：splat 就绪用楼心预设+照片感手感，场景重应用/任务选择不再拽回 mesh 陡俯视
    const splat = isSplatPresenting(replica)
    applyViewFeel(cam, ctl, splat ? replica.viewFeel : MESH_VIEW_FEEL) // 票51
    const preset = replicaViewPreset(replica)
    ctl.target.copy(preset.target)
    cam.position.copy(preset.position)
    r.toneMappingExposure = 1.28
    dual.setFpvRange(0.08, replica.fpvFar)
    hud.value.t = 0 // 演示航线无任务时钟
    if (replicaBBox) {
      const size = replicaBBox.getSize(tmpV)
      minimap?.setSide(Math.max(10, Math.ceil(Math.max(size.x, size.z) * 1.7)))
    }
    if (replicaBBox && !demoPilot) demoPilot = new DemoPilot(replicaBBox)
    if (demoPilot) trackHeading.reset(demoPilot.position(tmpV))
    trailReplica?.reset()
    mapTrail.length = 0
    applyFpvDepthInset()
  }
}

/* —— 票据 29：场景装载与应用。glb 换景走 buildReplicaScene 重建（轨迹/演示航线随新包围盒重置）。 —— */
let currentReplicaUrl = ''
let loadSeq = 0 // 票56:装载序号守卫——装载中再次切景时,旧装载不得回写状态(竞态实锤)

async function loadReplicaScene(opt: SceneOption) {
  const seq = ++loadSeq
  const renderer = view.renderer.value
  if (!renderer || (!opt.glb && !opt.splat)) return // 票51:纯 splat 场景无 glb 也可装载
  replica?.dispose()
  trailReplica?.reset()
  mapTrail.length = 0
  // 票64:屋顶参照随场景重建(实例绑定场景;非 obb 场景为 null 零波及)
  roofLayer?.dispose()
  roofLayer = null
  roofInfo.value = opt.roof ?? null
  const rep = buildReplicaScene(renderer, opt.glb ?? '', opt.splat, opt.mesh, opt.groundZ ?? null, opt.ground ?? null) // 票76续:地面基准 // 票131:视觉地基
  replica = rep
  trailReplica = createTrail(rep.scene, {
    renderer: view.renderer,
    // 票64:高度染色仅 roof 场景启用(0..2×roof 青绿→黄→红,超顶暖色一眼判)
    colorFor: roofInfo.value ? (p, out) => heightBandColor(p.y, roofInfo.value!.roofM, out) : undefined,
  })
  if (roofInfo.value) roofLayer = createRoofReference(rep.scene, roofInfo.value)
  // 票50:碰撞图层随场景重建(旧实例几何已被 replica.dispose 遍历释放,这里换新 scene 挂新实例)
  collisionLayer?.dispose()
  collisionLayer = createCollisionLayer(rep.scene, opt.name, () => rep.modelMatrix)
  collisionManifest.value = null // 票52:换景清报告面板(达标重挂后随 show 刷新)
  // 票95 刀1:贴花层随场景重建(实例绑定场景);开关保持,新场景自动重拉实例清单
  decalLayer?.dispose()
  decalLayer = createDefectDecalLayer(rep.scene, opt.name)
  if (decalsOn.value) void decalLayer.show().catch(() => { decalsOn.value = false })
  currentReplicaUrl = opt.glb ?? opt.splat?.url ?? ''
  demoPilot = null
  const bbox = await rep.load()
  // 票56:装载完成双闸——① seq:没有更新的装载在跑;② 意图:当前级联选项仍是本场景。
  // 只查 seq 不够:默认任务的级联可能晚于用户显式选择才启动(启动序≠意图序),
  // 旧场景 bbox 回写曾致 smoke37 D01c 读到 courtyard 值(南楼任务)。
  if (seq !== loadSeq) {
    rep.dispose()
    return
  }
  const cur = boundOption.value
  const curUrl = cur ? (cur.glb ?? cur.splat?.url ?? '') : ''
  if (cur && curUrl !== (opt.glb ?? opt.splat?.url ?? '')) {
    rep.dispose()
    return
  }
  replicaOk.value = bbox !== null
  splatHas.value = rep.hasSplat
  meshHas.value = rep.hasMesh
  splatReadyUi.value = rep.splatReady
  // 票51:meshless 场景 auto-splat 在后台就绪,这里挂幂等回调同步按钮态(否则常显「加载中」)
  if (rep.hasSplat) void rep.loadSplat().then((ok) => { if (ok) splatReadyUi.value = true })
  // 票49：装载完成即应用会话呈现模式；会话残留 splat 而资产未就绪时触发补载
  rep.setPresent(presentMode.value)
  if ((presentMode.value === 'splat' || presentMode.value === 'wireframe') && rep.hasSplat && !rep.splatReady)
    void setPresentMode(presentMode.value)
  // 票51/58:splat 默认档场景(meshless 或 meta.mesh 声明)在 mesh 档装载时自动进 splat——
  // 走 setPresentMode 全链路(关跟随/藏深度窗/楼心预设);mill19 mesh 档按需手切
  if (rep.splatDefault && presentMode.value === 'mesh') void setPresentMode('splat')
  // 票50:换景保持碰撞图层模式(新场景按需重拉;模型矩阵就绪后对位才有效)
  if (bbox && collisionMode.value !== 'off') void applyCollisionMode(collisionMode.value)
  if (bbox) {
    replicaBBox = bbox
    demoPilot = new DemoPilot(bbox)
    if (import.meta.env.DEV) {
      ;(window as unknown as { __platDebug: unknown }).__platDebug = {
        bbox: { min: bbox.min, max: bbox.max, size: bbox.getSize(new THREE.Vector3()) },
        preset: rep.viewPreset,
        r: renderer,
        view, // 票47：probe/judge 需要摆相机位（camera/controls 句柄）
      }
    }
    if (mode.value === 'replica') switchMode('replica')
  }
}

/** 把当前任务归属场景落到 3D 视图（票据 40：级联后场景锁定为任务归属，无手动覆盖）。 */
async function applyActiveScene() {
  // 票51:显式场景筛选优先于任务级联(boundOption 无任务时回落走廊选项而非 null,
  //       纯 splat 新场景无任务也能下拉即所见)
  const opt =
    (sceneFilter.value ? sceneOpts.value.find((o) => o.name === sceneFilter.value) : null) ?? boundOption.value
  if (!opt) return
  if (opt.renderer === 'corridor') {
    switchMode('corridor')
    return
  }
  if (!opt.glb && !opt.splat) return
  const replicaUrl = opt.glb ?? opt.splat?.url ?? ''
  if (currentReplicaUrl !== replicaUrl) {
    await loadReplicaScene(opt)
    if (mode.value !== 'replica') switchMode('replica') // 加载后确保切入并应用相机预设
  } else if (mode.value !== 'replica') {
    switchMode('replica')
  }
}

/** 场景过滤下拉（票据 40 级联一级）：过滤任务列表并自动选中该场景下最新任务（运行中优先）。 */
async function onSceneFilter(name: string) {
  sceneFilter.value = name
  const next = taskOptions.value.find((o) => o.running) ?? taskOptions.value[0]
  if (next) {
    if (next.id !== selected.value) onSelect(next.id)
    return
  }
  // 该场景无任务：清空选择并停掉上一任务的遥测/回放
  selected.value = ''
  realFeed.value = false
  live.value = false
  closeTelemetry?.()
  closeTelemetry = null
  window.clearInterval(replayTimer)
  trailCorridor?.reset()
  trailReplica?.reset()
  mapTrail.length = 0
  // 票51:无任务也装载所选场景本身(下拉即所见)
  if (name) void applyActiveScene()
}

// —— 票据 26 ④训练诊断 + 票91 刀7 YOLO 面板（项6/S6 抽 composables/，模板消费不变）——

/** 同帧显式渲染后取像素，免 preserveDrawingBuffer（票据 18 captureStill 同技法）。 */
function captureMonitorStill(): string | null {
  const r = view.renderer.value
  const sc = mode.value === 'replica' && replica ? replica.scene : corridorScene
  if (!r || !sc || !dual) return null
  dual.render(sc)
  return r.domElement.toDataURL('image/png')
}

/** 简报缩略图：只裁主视口（3D 俯视），避免把 FPV/深度小窗拼进封面。
 * 票 107：stacked 态主视口=上部 (1-f) 高全宽条带。 */
function captureBriefStill(): string | null {
  const r = view.renderer.value
  const sc = mode.value === 'replica' && replica ? replica.scene : corridorScene
  if (!r || !sc || !dual) return null
  dual.render(sc)
  const src = r.domElement
  const stacked = DUAL_LAYOUT.stacked
  const w = stacked ? src.width : Math.max(1, Math.floor(src.width * (1 - DUAL_LAYOUT.rightFraction)))
  const h = stacked ? Math.max(1, Math.floor(src.height * (1 - DUAL_LAYOUT.rightFraction))) : src.height
  const cv = document.createElement('canvas')
  cv.width = w
  cv.height = h
  cv.getContext('2d')?.drawImage(src, 0, 0, w, h, 0, 0, w, h)
  return cv.toDataURL('image/png')
}

const { diagBusy, diagnosis, diagErr, runDiagnosis } = useTrainingDiagnosis({
  captureStill: captureMonitorStill,
  hudContext: () => ({
    phase: hud.value.phase,
    speed_mps: Number(hud.value.speed.toFixed(2)),
    alt_m: Number(hud.value.alt.toFixed(2)),
    hdg_deg: Number(hud.value.hdg.toFixed(1)),
    t_s: Number(hud.value.t.toFixed(1)),
    fps: fps.value,
    live: live.value,
    scene: boundOption.value?.name ?? mode.value,
    demo: demoOn.value,
  }),
  taskId: () => selected.value || null,
})
const { yoloTotalEpochs, yoloEpoch, yoloLast, yoloMetricSeries, yoloLossSeries, startYoloPoll, stopYoloPoll } = useYoloPanel()

/* —— 票 113.1：m4 训练实时遥测（1Hz）——后端 watch_train_metrics 把 progress.csv 以
 * kind=train_metrics 样本推上 /ws/tasks/{id}/telemetry；本页消费为四曲线
 * （reward / 步频 / 跌倒计数 / 跟踪 RMS，复用 dog/LineChart）。v1 旧 5 列 run 的
 * reward/步频/跌倒计数缺列 → 曲线空 + 面板内如实注（后端派生口径见 train_metrics.py）。 */
const trainTaskId = computed(() => (boundTask.value?.kind === 'm4' ? boundTask.value?.id ?? null : null))
const { rows: trainRows, latest: trainLatest, connected: trainConnected } = useTrainMetrics(trainTaskId)

function trainSeries(rows: TrainMetricRow[], key: keyof TrainMetricRow, name: string, color: string): ChartSeries[] {
  const pts = rows.filter((r) => r[key] != null).map((r) => [r.t, r[key] as number] as [number, number])
  return pts.length ? [{ name, color, points: pts, width: 1.4 }] : []
}
const trainRewardSeries = computed(() => trainSeries(trainRows.value, 'reward', 'reward', cssVar('--viz-1')))
const trainStepRateSeries = computed(() => trainSeries(trainRows.value, 'step_rate', '步频', cssVar('--viz-3')))
const trainFallSeries = computed(() => trainSeries(trainRows.value, 'fall_count', '跌倒计数', cssVar('--viz-4')))
const trainRmsSeries = computed(() => trainSeries(trainRows.value, 'track_rms', '跟踪 RMS', cssVar('--viz-6')))
function fmtMetric(v: number | null | undefined, digits = 2): string {
  return v === null || v === undefined ? '—' : String(+v.toFixed(digits))
}

onMounted(async () => {
  // SPA 内从任务中心/训练配置进入时，query 才是简报/外壳的唯一真源
  presentation.syncFromQuery()
  // 票 107：≤md(1024) 双视口上下堆叠（dualview DUAL_LAYOUT.stacked 同源开关）
  stackedMq = window.matchMedia(`(max-width: ${BP_MD}px)`)
  applyStackedMq(stackedMq)
  stackedMq.addEventListener('change', applyStackedMq)
  // 票 192 方向 B：任务面改吃 store 正源活列表（200 窗口 grow-only 升格），单连接
  // 由 App 层 start，本页零 start 调用；label 即时化不再依赖轮询。
  await taskStore.initialLoad(200)
  // 场景搭建（useThreeView 在自身 mounted 时创建 renderer）
  await nextTick()
  corridorScene = view.scene.value
  const renderer = view.renderer.value
  if (!corridorScene || !renderer) return

  buildCorridorScene(corridorScene)
  view.camera.value?.layers.enable(1) // 票34：机体模型在 layer 1（FPV 相机保持 0，第一人称不被自机遮挡）
  view.camera.value?.layers.enable(2) // 票47：轨迹线在 layer 2（FPV 相机不渲染，主视角常显）
  useActorModel('x500')
  trailCorridor = createTrail(corridorScene, { renderer: view.renderer })

  // 【原型·票121】原色断言探针：chrome/brief/present 都不得改变背景/曝光/canvas filter
  if (import.meta.env.DEV || protoShellRequested()) {
    installShellDebug(
      () => ({ scene: mode.value === 'replica' && replica ? replica.scene : corridorScene, renderer: view.renderer.value }),
      () => ({ present: presentation.presenting, chrome: presentation.chrome, briefOpen: presentation.briefOpen }),
    )
  }

  scenes.value = await api.listSceneAssets().catch(() => [])
  const def = defaultReplicaOption(sceneOpts.value)
  if (def) await loadReplicaScene(def) // 默认实景（重建 office），任务场景在其上按需换景

  dual = createDualView(renderer, () => view.camera.value!)
  if (protoGrid) quadCams = createQuadCameras()
  // 票84b:相机实况探针(?debugCam=1 query 门控,常驻零开销)——双视口下主相机 aspect
  // 被逐帧改写为左视口纵横比,数值对质用(observed: cam.aspect≈0.56×画布纵横比=正确)
  if (new URLSearchParams(location.search).has('debugCam')) {
    ;(window as unknown as { __monitorCam: () => unknown }).__monitorCam = () => ({
      cam: view.camera.value?.position.toArray().map((v) => +v.toFixed(2)),
      target: view.controls.value?.target.toArray().map((v) => +v.toFixed(2)),
      fov: +(view.camera.value?.fov ?? 0).toFixed(2),
      aspect: +(view.camera.value?.aspect ?? 0).toFixed(3),
      canvas: (() => { const v = new THREE.Vector2(); renderer.getSize(v); return [v.x, v.y] })(),
    })
  }
  if (minimapCanvas.value) {
    minimap = new Minimap(minimapCanvas.value)
    minimap.attach(renderer)
  }
  view.setRenderHook((r, _dt) => {
    if (isYoloTask.value) return // 票92:yolo 任务 stage 隐藏,不烧 GPU 渲染无人机场景
    const sc = mode.value === 'replica' && replica ? replica.scene : corridorScene
    if (!sc || !dual) return
    if (protoDark) {
      if (shouldDarken(sc)) palantirDarken(sc)
      palantirExposure(r)
    }
    if (protoGrid && quadCams) {
      renderQuad(r, sc, view.camera.value!, dual.fpvCam, quadCams, protoActorPos(), THREE.MathUtils.degToRad(hud.value.hdg))
      return
    }
    dual.render(sc)
  })

  // 【原型·票105】帧成本探针：自动化页冷启动/隐藏时 rAF 会被节流，不能读屏幕 FPS；
  // 这里手动跑 n 帧并 gl.finish()，给出「提交+GPU」单帧成本。
  if (import.meta.env.DEV) {
    ;(window as unknown as { __protoBench: (n?: number) => unknown }).__protoBench = (n = 30) => {
      const r = view.renderer.value
      const sc = mode.value === 'replica' && replica ? replica.scene : corridorScene
      if (!r || !dual || !sc) return null
      if (protoDark) {
        if (shouldDarken(sc)) palantirDarken(sc)
        palantirExposure(r)
      }
      const gl = r.getContext()
      const dv = dual
      const run = () => {
        if (protoGrid && quadCams) {
          renderQuad(r, sc, view.camera.value!, dv.fpvCam, quadCams, protoActorPos(), THREE.MathUtils.degToRad(hud.value.hdg))
        } else dv.render(sc)
      }
      run()
      gl.finish()
      const t0 = performance.now()
      for (let i = 0; i < n; i += 1) run()
      gl.finish()
      return { mode: proto, frames: n, msPerFrame: +((performance.now() - t0) / n).toFixed(2) }
    }
  }

  // 每帧：机体插值 → FPV 位姿 → 小地图（frameCbs 先于渲染钩子执行）
  view.onFrame((dt) => {
    if (!actor || !dual || !minimap) return
    const fpv = dual.fpvCam
    if (demoOn.value && demoPilot && mode.value === 'replica') {
      // 演示航线回退（无任务/无遥测时）：示例驱动（界面有标注）
      demoPilot.advance(dt)
      const pos = demoPilot.position(tmpV)
      actor.setPose(pos, demoPilot.headingDeg())
      if (followCam.value) stepFollowCam(pos, dt)
      pushTrail(pos, trailReplica)
      fpv.position.copy(pos)
      fpv.lookAt(demoPilot.lookTarget(pos, tmpLook))
      hud.value.phase = '演示巡航'
      hud.value.speed = demoPilot.speedMps
      hud.value.alt = pos.y
      hud.value.hdg = demoPilot.headingDeg()
      minimap.capture(replica!.scene, pos)
      minimap.update(pos, THREE.MathUtils.degToRad(hud.value.hdg), mapTrail)
    } else {
      // 真数据路径（走廊与实景统一）：位姿低通插值 + 轨迹航向/爬升俯仰推算（票34 姿态口径）
      const k = 0.12
      lerpCurrent.e += (lerpTarget.e - lerpCurrent.e) * k
      lerpCurrent.n += (lerpTarget.n - lerpCurrent.n) * k
      lerpCurrent.u += (lerpTarget.u - lerpCurrent.u) * k
      const pos = enuToScene(lerpCurrent)
      actor.setPose(pos, trackHeading.headingDeg(), trackHeading.pitchRad())
      if (followCam.value) stepFollowCam(pos, dt)
      trackHeading.push(pos, dt) // 无遥测静置时保持航向不抖
      fpv.position.copy(pos)
      fpv.lookAt(trackHeading.lookTarget(pos, tmpLook))
      hud.value.hdg = trackHeading.headingDeg()
      const sc = mode.value === 'replica' && replica ? replica.scene : corridorScene
      if (sc) minimap.capture(sc, pos)
      minimap.update(pos, THREE.MathUtils.degToRad(hud.value.hdg), mapTrail)
    }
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

  // 【原型·票97】导播安装须在主帧循环之后(frameCbs 按序执行:spring 在 stepFollowCam 后修正臂长)
  if (protoVariant.value) {
    director = installOcclusionDirector({
      view,
      variant: protoVariant.value,
      followOn: () => followCam.value && !isYoloTask.value,
      springOn: () => false, // 反馈收敛:左窗恒全局,spring 拉近(=相机视角角色)不在此页
      dronePos: () => (lerpHas ? enuToScene(lerpCurrent) : null),
      colliders: protoColliders,
      idealDist: () => (mode.value === 'replica' ? FOLLOW_DIST_M.replica : FOLLOW_DIST_M.corridor),
      tunnelPoses: () => [], // 反馈收敛:左窗不飞进隧道(遮蔽叙事归右窗 FPV 徽标)
      smooth: () => true,
      onStatus: (s) => {
        directorStatus.value = s
      },
      onTunnel: onDirectorTunnel,
    })
  }

  switchMode('corridor')
  // ?task=<id> 直达（训练配置「前往监控」跳转，批 2）
  const wanted = new URLSearchParams(window.location.search).get('task')
  const target = (wanted && taskOptions.value.find((o) => o.id === wanted)) || null
  const first = target ?? taskOptions.value.find((o) => o.running) ?? taskOptions.value[0]
  if (first) onSelect(first.id)
  // 【原型·票121】简报：目标页先加载，overlay 盖上；跳过的用户不弹
  if (presentation.requestBriefing()) {
    window.setTimeout(() => {
      briefThumb.value = captureBriefStill()
    }, 3000)
  }
})

// 票84b:行程滚轮(Sketchfab 手感;原位 pivot 下原生 dolly 前进死路/步长过慢)——
// renderer 就绪才挂(容器装载是异步的)
let removeTravelScroll: (() => void) | null = null
watch(view.renderer, (r) => {
  removeTravelScroll?.()
  removeTravelScroll = null
  const ctl = view.controls.value
  if (!r || !ctl) return
  removeTravelScroll = installTravelScroll(r.domElement, ctl, () => {
    const cam = view.camera.value
    if (!cam || !ctl) return null
    return { camera: cam, controls: ctl, bounds: replicaBBox }
  })
})

onBeforeUnmount(() => {
  stackedMq?.removeEventListener('change', applyStackedMq)
  stackedMq = null
  removeTravelScroll?.()
  director?.dispose()
  director = null
  closeTelemetry?.()
  window.clearInterval(replayTimer)
  stopYoloPoll() // 票91 刀7:卸载停 yolo 轮询
  view.setRenderHook(null)
  actor?.dispose()
  actor = null
  dual?.dispose()
  minimap?.dispose()
  collisionLayer?.dispose() // 票50:图层缓存/材质显式释放(replica.dispose 只遍历几何)
  collisionLayer = null
  roofLayer?.dispose() // 票64:参考面随视图卸载
  roofLayer = null
  replica?.dispose()
})
</script>

<template>
  <div>
    <div v-if="!presenting" class="view-head">
      <h1>仿真监控</h1>
      <span class="view-sub">M2' · 双视图（3D 俯视 + 第一人称传感器视图）· 真数据驱动</span>
    </div>

    <div v-if="!presenting" class="status-bar" style="margin-bottom: 14px; justify-content: flex-start; gap: 20px; flex-wrap: wrap">
      <div class="status-item">
        <span class="label">任务</span>
        <select class="form-input" style="width: 320px" aria-label="任务" :value="selected" @change="onSelect(($event.target as HTMLSelectElement).value)">
          <option value="" disabled>选择任务…</option>
          <option v-for="o in taskOptions" :key="o.id" :value="o.id">{{ o.label }}</option>
        </select>
      </div>
      <div class="status-item">
        <span class="label">遥测</span>
        <span class="status-dot" :class="live ? 'live' : 'off'"></span>
        <span class="val">{{ live ? '实时推送中' : '未连接' }}</span>
        <span v-if="feedMissing" class="label" style="color: var(--warning)">· 该任务无遥测数据，无演示无回放</span>
      </div>
      <div class="status-item"><span class="label">设备</span><span class="val">{{ boundTask?.device_name ?? '未绑定' }}</span></div>
      <div class="status-item"><span class="label">相位</span><span class="val" :style="hud.phase.startsWith('failsafe') ? 'color: var(--status-error); font-weight: 600' : ''">{{ hud.phase }}</span></div>
      <div class="status-item"><span class="label">定位源</span><span class="val">{{ positioningLabel || '—' }}</span></div>
      <div class="status-item"><span class="label">机体</span><span class="val">{{ actorModel ?? '—' }}（真模型）</span></div>
      <div class="status-item">
        <button class="btn" :class="followCam ? 'btn-primary' : ''" style="padding: 2px 10px" @click="toggleFollow">
          跟随机体：{{ followCam ? '开' : '关' }}
        </button>
      </div>
      <!-- 票84:场景观察点相机预设(隧道内段检查;跳转自动关跟随) -->
      <div class="status-item" v-if="mode === 'replica' && (activeOption?.viewpoints?.length ?? 0) > 0">
        <span class="label">观察点</span>
        <button
          v-for="(v, i) in activeOption?.viewpoints ?? []"
          :key="v.name + i"
          class="vp-btn"
          :title="v.note ? `${v.name} · ${v.note}` : v.name"
          @click="flyToViewpoint(v)"
        ><span class="num">{{ i + 1 }}</span>{{ v.name }}</button>
      </div>
      <div class="status-item" v-if="splatHas || meshHas">
        <button
          class="btn"
          :class="presentMode !== 'mesh' ? 'btn-primary' : ''"
          style="padding: 2px 10px"
          :disabled="mode !== 'replica'"
          title="splat=3DGS 照片级呈现（票49）；mesh=Poisson 网格（票58）；线框=网格三角线叠 splat（collider-forge 风格，票58）"
          @click="togglePresent"
        >
          呈现：{{ presentMode === 'wireframe' ? '线框' : presentMode }}{{
            (presentMode === 'splat' || presentMode === 'wireframe') && !splatReadyUi ? '（加载中…）' : ''
          }}
        </button>
        <template v-if="presentMode === 'wireframe' && meshHas">
          <div class="seg-switch" style="margin-left: 8px">
            <button
              v-for="(nm, i) in wireVariantNames.slice(0, 3)"
              :key="nm"
              :class="{ active: wireVariant === i }"
              :title="nm"
              @click="onWireVariant(i)"
            >{{ WIRE_LABELS[i] ?? nm }}</button>
          </div>
        </template>
      </div>
      <div class="status-item">
        <button
          class="btn"
          :class="collisionMode !== 'off' ? 'btn-primary' : ''"
          style="padding: 2px 10px"
          :disabled="mode !== 'replica'"
          title="票50：CoACD 碰撞凸包叠加（保留=青，airfiller 停用=红）；三档循环 关→半透明→线框（线框 X-ray 穿透实景）"
          @click="cycleCollisionMode"
        >
          碰撞体：{{ COLLISION_LABEL[collisionMode] }}
        </button>
      </div>
      <div class="status-item">
        <button
          class="btn"
          :class="decalsOn ? 'btn-primary' : ''"
          style="padding: 2px 10px"
          :disabled="mode !== 'replica'"
          data-test="decals-toggle"
          title="票95：合成缺陷贴花（meta.defects 实例,与 YOLO 训练渲染同口径纹理）;与检出红球标注共存(贴花=缺陷本体,红球=检出位置)"
          @click="toggleDecals"
        >
          缺陷贴花：{{ decalsOn ? '开' : '关' }}
        </button>
      </div>
      <div v-if="photoLog" class="status-item">
        <span class="label">实拍</span><span class="val" data-test="photo-log">{{ photoLog }}</span>
      </div>
      <div class="status-item">
        <span class="label">相对高度</span>
        <span
          class="val"
          :title="roofInfo ? `屋顶包络 ${roofInfo.roofM.toFixed(1)} m（meta.physics.obb，最高跨包络）` : ''"
          :style="roofInfo && hud.alt > roofInfo.roofM ? 'color: var(--status-error); font-weight: 600' : ''"
        >{{ hud.alt.toFixed(1) }} m</span>
        <span v-if="roofInfo" class="label" style="color: var(--text-secondary)">
          / 屋顶 {{ roofInfo.roofM.toFixed(1) }} m{{ hud.alt > roofInfo.roofM ? ' · 已越顶' : '' }}
        </span>
      </div>
      <div class="status-item"><span class="label">速度</span><span class="val">{{ hud.speed.toFixed(1) }} m/s</span></div>
      <div class="status-item"><span class="label">航向</span><span class="val">{{ hud.hdg.toFixed(0) }}°</span></div>
      <div class="status-item"><span class="label">T+</span><span class="val">{{ hud.t.toFixed(1) }} s</span></div>
      <div class="status-item"><span class="label">FPS</span><span class="val">{{ fps }}</span></div>
      <div class="status-item">
        <span class="label">场景</span>
        <select class="form-input" style="width: 220px" aria-label="场景过滤" :value="sceneFilter" @change="onSceneFilter(($event.target as HTMLSelectElement).value)">
          <option value="">全部场景（过滤任务）</option>
          <option v-for="o in sceneOpts" :key="o.name" :value="o.name">{{ o.name }}{{ o.renderer === 'replica' ? ' · 实景' : '' }}</option>
        </select>
        <span class="val">任务场景：{{ boundOption?.name ?? '—' }}</span>
        <span v-if="mode === 'replica' && replicaOk === false" class="label">（加载失败）</span>
      </div>
      <div class="status-item">
        <button class="btn btn-primary" style="padding: 2px 10px" :disabled="diagBusy" @click="runDiagnosis">
          {{ diagBusy ? 'AI 诊断中…' : 'AI 过程诊断（截图+HUD → GLM）' }}
        </button>
      </div>
    </div>


    <div
      v-show="!isYoloTask"
      ref="container"
      class="panel stage"
      :class="{ 'proto-dark-on': protoDark, 'proto-filter': protoFilter, 'proto-grid-on': protoGrid, 'stage-present': presenting, 'chrome-on': chromeOn }"
    >
      <!-- 【原型·票121】原色场景 + Palantir 外壳（四角框线/刻度/HUD，不加 filter） -->
      <PalantirFrame
        :active="chromeOn"
        label="ORIGINAL COLOR · LIVE"
        :readout="monitorReadout"
        readout-position="top"
        :readout-top-offset="78"
        :show-clock="false"
        label-offset="44%"
        live
      />
      <!-- 【原型·票105】暗色叠加：青绿网格 + 边缘暗角（scene/filter 档） -->
      <div
        v-if="!protoGrid && (protoDark || protoFilter)"
        class="proto-grid-overlay"
        :style="stackedMode ? { height: `${TOP_PCT}%`, width: '100%' } : { width: `calc(${TOP_PCT}%)` }"
      ></div>
      <!-- 【原型·票105】四分屏框线 + 标签（canvas 由 renderQuad 分四遍渲染） -->
      <div v-if="protoGrid" class="proto-quad" data-test="proto-quad">
        <div v-for="label in QUAD_LABELS" :key="label" class="proto-cell"><span>{{ label }}</span></div>
      </div>
      <!-- 票97 追加:3D 舞台全屏(right 让开右上小地图);票107:stacked 态右缘让位给整宽视口 -->
      <button
        class="btn stage-fs-btn"
        data-test="stage-fullscreen"
        :style="stackedMode ? { right: '12px' } : { right: `calc(${TOP_PCT}% + 12px)` }"
        :title="fsActive ? '退出全屏(Esc)' : '3D 窗口全屏'"
        @click="toggleFs"
      >{{ fsActive ? '退出全屏' : '全屏' }}</button>
      <!-- 视口分隔发丝线（票107：并排竖线 / stacked 横线，几何同源 paneDividerStyle） -->
      <div class="pane-divider" :style="paneDividerStyle"></div>

      <!-- 票64:高度色标图例(roof 场景+染色轨迹激活时;0..2×roof 与 3D 色带同源,
            刻度顶=最高、底=0,与渐变方向(to top: 0 在底)一致) -->
      <div v-if="roofInfo" class="roof-legend" :title="`轨迹按高度染色：0→${(roofInfo.roofM * 2).toFixed(0)} m（屋顶包络 ${roofInfo.roofM.toFixed(1)} m = 黄红分界）`">
        <div class="roof-legend-bar" :style="{ background: heightLegendGradient() }"></div>
        <div class="roof-legend-ticks">
          <span>{{ (roofInfo.roofM * 2).toFixed(0) }}</span>
          <span>{{ roofInfo.roofM.toFixed(0) }}(顶)</span>
          <span>0</span>
        </div>
      </div>

      <!-- 票105:碰撞几何列表展示框移除(占用大且遮挡画面;manifest 仍加载,airfiller 提示逻辑不变) -->

      <!-- 左视口：3D 俯视/自由视角 -->
      <div class="pane-tag" style="left: 12px; top: 12px">3D 俯视 · 自由视角</div>
      <!-- 【原型·票97】遮蔽判定状态 chip(?variant= 才出现;左窗恒全局,遮蔽叙事归右窗 FPV 徽标) -->
      <div
        v-if="protoVariant && !isYoloTask"
        class="pane-tag"
        style="left: 12px; top: 44px; text-transform: none; border-color: var(--warning)"
        data-test="proto-director-status"
      >
        原型·遮蔽判定 · {{ directorStatus.state === 'tunnel' ? '隧道遮蔽·FPV 主视图(左窗保持全局)' : '跟随·左窗全局' }} · 遮挡{{ directorStatus.occluded ? '中' : '无' }} {{ directorStatus.hold.toFixed(1) }}s
      </div>
      <!-- 票99:图层图例——碰撞保留/停用+视觉线框同屏判读(左下,让开底部操作提示行) -->
      <div v-if="layerLegendItems.length" class="layer-legend" data-test="layer-legend">
        <div v-for="it in layerLegendItems" :key="it.label" class="ll-row">
          <span class="ll-chip" :style="{ background: it.swatch }"></span><span>{{ it.label }}</span>
        </div>
      </div>
      <div class="overlay-hint left-hint">轨道相机：拖拽旋转 / 滚轮前进·后退 · 真模型机体=当前任务机型（放大到示意比例）</div>
      <div v-if="relayLabel" class="relay-chip" :style="stackedMode ? { left: '50%' } : { left: `calc(${rightPaneLeft} / 2)` }"><Icon name="swap" class="inline" />{{ relayLabel }}</div>
      <div v-if="boundTask?.kind === 'm4'" class="demo-badge" style="left: 12px; top: 44px">
        {{ actorModel }} · M4 训练任务 · 无实时遥测 · 机体静态呈现（进度见任务详情）
      </div>

      <!-- 右/下视口：第一人称 + 传感器覆层（票107：stacked 态标签落下视口，纵向错开深度小窗 +174px） -->
      <div
        class="pane-tag"
        :style="stackedMode ? { left: '14px', top: `calc(${TOP_PCT}% + 174px)` } : { left: `calc(${rightPaneLeft} + 14px)`, top: '174px' }"
      >第一人称 · 机载相机</div>
      <div
        v-if="demoOn"
        class="demo-badge"
        :style="stackedMode ? { right: '212px', top: `calc(${TOP_PCT}% + 174px)` } : { right: '212px', top: '174px' }"
      >演示航线 · 示例驱动非真实任务</div>
      <div v-if="!depthInsetHidden" class="inset-frame" :style="depthStyle"><span class="inset-label">DEPTH · 深度图</span></div>
      <div class="inset-frame map-frame">
        <canvas ref="minimapCanvas" class="minimap-canvas"></canvas>
        <span class="inset-label">MAP · 栅格地图</span>
      </div>
      <div class="inset-frame dashed sem-frame" :style="stackedMode ? { left: '14px' } : { left: `calc(${rightPaneLeft} + 14px)` }">
        <span class="inset-label">SEMANTIC · AI 语义标注（GLM①{{ semAnnotation ? ' · 已入库' : '' }}）</span>
        <div v-if="semAnnotation" class="sem-body">
          <div class="sem-type">{{ semAnnotation.sceneType }} · {{ semAnnotation.scene }}</div>
          <div v-for="el in semAnnotation.elements.slice(0, 4)" :key="el.label" class="sem-item">{{ el.label }}</div>
        </div>
        <div v-else class="sem-empty">该场景尚未 AI 语义标注（场景管理 → AI 增强）</div>
      </div>

      <div class="fpv-hud">
        <span class="hud-chip">HDG {{ hud.hdg.toFixed(0).padStart(3, '0') }}°</span>
        <span class="hud-chip">ALT {{ hud.alt.toFixed(1) }}m</span>
        <span class="hud-chip">SPD {{ hud.speed.toFixed(1) }}m/s</span>
      </div>

      <!-- 票 183:口径注记块(左视口右下角可折叠,避让右视口 MAP 帧/左下角图例组;监控页诚实口径) -->
      <div
        class="notes-panel"
        :class="{ collapsed: !notesOpen }"
        data-test="notes-panel"
        @pointerdown.stop
        @click.stop
        @wheel.stop
      >
        <button class="notes-head" data-test="notes-head" @click="notesOpen = !notesOpen">
          <span>口径注记</span>
          <span class="tag">如实</span>
          <span class="notes-fold">{{ notesOpen ? '▾' : '▸' }}</span>
        </button>
        <ul v-show="notesOpen" class="notes-body">
          <li>数据源=任务真遥测(WS 实时/回放样本)优先,无任务演示航线兜底(标「演示」);YOLO 微调无飞行语义,视口隐藏(票 92)</li>
          <li>双视口:左=轨道 3D(真模型机体)+右=第一人称机载;覆层=深度图/栅格地图/AI 语义</li>
          <li>呈现三档:mesh=Poisson 网格 · splat=3DGS 照片级 · 线框=三角线叠 splat(票 49/58)</li>
          <li>碰撞体=CoACD 凸包叠加(保留=青/停用=红,票 50)· 缺陷贴花=YOLO 训练渲染同口径(票 95)</li>
          <li>高度色标=轨迹按 0→2×屋顶包络染色(票 64);相对高度超屋顶标红</li>
        </ul>
      </div>

      <!-- 【原型·票97】隧道模式徽标(右视口 FPV 为主视图) -->
      <div
        v-if="protoVariant && directorStatus.state === 'tunnel'"
        class="demo-badge"
        style="right: 212px; top: 148px; color: var(--warning-text); border-color: var(--warning-text)"
      >隧道模式 · 第一人称为主视图(遮挡自动转场)</div>
    </div>

    <!-- 【原型·票121】演示模式浮层控制条（应用内 focus，页面状态不重建） -->
    <PresentBar
      v-if="presenting"
      :task="presentation.present.task"
      :scene="presentation.present.scene"
      :follow="presentation.present.follow"
      :has-follow="presentation.present.hasFollow"
      :fullscreen="fsActive"
      @toggle-follow="followCam = !followCam"
      @toggle-fullscreen="toggleFs"
      @exit="presentation.exitPresentation()"
    />

    <!-- 【原型·票121】任务简报 overlay（由任务中心/训练配置进入；目标页已在背后加载） -->
    <MissionBriefing
      :open="presentation.briefOpen"
      :task="briefTask"
      :scene="activeOption?.name ?? boundOption?.name ?? ''"
      :thumbnail="briefThumb"
      mode="monitor"
      @enter="enterBriefing"
      @skip="skipBriefing"
      @open-replay="openBriefReplay"
      @open-monitor="enterBriefing"
    />

    <!-- 票91 刀7:YOLO 微调面板(epoch 进度 + P/R/mAP50/mAP50-95/loss 曲线;数据源 progress.csv 轮询) -->
    <div v-if="boundTask?.kind === 'yolo_finetune'" class="panel" style="margin-top: 14px; padding: 12px 14px">
      <div class="panel-title" style="display: flex; align-items: center; gap: 10px">
        YOLO 微调遥测
        <span class="tag running">epoch {{ yoloEpoch ?? '—' }}{{ yoloTotalEpochs ? ` / ${yoloTotalEpochs}` : '' }}</span>
        <span class="stat-sub">
          P {{ pct(yoloLast.p) }} · R {{ pct(yoloLast.r) }} · mAP50 {{ pct(yoloLast.map50) }} ·
          mAP50-95 {{ pct(yoloLast.map5095) }} · loss {{ yoloLast.loss?.toFixed(2) ?? '—' }}
        </span>
        <router-link to="/yolo-effect" class="btn" style="margin-left: auto; text-decoration: none">缺陷分割评估 →</router-link>
        <router-link to="/defects-report" class="btn" style="text-decoration: none" title="票92:训练完成已自动以新权重重跑检出——报告页直接看">缺陷报告 →</router-link>
      </div>
      <div style="display: grid; grid-template-columns: 3fr 2fr; gap: 16px; margin-top: 8px">
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">检测指标（0-1）</div>
          <LineChart :series="yoloMetricSeries" :height="150" :y-min="0" :y-max="1" x-label="epoch" />
        </div>
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">总损失</div>
          <LineChart :series="yoloLossSeries" :height="150" x-label="epoch" />
        </div>
      </div>
    </div>

    <!-- 票 113.1：m4 训练实时遥测（1Hz WS；四指标复用 dog/LineChart；旧 5 列 run 缺列如实降级） -->
    <div v-if="boundTask?.kind === 'm4'" class="panel" style="margin-top: 14px; padding: 12px 14px">
      <div class="panel-title" style="display: flex; align-items: center; gap: 10px; flex-wrap: wrap">
        训练实时遥测（1Hz）
        <span class="tag" :class="trainConnected ? 'running' : ''">{{ trainConnected ? 'WS 推送中' : '未连接' }}</span>
        <span v-if="trainLatest" class="stat-sub">
          ep {{ trainLatest.episodes }} · t={{ trainLatest.t_s.toFixed(0) }}s · success
          {{ (trainLatest.success_rate * 100).toFixed(0) }}% · fall {{ (trainLatest.fall_rate * 100).toFixed(0) }}%
        </span>
        <span v-else class="stat-sub">
          运行中任务每秒推送最新训练行；已结束任务无实时流（曲线回看走回放页/实验管理）
        </span>
      </div>
      <div class="train-metrics-grid">
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">reward（ep_rew_mean）最新 {{ fmtMetric(trainLatest?.reward) }}</div>
          <LineChart :series="trainRewardSeries" :height="110" x-label="t/s" />
        </div>
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">步频（steps/s）最新 {{ fmtMetric(trainLatest?.step_rate, 1) }}</div>
          <LineChart :series="trainStepRateSeries" :height="110" x-label="t/s" />
        </div>
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">跌倒计数（累计 fall）最新 {{ fmtMetric(trainLatest?.fall_count, 0) }}</div>
          <LineChart :series="trainFallSeries" :height="110" x-label="t/s" />
        </div>
        <div>
          <div class="stat-sub" style="margin-bottom: 2px">跟踪 RMS（(1-quality)×0.5）最新 {{ fmtMetric(trainLatest?.track_rms, 3) }}</div>
          <LineChart :series="trainRmsSeries" :height="110" x-label="t/s" />
        </div>
      </div>
      <div v-if="!trainRows.length" class="stat-sub" style="margin-top: 6px">
        暂无训练指标行：任务未运行 / v1 旧 5 列 run 无 reward·steps·fall_count 列（success/fall/质量口径仍随 progress 更新）
      </div>
    </div>

    <!-- 票据 26 ④：AI 过程诊断结果（就地展示，AI 辅助建议非控制指令） -->
    <div v-if="diagBusy || diagErr || diagnosis" class="panel" style="margin-top: 14px; padding: 12px 14px; background: var(--bg-elevated)">
      <div class="panel-title" style="display: flex; align-items: center; gap: 8px">
        AI 过程诊断
        <span class="tag ai">GLM 多模态④</span>
      </div>
      <div v-if="diagBusy" class="stat-sub">诊断中…（3D 双视图截图 + HUD 上下文送 GLM-4V，约 2-70s）</div>
      <div v-else-if="diagErr" class="stat-sub" style="color: var(--warning)">诊断失败：{{ diagErr }}</div>
      <template v-else-if="diagnosis">
        <div class="status-bar" style="justify-content: flex-start; gap: 16px; margin: 8px 0">
          <div class="status-item">
            <span class="label">评估</span>
            <span class="val">
              <span class="tag" :class="diagnosis.interpretation.assessment === 'normal' ? 'done' : diagnosis.interpretation.assessment === 'abnormal' ? 'warn' : 'running'">
                {{ ASSESS_LABEL[diagnosis.interpretation.assessment] ?? diagnosis.interpretation.assessment }}
              </span>
            </span>
          </div>
          <div class="status-item">
            <span class="label">现状</span>
            <span class="val">{{ diagnosis.interpretation.situation }}</span>
          </div>
          <div class="status-item">
            <span class="label">模型</span>
            <span class="val mono">{{ diagnosis.model }}</span>
          </div>
        </div>
        <div v-if="diagnosis.interpretation.anomalies?.length" class="stat-sub" style="color: var(--warning)">
          异常征兆：{{ diagnosis.interpretation.anomalies.join('；') }}
        </div>
        <div v-if="diagnosis.interpretation.advice?.length" class="stat-sub" style="margin-top: 4px">
          建议：{{ diagnosis.interpretation.advice.join('；') }}
        </div>
      </template>
    </div>
  </div>
</template>

<style scoped>
.stage {
  padding: 0;
  height: 640px;
  position: relative;
  overflow: hidden;
}
/* 票 113.1：训练遥测四图网格（≤md 单列，与统一断点体系一致） */
.train-metrics-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 12px 16px;
  margin-top: 8px;
}
@media (max-width: 1024px) {
  .train-metrics-grid { grid-template-columns: 1fr; }
}
/* 【原型·票121】演示模式：stage 铺满应用内视口（shell 已隐藏） */
.stage.stage-present {
  height: 100dvh;
  border: 0;
}
/* 票97 追加:3D 舞台全屏 */
.stage:fullscreen {
  width: 100vw;
  height: 100vh;
  background: var(--bg-fullscreen);
}
/* 【原型·票105】CSS 后处理档：只压 canvas，不动场景本身 */
.stage.proto-filter :deep(canvas) {
  filter: saturate(0.45) brightness(0.5) contrast(1.18);
}
/* 【原型·票105】暗色叠加：细青网格 + 暗角，不拦交互 */
.proto-grid-overlay {
  position: absolute;
  left: 0;
  top: 0;
  bottom: 0;
  z-index: 4;
  pointer-events: none;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.1) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.1) 1px, transparent 1px);
  background-size: 48px 48px;
}
.proto-grid-overlay::after {
  content: '';
  position: absolute;
  inset: 0;
  background: radial-gradient(circle at 50% 45%, transparent 32%, rgba(4, 7, 9, 0.6) 100%);
}
/* 【原型·票105】四分屏：框线与单元格标签；渲染由 renderQuad 四遍 scissor 完成 */
.proto-quad {
  position: absolute;
  inset: 0;
  z-index: 4;
  display: grid;
  grid-template-columns: 1fr 1fr;
  grid-template-rows: 1fr 1fr;
  pointer-events: none;
}
.proto-cell {
  position: relative;
  border: 1px solid rgba(77, 191, 170, 0.24);
}
.proto-cell::after {
  content: '';
  position: absolute;
  inset: 0;
  opacity: 0.3;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.08) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.08) 1px, transparent 1px);
  background-size: 40px 40px;
}
.proto-cell span {
  position: absolute;
  left: 8px;
  top: 8px;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.4px;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 2px 6px;
}
/* 四分屏时既有双视口覆层让位（标签/深度窗/小地图/提示行） */
.stage.proto-grid-on .stage-fs-btn,
.stage.proto-grid-on .pane-divider,
.stage.proto-grid-on .pane-tag,
.stage.proto-grid-on .inset-frame,
.stage.proto-grid-on .fpv-hud,
.stage.proto-grid-on .demo-badge,
.stage.proto-grid-on .relay-chip,
.stage.proto-grid-on .layer-legend,
.stage.proto-grid-on .overlay-hint,
.stage.proto-grid-on .notes-panel {
  display: none;
}
.stage-fs-btn {
  position: absolute;
  top: 12px;
  z-index: 7;
  padding: 2px 10px;
  font-size: 12px;
}
/* 【原型·票121】外壳打开时把全屏按钮让到第二行，避开顶部居中的 ORIGINAL COLOR 标签 */
.stage.chrome-on .stage-fs-btn {
  top: 44px;
}
.pane-divider {
  position: absolute;
  top: 0;
  bottom: 0;
  width: 1px;
  background: var(--border);
  z-index: 4;
  pointer-events: none;
}
.pane-tag {
  position: absolute;
  z-index: 5;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 1px;
  text-transform: uppercase;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 3px 8px;
  pointer-events: none;
}
/* 票68 续：接力交棒标注 chip（显示层爬升省略提示，6s 自动消退）。
 * 票64 续（用户实拍实锤）：left:50% 是双视口整宽中心——chip 落在左右屏交界；
 * 改由模板绑定左视口宽度的一半（rightPaneLeft/2），CSS 只保留水平居中变换。 */
.relay-chip {
  position: absolute;
  top: 46px;
  transform: translateX(-50%);
  z-index: 6;
  font-size: 12px;
  color: var(--relay);
  background: rgba(34, 211, 238, 0.08);
  border: 1px solid rgba(34, 211, 238, 0.45);
  padding: 4px 12px;
  pointer-events: none;
}
/* 票64:高度色标图例(左下角,轨迹染色激活时显示) */
.roof-legend {
  position: absolute;
  left: 12px;
  bottom: 40px;
  z-index: 5;
  display: flex;
  gap: 6px;
  pointer-events: none;
}
.roof-legend-bar {
  width: 10px;
  height: 96px;
  border: 1px solid var(--border);
  border-radius: 2px;
}
.roof-legend-ticks {
  display: flex;
  flex-direction: column;
  justify-content: space-between;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  text-shadow: 0 1px 2px rgba(0, 0, 0, 0.6);
}
.overlay-hint {
  position: absolute;
  bottom: 10px;
  font-size: 12px;
  font-family: var(--mono);
  color: var(--text-secondary);
  z-index: 5;
  pointer-events: none;
}
.left-hint {
  left: 14px;
}
/* 票99:图层图例——碰撞保留/停用+视觉线框,两开同屏判读(颜色语义一张卡讲清) */
.layer-legend {
  position: absolute;
  left: 12px;
  bottom: 34px;
  z-index: 5;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 6px 10px;
  pointer-events: none;
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.layer-legend .ll-row {
  display: flex;
  align-items: center;
  gap: 6px;
}
.layer-legend .ll-chip {
  display: inline-block;
  width: 14px;
  height: 10px;
  border: 1px solid rgba(255, 255, 255, 0.25);
}
.inset-frame {
  position: absolute;
  z-index: 5;
  border: 1px solid var(--border);
  background: var(--overlay-soft);
  pointer-events: none;
}
.inset-frame.dashed {
  border-style: dashed;
  background: var(--overlay-faint);
}
.inset-label {
  position: absolute;
  left: 0;
  top: 0;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.8px;
  text-transform: uppercase;
  color: var(--text-secondary);
  background: var(--overlay);
  padding: 2px 6px;
  border-right: 1px solid var(--border);
  border-bottom: 1px solid var(--border);
}
.map-frame {
  top: 14px;
  right: 14px;
  width: 186px;
  height: 186px;
}
.minimap-canvas {
  display: block;
  width: 100%;
  height: 100%;
}
.sem-frame {
  bottom: 14px;
  width: 218px;
  height: 130px;
  padding: 30px 8px 6px;
  overflow: hidden;
}
.sem-body {
  margin-top: 2px;
}
.sem-type {
  font-size: 12px;
  color: var(--accent-text);
  letter-spacing: 0.04em;
  margin-bottom: 4px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.sem-item {
  font-size: 12px;
  color: var(--text-secondary);
  border-left: 2px solid var(--accent-dim);
  padding-left: 6px;
  margin-bottom: 2px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.sem-empty {
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.7;
}
.demo-badge {
  position: absolute;
  top: 174px;
  z-index: 6;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.8px;
  color: var(--warning);
  background: var(--overlay);
  border: 1px solid var(--warning);
  padding: 2px 8px;
  pointer-events: none;
}
.fpv-hud {
  position: absolute;
  bottom: 14px;
  right: 14px;
  display: flex;
  gap: 6px;
  z-index: 6;
  pointer-events: none;
}
.hud-chip {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-primary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 3px 8px;
  font-variant-numeric: tabular-nums;
}

/* —— 票 183:口径注记块(形态移植自 DogReplayView 183 刀;左视口右下角,避让右视口 MAP 帧) —— */
.notes-panel {
  position: absolute;
  right: calc(44% + 12px);
  bottom: 10px;
  width: 252px;
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  z-index: 26;
}

.notes-head {
  display: flex;
  align-items: center;
  gap: 6px;
  width: 100%;
  background: transparent;
  border: none;
  color: var(--text-secondary);
  font-size: 12px;
  padding: 4px 8px;
  cursor: pointer;
  text-align: left;
}

.notes-fold {
  margin-left: auto;
  color: var(--text-muted);
}

.notes-body {
  margin: 0;
  padding: 2px 10px 6px 12px;
  list-style: none;
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.7;
}
</style>

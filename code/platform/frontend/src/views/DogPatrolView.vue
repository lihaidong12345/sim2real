<script setup lang="ts">
/**
 * 票 118 · 狗巡检雷达(场景 3D + 真射线扫描 + 已知位姿建图)。
 * - 会话:POST /api/patrol/start(场景模式+--lidar 网关,t117nav4 crab 律策略,环线/覆盖任务)
 *   → /ws/patrol 推流(state 10Hz / scan 扫描帧 / cloud 1Hz / map 2s);
 * - 3D:场景 glb(ENU z-up 烘焙,RotX(-90°) 回正,与航线编辑器同帧)+ dogActor(真关节)
 *   + 累积点云(THREE.Points,b64 int16 cm)+ 最新扫描高亮点 + 扫描扇面(配置值)
 *   + 扫掠动画(可视化节奏,非实测扫描时序);
 * - 右栏:三态占据栅格画布(已知位姿建图——真值位姿累积,非 SLAM)+ 遥测/诚实标注。
 * - 票 173:左上角点云三维地形图面板(俯视高程栅格,配色与主视口 pointColor 同源,
 *   可拖拽停靠/可收起;数据源=既有 cloud/state 帧,零后端改动;航点叠加=走过轨迹
 *   面包屑+进度数字——航点坐标不在 WS 帧)。
 * - 诚实标注(票 118 设计点 5):「扫描范围(配置值)」与「实际命中(仿真结果)」分列;
 *   L2 地图恒标「已知位姿建图」。
 */
import { onBeforeUnmount, onMounted, reactive, ref, computed, watch } from 'vue'
import { useRouter } from 'vue-router'
import {
  api,
  type PatrolCustomPlan,
  type PatrolNavPlan,
  type PatrolSceneInfo,
  type PatrolSession,
  type PriorMapSummary,
  type StaticObstacleSpec,
  type TraversabilityPayload,
} from '@/api/client'
import { createDogActor, type DogActor } from '@/three/dogActor'
import { addOutdoorGround, loadApronGlb, setupOutdoorSky } from '@/three/outdoorStage'
import { buildCoverageLayer, buildScanCloudLayer, type CoverageLayer, type ScanCloudLayer } from '@/three/coverageLayer'
import { heightColor as pointColor, TerrainGrid, type TerrainMode } from '@/three/terrainPanel'
import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'

const router = useRouter()

/* —— 会话与表单 —— */
const session = reactive<PatrolSession>({
  status: 'idle', scene: null, mode: null, port: 8424, policy: null,
  lidar: null, task_id: null, started_at: null, pid: null, state: null,
})
const starting = ref(false)
const stopping = ref(false)
const scenes = ref<PatrolSceneInfo[]>([])
const presets = ref<Record<string, Record<string, any>>>({})
const sceneSel = ref('kannonzaki')
const modeSel = ref<'loop' | 'coverage' | 'navigate'>('loop')
const presetSel = ref('')
const budgetS = ref(300)
const errorMsg = ref('')
const lastState = ref<Record<string, any> | null>(null)
const lidarSummary = ref<Record<string, any> | null>(null)
const mapStats = ref<Record<string, any> | null>(null)
const scanSeq = ref(0)
const cloudN = ref(0)

const sceneInfo = computed(() => scenes.value.find(s => s.scene === sceneSel.value) ?? null)
const coverageAvailable = computed(() => sceneInfo.value?.has_coverage === true)

/* —— 票 174:预设观测域三分(2D 现役 tier 缺省 / 3D 在线试跑 online_trial=no-go
 *      标注 / 3D 离线建图 offline_only=灰显不可选,票 177 扫描管线专用) —— */
const stockPresets = computed(() => Object.entries(presets.value).filter(([, p]) => !p?.tier))
const trialPresets = computed(() => Object.entries(presets.value).filter(([, p]) => p?.tier === 'online_trial'))
const offlinePresets = computed(() => Object.entries(presets.value).filter(([, p]) => p?.tier === 'offline_only'))
const curPreset = computed(() => presets.value[presetSel.value] ?? null)
const curPresetOffline = computed(() => curPreset.value?.offline_only === true)
const presetLayerN = (p: any): number =>
  typeof p?.layers === 'number' ? p.layers : (p?.layers?.length ?? 1) // 离线档 layers=环数(整型)
const presetRate = (p: any): number =>
  Math.round(Number(p?.rays ?? 0) * presetLayerN(p) * Number(p?.rate_hz ?? 0)) // 点率=rays×层数×Hz

/* —— 票 172:出生点自选(缺省 = dog_loop.json spawn_enu;地图点选 → 后端可走栅格校验) —— */
const spawnPickMode = ref(false)
const spawnPick = ref<[number, number] | null>(null)
const defaultSpawnText = computed(() => {
  const s = sceneInfo.value?.spawn_enu
  return s ? `缺省 (${Number(s[0]).toFixed(1)}, ${Number(s[1]).toFixed(1)})` : '缺省(场景固化)'
})

/* —— 票 209 刀 4:出生点候选(per-scene 预置快捷点;用户点名「出生点候选,应在场景
 * 地面上而非程序化地形里」)。hautefort 四点=可走栅格核验过的北部广场散点
 * (row_segs y23.8 walkable x∈[−8.3,31.1];y≈26.5/29.5 行全可走;GLB 铺面 z≈0.33
 * 三源同帧)——缺省点即候选 1。候选仅快捷设值,可走性仍由后端
 * validate_spawn_walkable 兜底;其余场景无候选=仅缺省+地图点选。 —— */
const SCENE_SPAWN_CANDIDATES: Record<string, Array<[number, number]>> = {
  hautefort: [[-2, 23.8], [-6, 26.5], [2, 26.5], [-2, 29.5]],
}
const spawnCandidates = computed(() => SCENE_SPAWN_CANDIDATES[sceneSel.value] ?? [])
const spawnPresets = computed(() => sceneInfo.value?.spawn_presets ?? [])
function pickCandidate(c: [number, number]): void {
  spawnPick.value = [c[0], c[1]]
  setSpawnMarker(spawnPick.value)
  spawnPickMode.value = false
}
function pickPresetSpawn(enu: [number, number, number]): void {
  spawnPick.value = [enu[0], enu[1]]
  setSpawnMarker(spawnPick.value)
  spawnPickMode.value = false
}

/* —— WS /ws/patrol —— */
let ws: WebSocket | null = null
const wsOpen = ref(false)
let pingTimer = 0

function wsUrl(): string {
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws/patrol`
}

function connectWs(): void {
  ws = new WebSocket(wsUrl())
  ws.onopen = () => {
    wsOpen.value = true
    pingTimer = window.setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ type: 'ping' }))
    }, 5000)
  }
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data)
      if (msg.type === 'frame') {
        // 票 214 决策⑤:50Hz 逐物理帧(网关帧环 seq 增量)——插值缓冲主通道
        posePush(msg.frame)
        trailTick++
        if (trailTick % 10 === 0) pushTrail(msg.frame) // ≈10Hz 面包屑采样节奏同旧
      } else if (msg.type === 'state') {
        lastState.value = msg.state // 10Hz 完整态(HUD/雷达摘要/终局)
        if (msg.state?.lidar3d?.enabled) lidarSummary.value = msg.state.lidar3d
        else if (msg.state?.lidar) lidarSummary.value = msg.state.lidar
        if (poseCur == null) posePush(msg.state) // 帧通道缺席时的兜底(旧协议兼容)
      } else if (msg.type === 'session') {
        Object.assign(session, msg) // 票 182:终局态自愈(ended 帧→chip 翻「已结束」)
        if (Array.isArray(msg.obstacles)) rebuildObstacleMeshes(msg.obstacles)
      } else if (msg.type === 'scan') {
        scanSeq.value = msg.n_hits != null ? scanSeq.value + 1 : scanSeq.value
        applyScanFrame(msg)
      } else if (msg.type === 'scan3d') {
        scanSeq.value = msg.frame?.n_hits != null ? scanSeq.value + 1 : scanSeq.value
        applyScan3dFrame(msg.frame)
      } else if (msg.type === 'nav_path') {
        if (Array.isArray(msg.waypoints)) {
          liveNavWaypoints.value = msg.waypoints
          rebuildNavVisuals()
        }
        if (Array.isArray(msg.obstacles) && msg.obstacles.length) {
          rebuildObstacleMeshes(msg.obstacles)
        }
      } else if (msg.type === 'cloud') {
        applyCloudFrame(msg)
      } else if (msg.type === 'map') {
        applyMapFrame(msg)
      } else if (msg.type === 'cam') {
        camFrame.value = msg
        camBoxes.value = Array.isArray(msg.boxes) ? msg.boxes : []
      } else if (msg.type === 'error') {
        errorMsg.value = String(msg.detail)
      }
    } catch {
      /* 非 JSON 帧忽略 */
    }
  }
  ws.onclose = () => {
    wsOpen.value = false
    window.clearInterval(pingTimer)
  }
}

function disconnectWs(): void {
  ws?.close()
  ws = null
  wsOpen.value = false
  window.clearInterval(pingTimer)
}

/* —— 3D 舞台 —— */
const stageEl = ref<HTMLElement | null>(null)
let renderer: THREE.WebGLRenderer | null = null
let scene3: THREE.Scene | null = null
let camera: THREE.PerspectiveCamera | null = null
let actor: DogActor | null = null
let raf = 0
let lastFrameT = 0
let sceneGlb: THREE.Object3D | null = null
let dogPlaced = false // 票 186:首个 state 帧真位姿落位前不显示狗(缺省原点位姿=高程>0 场景半埋)

/* —— 票 214 决策⑤:50Hz 推送 × 60fps 渲染的帧间插值缓冲 ——
 * 后端 ws 提频到 50Hz(每物理帧全量关节角+基座位姿),前端渲染循环对相邻两帧
 * 线性插值(位置 lerp;姿态四元数 Nlerp 起步;关节角 12 维逐项 lerp;足接触取最新帧
 * 离散值),根治旧 10Hz 直套的滑步观感。显示滞后一个帧间隔(20ms)换全程连续。 */
interface DogPoseFrame {
  recv: number
  x: number
  y: number
  z: number
  quat: number[] | null
  joints: number[] | null
  contacts: boolean[] | null
}
let posePrev: DogPoseFrame | null = null
let poseCur: DogPoseFrame | null = null
let trailTick = 0
const _qa0 = new THREE.Quaternion()
const _qa1 = new THREE.Quaternion()
const _qmix = new THREE.Quaternion()

function posePush(s: Record<string, any> | null): void {
  if (!s) return
  const f: DogPoseFrame = {
    recv: performance.now(),
    x: typeof s.x === 'number' ? s.x : 0,
    y: typeof s.y === 'number' ? s.y : 0,
    z: typeof s.base_z === 'number' ? s.base_z : (typeof s.z === 'number' ? s.z : 0.3),
    quat: Array.isArray(s.quat) ? s.quat : null,
    joints: Array.isArray(s.joint_pos) ? s.joint_pos : null,
    contacts: Array.isArray(s.foot_contacts) ? s.foot_contacts.map((v: any) => !!v) : null,
  }
  if (poseCur && f.recv - poseCur.recv < 1) return // 轮询快于控制步的同拍帧不推演
  posePrev = poseCur
  poseCur = f
}

function applyDogPose(now: number): void {
  if (!actor || !poseCur) return
  const a = posePrev
    ? Math.min(1, Math.max(0, (now - poseCur.recv) / Math.max(1, poseCur.recv - posePrev.recv)))
    : 1
  const lerp = (p: number, c: number) => p + (c - p) * a
  const x = posePrev ? lerp(posePrev.x, poseCur.x) : poseCur.x
  const y = posePrev ? lerp(posePrev.y, poseCur.y) : poseCur.y
  const z = posePrev ? lerp(posePrev.z, poseCur.z) : poseCur.z
  let quat: number[] | null = null
  if (poseCur.quat && posePrev?.quat && poseCur.quat.length >= 4 && posePrev.quat.length >= 4) {
    // Nlerp:dot<0 先翻最短弧,线性插值后归一(决策⑤起步口径)
    _qa0.set(posePrev.quat[1], posePrev.quat[2], posePrev.quat[3], posePrev.quat[0])
    _qa1.set(poseCur.quat[1], poseCur.quat[2], poseCur.quat[3], poseCur.quat[0])
    if (_qa0.dot(_qa1) < 0) _qa1.set(-_qa1.x, -_qa1.y, -_qa1.z, -_qa1.w)
    _qmix.set(
      (1 - a) * _qa0.x + a * _qa1.x,
      (1 - a) * _qa0.y + a * _qa1.y,
      (1 - a) * _qa0.z + a * _qa1.z,
      (1 - a) * _qa0.w + a * _qa1.w,
    ).normalize()
    quat = [_qmix.w, _qmix.x, _qmix.y, _qmix.z] // 回 MuJoCo wxyz 口径(setBase 约定)
  } else {
    quat = poseCur.quat
  }
  let joints: number[] | null = null
  if (poseCur.joints && posePrev?.joints && posePrev.joints.length === poseCur.joints.length) {
    const pj = posePrev.joints
    joints = poseCur.joints.map((c, i) => lerp(pj[i], c))
  } else {
    joints = poseCur.joints
  }
  actor.setBase(x, y, z, quat)
  dogPlaced = true // 票 186:首个真位姿落位(缺省原点位姿不显示,防高程>0 场景半埋假位置)
  actor.setJoints(joints)
  actor.setContacts(poseCur.contacts)
}

/* 点云:累积(b64 int16 cm → Float32 world ENU→three)+ 最新扫描高亮 */
// 票 174:容量随层数自适应(基准=单层 16 万;4 线试跑档 ×4=64 万,钳制上限 4×
// =LAYERS_RANGE 上界;离线档 48 环不适用会话),startSession 按预设容量变化才重建。
const CLOUD_CAP_BASE = 160000
const CLOUD_CAP_MAX = CLOUD_CAP_BASE * 4
let cloudCap = CLOUD_CAP_BASE
let terrainBuf = new Float32Array(cloudCap * 3) // 票 173:ENU 米制点(喂地形面板整帧重建)
let cloudPts: THREE.Points | null = null
let cloudPos: Float32Array | null = null
let cloudCol: Float32Array | null = null
let hotPts: THREE.Points | null = null
let hotPos: Float32Array | null = null
const HOT_CAP = 4096
let sectorMesh: THREE.Mesh | null = null
let sectorRing: THREE.LineLoop | null = null
let sweepGroup: THREE.Group | null = null
let sweepLine: THREE.Mesh | null = null

/* 相机:跟狗+拖拽环绕+滚轮缩放(场景系米制,大场景默认拉远) */
const camOrbit = reactive({ az: Math.PI * 0.75, el: 0.5, dist: 16 })
let dragging = false
let lastPx = 0
let lastPy = 0
let dragDist = 0

/* —— 票 180 刀 2:相机跟随预设(参考 Web SLAM Viewer:Third/Free/First+Focus) —— */
type CamMode = 'third' | 'free' | 'first'
const camMode = ref<CamMode>('third')
const freeLook = new THREE.Vector3(0, 0.7, 0) // 自由档冻结注视点(不随狗;「回到狗」回中)
let firstYaw = 0 // 第一人称 heading 缓存(quat 缺帧时沿用)
/** ZYX yaw 提取(quat=wxyz MuJoCo;与网关 waypoint_nav.quat_yaw 同式,票 179 口径)。 */
function quatYawW(q: number[]): number {
  const w = q[0] ?? 1
  const x = q[1] ?? 0
  const y = q[2] ?? 0
  const z = q[3] ?? 0
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}
/** 「回到狗」一键回中:注视点移到狗位(任意模式可用;free 档跳转不恢复跟随)。 */
function focusDog(): void {
  if (!actor) return
  const p = actor.position()
  freeLook.set(p.x, Math.max(p.y, 0.4) + 0.3, p.z)
}

function onDragStart(e: PointerEvent): void {
  dragging = true
  dragDist = 0
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragMove(e: PointerEvent): void {
  if (!dragging) return
  dragDist += Math.abs(e.clientX - lastPx) + Math.abs(e.clientY - lastPy)
  camOrbit.az -= (e.clientX - lastPx) * 0.006
  camOrbit.el = Math.max(0.05, Math.min(1.45, camOrbit.el + (e.clientY - lastPy) * 0.005))
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragEnd(): void {
  dragging = false
}
function onWheel(e: WheelEvent): void {
  camOrbit.dist = Math.max(2, Math.min(120, camOrbit.dist + e.deltaY * 0.02))
}

/* —— 票 172:地图点选出生点(点选模式;拖拽环绕位移 >6px 视为拖拽不误选) —— */
const raycaster = new THREE.Raycaster()
const pickNdc = new THREE.Vector2()
const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0)

/* 票 209 刀 4:点选射线打场景网格(GLB+apron 视觉地基),未装载/落空回退 z=0 平面。
 * t265「画范围失败」真根因=低机位下 z=0 平面交点过冲(过冲≈目标高程/tan 俯角,
 * 点击视觉目标≠报文坐标,t265 三点「自洽」实为南庭院地标 vs 北广场 PLY 错位对比);
 * 命中场景面后 ENU=(x,−z) 即所见即所得。 */
function pickStagePoint(e: PointerEvent): [number, number] | null {
  if (!renderer || !camera) return null
  const rect = renderer.domElement.getBoundingClientRect()
  pickNdc.set(
    ((e.clientX - rect.left) / rect.width) * 2 - 1,
    -((e.clientY - rect.top) / rect.height) * 2 + 1,
  )
  raycaster.setFromCamera(pickNdc, camera)
  const targets = [sceneGlb, apronObj].filter((o): o is THREE.Object3D => !!o)
  if (targets.length) {
    const hits = raycaster.intersectObjects(targets, true)
    if (hits.length) return [hits[0].point.x, -hits[0].point.z]
  }
  const hit = new THREE.Vector3()
  if (!raycaster.ray.intersectPlane(groundPlane, hit)) return null
  return [hit.x, -hit.z]
}

/* 票 209 刀 4:场景地面标高查询(自上而下打 GLB/apron;未装载/未命中=0.05 缺省)——
 * 出生点标记/范围多边形随地形落面(轻票「多边形顶点固定高度 0.06 渲染,>0.06
 * 地形处被埋」同刀修;hautefort 广场铺面 z≈0.33~0.39,固定 0.06 必被埋)。 */
const probeRay = new THREE.Raycaster()
function sceneGroundY(x: number, y: number): number {
  const targets = [sceneGlb, apronObj].filter((o): o is THREE.Object3D => !!o)
  if (!targets.length) return 0.05
  probeRay.set(new THREE.Vector3(x, 60, -y), new THREE.Vector3(0, -1, 0))
  const hits = probeRay.intersectObjects(targets, true)
  return hits.length ? hits[0].point.y : 0.05
}

function onStageClick(e: PointerEvent): void {
  if (dragDist > 6) return
  const hit = pickStagePoint(e)
  if (!hit) return
  // 0.1m 量化(可走栅格 0.2~0.5m 格)
  const sx = Math.round(hit[0] * 10) / 10
  const sy = Math.round(hit[1] * 10) / 10
  if (spawnPickMode.value) {
    spawnPick.value = [sx, sy]
    setSpawnMarker(spawnPick.value)
  } else if (navPickMode.value === 'goal') {  // 票 218:navigate 模式点选多目标点
    navGoals.value.push([sx, sy])
    rebuildNavVisuals()
    if (priorSel.value) void planNavPreview()
  } else if (navPickMode.value === 'obstacle') {  // 票 218:点选放置未建图静态路障
    navObstacles.value.push({
      type: 'box',
      pos: [sx, sy],
      size: [1.2, 0.8, 0.9],
      yaw_deg: 0,
      label: `路障 ${navObstacles.value.length + 1}`,
    })
    rebuildObstacleMeshes(navObstacles.value)
  } else if (rangePickMode.value) {  // 票 175:画范围——逐点追加多边形顶点
    rangePts.value.push([sx, sy])
    rebuildRangeMesh()
  }
}

/* —— 票 175:自定义范围建图(画范围→生成计划→会话执行→建图覆盖核算) —— */
const rangePickMode = ref(false)
const rangePts = ref<[number, number][]>([])
const rangePlan = ref<PatrolCustomPlan | null>(null)
const planLoading = ref(false)
const rangeCovPct = ref<number | null>(null) // 观测格∩范围 / 范围可走格(map 帧驱动)
let rangeMesh: THREE.Group | null = null
let mapCells: Uint8Array | null = null // 占据栅格原样字节(0=unknown 1=free 2=occupied)

function toggleSpawnPick(): void {
  spawnPickMode.value = !spawnPickMode.value
  if (spawnPickMode.value) {
    rangePickMode.value = false
    navPickMode.value = 'none'
  }
}

function toggleRangePick(): void {
  rangePickMode.value = !rangePickMode.value
  if (rangePickMode.value) {
    spawnPickMode.value = false // 与出生点/导航目标/路障点选互斥
    navPickMode.value = 'none'
  }
}

function undoRangePt(): void {
  rangePts.value.pop()
  rebuildRangeMesh()
}

function clearRange(): void {
  rangePts.value = []
  rangePlan.value = null
  rangeCovPct.value = null
  if (!navPlan.value?.waypoints_enu?.length) {
    liveNavWaypoints.value = []
    rebuildNavVisuals()
  }
  rebuildRangeMesh()
}

function clearPlan(): void {
  rangePlan.value = null
  rangeCovPct.value = null
  if (!navPlan.value?.waypoints_enu?.length) {
    liveNavWaypoints.value = []
    rebuildNavVisuals()
  }
}

async function genPlan(): Promise<void> {
  if (rangePts.value.length < 3 || planLoading.value) return
  planLoading.value = true
  errorMsg.value = ''
  try {
    rangePlan.value = await api.patrolPlanCustom({
      scene: sceneSel.value,
      polygon: rangePts.value,
      spacing: 4.0,
      shape: 'v4',
      map_id: priorSel.value || null,
      start_enu: spawnPick.value ?? null,
    })
    if (rangePlan.value?.waypoints_enu?.length) {
      liveNavWaypoints.value = [...rangePlan.value.waypoints_enu]
      rebuildNavVisuals()
    }
  } catch (e: any) {
    errorMsg.value = `规划失败: ${e?.message ?? e}`
  } finally {
    planLoading.value = false
  }
}

/** 多边形可视化:顶点小方块 + 环线(≥3 点闭合,<3 点开放折线)。 */
function rebuildRangeMesh(): void {
  if (!scene3) return
  if (rangeMesh) {
    scene3.remove(rangeMesh)
    rangeMesh = null
  }
  if (!rangePts.value.length) return
  const g = new THREE.Group()
  const v = new THREE.Vector3()
  const pos: number[] = []
  for (const p of rangePts.value) {
    enuToThree(p[0], p[1], sceneGroundY(p[0], p[1]) + 0.06, v) // 刀4:顶点随地形落面(固定 0.06 会被铺面埋没)
    pos.push(v.x, v.y, v.z)
    const mk = new THREE.Mesh(
      new THREE.SphereGeometry(0.18, 10, 8),
      new THREE.MeshBasicMaterial({ color: 0xe8b74a, depthWrite: false }))
    mk.position.copy(v)
    g.add(mk)
  }
  if (rangePts.value.length >= 3) pos.push(pos[0], pos[1], pos[2]) // 闭环
  const lg = new THREE.BufferGeometry()
  lg.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3))
  const line = new THREE.Line(lg, new THREE.LineBasicMaterial({
    color: 0xe8b74a, transparent: true, opacity: 0.9, depthWrite: false }))
  g.add(line)
  rangeMesh = g
  scene3.add(g)
}

/** 覆盖核算(map 帧 2s 驱动):观测格(free|occupied)中心落 range_mask(范围∩可走
 *  位图)计数 / 范围可走格——票面「命中栅格∩范围/范围可走栅格」精确口径
 *  (无掩码版 E2E 实证射线穿越观测越可走分母 → 覆盖过早 100%,已废弃)。 */
function computeRangeCoverage(): void {
  const mask = rangePlan.value?.range_mask
  if (!rangePlan.value || !mapCells || !mapMeta || !mask?.rows?.length) {
    rangeCovPct.value = null
    return
  }
  const { res, x0, y0, nx, ny } = mapMeta
  let obs = 0
  for (let iy = 0; iy < ny; iy++) {
    const cy = y0 + (iy + 0.5) * res
    const mrow = (cy - mask.y0) / mask.res
    const miy = Math.floor(mrow)
    if (!(miy >= 0 && miy < mask.ny)) continue
    const row = mask.rows[miy]
    for (let ix = 0; ix < nx; ix++) {
      if (!mapCells[iy * nx + ix]) continue
      const cx = x0 + (ix + 0.5) * res
      const mix = Math.floor((cx - mask.x0) / mask.res)
      if (!(mix >= 0 && mix < mask.nx)) continue
      if (row[mix] === '1') obs++
    }
  }
  rangeCovPct.value = Math.min(100, (obs / Math.max(rangePlan.value.range_walkable_cells, 1)) * 100)
}

function resetSpawn(): void {
  spawnPick.value = null
  setSpawnMarker(null)
}

/** ENU(z-up)→three(Y-up):(x, z, -y);方位角 θ(ENU)与 three 绕 Y 旋转同值。 */
function enuToThree(x: number, y: number, z: number, out: THREE.Vector3): THREE.Vector3 {
  return out.set(x, z, -y)
}

function buildStage(): void {
  const el = stageEl.value
  const canvas = el?.querySelector('canvas')
  if (!el || !canvas) return
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1))
  renderer.setSize(el.clientWidth, el.clientHeight, false)
  scene3 = new THREE.Scene()
  // 票 172:天空盒+太阳+地平线雾+斑驳地面 = 无人机场景同款(outdoorStage,票 53/131 口径);
  // 相机 far 1200→2500(Sky scale 1800 须 < far,同 useThreeView 红线口径)
  setupOutdoorSky(scene3)
  camera = new THREE.PerspectiveCamera(55, el.clientWidth / Math.max(el.clientHeight, 1), 0.1, 2500)
  scene3.add(new THREE.HemisphereLight(0xdfe6ee, 0x2c313a, 1.35))
  addOutdoorGround(scene3, 90, renderer.capabilities.getMaxAnisotropy())
  actor = createDogActor(scene3, 'b2')
  actor.setTier('L3')
  buildPointClouds()
  buildSweep()
  buildSpawnMarker()
}

let glbLoadedUrl: string | null = null
let glbWantedUrl: string | null = null
let glbChain: Promise<void> = Promise.resolve()

/* —— 票 209 刀 4(t266 终勘·勘误):场景 GLB/物理 npz/PLY 三源同帧——GLB 渲染零偏移
 *  =正确口径。t265 曾「定案」hautefort 视觉南偏 23.8m 并落地渲染期 position 补偿;
 *  刀 4 用户截图三疑点(覆盖训练狗在地面之下/裙带面(apron)留原地/出生点不在场景地面)
 *  全部为该补偿的直接后果(建筑被抬 +23.8 与裙带/物理脱钩),已回退。
 *  终勘证据(.scratch/scripts/t266/runs/probe_frame_t266.json):
 *  ① spawn (-2,23.8) 三源 z 逐值对照=npz(hfield 源)0.350(src=1 观测)/GLB floor 0.329/
 *    PLY(177 管线云)0.342~0.358——厘米级同帧同高;
 *  ② GLB×PLY 立面带互相关峰 (+2,−2)≈零偏移;街面带峰 (+2,−20)=南北双广场互配陷阱
 *    (=t265 误诊根源:南庭院地标点击 vs 北广场 PLY 带错位对比);
 *  ③ meta.bbox_local_m=GLB raw bbox(后端场景帧=GLB-local,walk 栅格域=bbox+apron 留量);
 *  ④ R4 卡滞点 (7.5,24) 处 GLB 零顶点=npz src=0 空域——「东墙屏障」实为广场东缘跌落
 *    (坪缘坎),D2 结构感知可走性记账面不变。
 *  t265 真根因=点选射线∩z=0 平面低机位过冲(本刀已改 raycast 场景网格)。 —— */

/** 票 172:装载串行化+最后意愿优先——预取语义保留(挂载即拉),但切场景 A→B 时不再
 *  并发双解析(66~135MB 各一份=主线程冻结加剧实锤路径):链式排队,迟到结果按意愿丢弃。
 *  换装期间旧场景保持可见(先卸后载的黑屏窗口消除)。 */
function loadSceneGlb(url: string): Promise<void> {
  glbWantedUrl = url
  glbChain = glbChain.then(async () => {
    if (!scene3) return
    const target = glbWantedUrl
    if (!target || target === glbLoadedUrl) return // 已加载去重(票 135 口径不变)
    if (sceneGlb) {
      scene3.remove(sceneGlb)
      sceneGlb = null
      glbLoadedUrl = null
    }
    try {
      const gltf = await new GLTFLoader().loadAsync(target)
      if (glbWantedUrl !== target) return // 装载期间又切场景:丢弃迟到结果,链上下一轮装最新意愿
      sceneGlb = gltf.scene
      sceneGlb.rotation.x = -Math.PI / 2 // ENU z-up 烘焙 → three Y-up(与 replica.ts 同口径)
      scene3.add(sceneGlb)
      sceneGlb.updateMatrixWorld(true)
      glbLoadedUrl = target
      applyLayers() // 票 180:新场景按图层开关可见性
    } catch (e) {
      console.warn('[patrol] 场景 glb 加载失败(点云/地图仍可用):', e)
      glbLoadedUrl = null
    }
  })
  return glbChain
}

/* —— 票 172:apron 视觉地基(票 131)随场景换装;无 _ground.glb 资产的场景静默无地基 —— */
let apronObj: THREE.Object3D | null = null
let apronLoadedUrl: string | null = null
let apronWantedUrl: string | null = null
let apronChain: Promise<void> = Promise.resolve()

function loadSceneApron(sceneName: string): Promise<void> {
  const url = `/assets/replica/${sceneName}_ground.glb`
  apronWantedUrl = url
  apronChain = apronChain.then(async () => {
    if (!scene3 || apronWantedUrl !== url) return
    if (url === apronLoadedUrl) return
    if (apronObj) {
      scene3.remove(apronObj)
      apronObj = null
      apronLoadedUrl = null
    }
    const obj = await loadApronGlb(scene3, url)
    if (apronWantedUrl !== url) {
      obj?.removeFromParent() // 装载期间又切场景:丢弃迟到结果
      return
    }
    if (obj) {
      apronObj = obj
      apronLoadedUrl = url
      applyLayers() // 票 180:新地基按图层开关可见性
    }
  })
  return apronChain
}

/* —— 票 180 刀 2:图层开关组(RViz 参考:图层开关;缺省全开=零回退) ——
 * 票 206 件②:增「可走栅格」(coverage_walk.npz,177 契约)与「扫描点云(177)」
 * (离线管线产物)两图层,随场景换装重建;透明度面板可调。
 * 票 216(M2 三层叠加):增「先验地图」(assets/maps 0.20m 降采样轻量档,半透明)与
 * 「缺陷锚定」(预注册实例 3D 锚,诚实口径同 170B=非实时检测)两图层。 */
type LayerKey = 'cloud' | 'hot' | 'sweep' | 'sector' | 'grid' | 'cloud177' | 'prior3d' | 'trav3d' | 'navpath' | 'obstacles3d' | 'sceneObstacles' | 'defects3d' | 'glb' | 'apron'
const layers = reactive<Array<{ key: LayerKey; label: string; on: boolean }>>([
  { key: 'cloud', label: '累积点云', on: true },
  { key: 'hot', label: '最新扫描', on: true },
  { key: 'sweep', label: '扫掠线', on: true },
  { key: 'sector', label: '扇面', on: true },
  { key: 'grid', label: '可走栅格', on: true },
  { key: 'cloud177', label: '扫描点云(177)', on: true },
  { key: 'prior3d', label: '先验地图', on: true },
  { key: 'trav3d', label: '可通行性', on: true },
  { key: 'navpath', label: '规划路径', on: true },
  { key: 'obstacles3d', label: '路障', on: true },
  { key: 'sceneObstacles', label: '场景障碍', on: false },
  { key: 'defects3d', label: '缺陷锚定', on: true },
  { key: 'glb', label: '场景网格', on: true },
  { key: 'apron', label: '视觉地基', on: true },
])
function applyLayers(): void {
  const on = (k: LayerKey): boolean => layers.find(l => l.key === k)?.on ?? true
  if (cloudPts) cloudPts.visible = on('cloud')
  if (hotPts) hotPts.visible = on('hot')
  if (sweepGroup) sweepGroup.visible = on('sweep')
  if (sectorMesh) sectorMesh.visible = on('sector')
  if (sectorRing) sectorRing.visible = on('sector')
  if (covLayer) covLayer.setVisible(on('grid'))
  if (scanLayer) scanLayer.setVisible(on('cloud177'))
  if (priorLayer) priorLayer.visible = on('prior3d')
  if (travLayer) travLayer.visible = on('trav3d')
  if (navPathGroup) navPathGroup.visible = on('navpath')
  if (obstacleGroup) obstacleGroup.visible = on('obstacles3d')
  if (sceneObstacleGroup) sceneObstacleGroup.visible = on('sceneObstacles')
  if (defectLayer) defectLayer.visible = on('defects3d')
  if (sceneGlb) sceneGlb.visible = on('glb')
  if (apronObj) apronObj.visible = on('apron')
}
watch(layers, applyLayers, { deep: true })

/* —— 票 206 件②:coverage npz 栅格层+离线管线点云层(随场景换装;可开关/透明度可调) —— */
let covLayer: CoverageLayer | null = null
let scanLayer: ScanCloudLayer | null = null
const covCells = ref(0)
const scanCloudN = ref(0)
const covOpacity = ref(0.45)
const scanOpacity = ref(0.9)
const covNote = ref('')

async function loadCoverageLayer2(scene: string): Promise<void> {
  if (covLayer && scene3) {
    scene3.remove(covLayer.group)
    covLayer.dispose()
    covLayer = null
  }
  covCells.value = 0
  covNote.value = ''
  try {
    const g = await api.patrolCoverageGrid(scene)
    const layer = buildCoverageLayer(g)
    layer.setOpacity(covOpacity.value)
    if (scene3) scene3.add(layer.group)
    covLayer = layer
    covCells.value = layer.cells
    covNote.value = g.note ?? ''
  } catch {
    covNote.value = '该场景无 coverage_walk.npz(可走栅格缺席)' // 空层如实注记
  }
  applyLayers()
}

async function loadScanCloudLayer2(scene: string): Promise<void> {
  if (scanLayer && scene3) {
    scene3.remove(scanLayer.group)
    scanLayer.dispose()
    scanLayer = null
  }
  scanCloudN.value = 0
  try {
    const layer = await buildScanCloudLayer(`/assets/replica/${scene}_cloud_voxel.ply`)
    layer.setOpacity(scanOpacity.value)
    if (scene3) scene3.add(layer.group)
    scanLayer = layer
    scanCloudN.value = layer.n
  } catch {
    scanCloudN.value = 0 // 无管线产物场景:空层如实缺件
  }
  applyLayers()
}

watch(covOpacity, v => covLayer?.setOpacity(v))
watch(scanOpacity, v => scanLayer?.setOpacity(v))

/* —— 票 216(M2 三层叠加①):先验地图层(assets/maps,<scene>/<map_id>,0.20m 降采样
 * 轻量档半透明;多版本共存缺省自动载最新=「一键加载先验地图」巡检语义) —— */
let priorLayer: THREE.Points | null = null
const priorMaps = ref<PriorMapSummary[]>([])
const priorSel = ref('')
const priorOpacity = ref(0.4)
const priorMeta = ref<Record<string, any> | null>(null)

async function refreshPriorMaps(scene: string): Promise<void> {
  try {
    priorMaps.value = (await api.listMaps(scene)).maps
    // 缺省自动载最新(一键加载语义);用户显式选择后不再自动切
    if (priorMaps.value.length && (!priorSel.value ||
        !priorMaps.value.some(m => m.map_id === priorSel.value))) {
      priorSel.value = priorMaps.value[0].map_id
    }
    if (!priorMaps.value.length) priorSel.value = ''
  } catch {
    priorMaps.value = []
  }
}

async function loadPriorLayer(scene: string, mapId: string): Promise<void> {
  if (priorLayer && scene3) {
    scene3.remove(priorLayer)
    priorLayer.geometry.dispose()
    ;(priorLayer.material as THREE.Material).dispose()
    priorLayer = null
  }
  priorMeta.value = null
  if (!mapId) return
  try {
    const payload = await api.getMap(scene, mapId, 0.20) // 票 215 定案 6:0.20m 轻量降采样档
    const bin = atob(payload.points_b64 ?? '')
    const n = payload.n ?? 0
    if (!n || !scene3) return
    const bytes = new Uint8Array(bin.length)
    for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i)
    const i16 = new Int16Array(bytes.buffer, bytes.byteOffset, Math.floor(bytes.byteLength / 2))
    const pos = new Float32Array(n * 3)
    const col = new Float32Array(n * 3)
    const c: [number, number, number] = [0, 0, 0]
    for (let i = 0; i < n; i++) {
      const ex = i16[i * 3] / 100
      const ey = i16[i * 3 + 1] / 100
      const ez = i16[i * 3 + 2] / 100
      pos[i * 3] = ex
      pos[i * 3 + 1] = ez
      pos[i * 3 + 2] = -ey
      pointColor(ez, c)
      col[i * 3] = c[0]
      col[i * 3 + 1] = c[1]
      col[i * 3 + 2] = c[2]
    }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.BufferAttribute(pos, 3))
    geo.setAttribute('color', new THREE.BufferAttribute(col, 3))
    const mat = new THREE.PointsMaterial({
      size: 0.12, vertexColors: true, transparent: true, opacity: priorOpacity.value,
      sizeAttenuation: true, depthWrite: false,
    })
    priorLayer = new THREE.Points(geo, mat)
    priorLayer.frustumCulled = false
    priorMeta.value = { ...payload.meta, pose_source: payload.pose_source,
                        n: n, map_id: payload.map_id }
    scene3.add(priorLayer)
  } catch {
    priorMeta.value = null // 地图缺席/读取失败:空层如实
  }
  applyLayers()
}

watch(priorSel, id => {
  if (id) {
    void loadPriorLayer(sceneSel.value, id)
    void loadTraversabilityLayer(sceneSel.value, id)
  } else {
    clearTraversabilityLayer()
  }
})
watch(priorOpacity, v => {
  if (priorLayer) (priorLayer.material as THREE.PointsMaterial).opacity = v
})

/* —— 票 218（M3 规划避障）：2.5D 可通行性热力图层 + navigate 多目标规划 + 静态路障 3D 渲染 —— */
let travLayer: THREE.Points | null = null
let navPathGroup: THREE.Group | null = null
let obstacleGroup: THREE.Group | null = null
/** 场景固有障碍贴地足迹层（source=scene；2026-12-02 拆分——工业惯例：碰撞代理不作实体
 * 箱体呈现，缺省关，debug 时看与规划致死区同口径的足迹矩形）。 */
let sceneObstacleGroup: THREE.Group | null = null
const travData = ref<TraversabilityPayload | null>(null)
const travLoading = ref(false)
const navPickMode = ref<'none' | 'goal' | 'obstacle'>('none')
const navGoals = ref<[number, number][]>([])
const navLoop = ref(false)
const navPlan = ref<PatrolNavPlan | null>(null)
const navPlanning = ref(false)
const navObstacles = ref<StaticObstacleSpec[]>([])
const liveNavWaypoints = ref<[number, number][]>([])

function clearTraversabilityLayer(): void {
  if (travLayer && scene3) {
    scene3.remove(travLayer)
    travLayer.geometry.dispose()
    ;(travLayer.material as THREE.Material).dispose()
    travLayer = null
  }
  travData.value = null
}

async function loadTraversabilityLayer(scene: string, mapId: string): Promise<void> {
  clearTraversabilityLayer()
  if (!mapId) return
  travLoading.value = true
  try {
    const t = await api.getMapTraversability(scene, mapId)
    travData.value = t
    if (!scene3) return
    const stBin = atob(t.state_b64)
    const coBin = atob(t.cost_u8_b64)
    const zBin = atob(t.z_ground_cm_b64)
    const zBytes = new Uint8Array(zBin.length)
    for (let i = 0; i < zBin.length; i++) zBytes[i] = zBin.charCodeAt(i)
    const zCm = new Int16Array(zBytes.buffer, zBytes.byteOffset, Math.floor(zBytes.byteLength / 2))
    const total = t.nx * t.ny
    const pos: number[] = []
    const col: number[] = []
    const ox = t.origin[0]
    const oy = t.origin[1]
    const res = t.res
    for (let i = 0; i < total; i++) {
      const s = stBin.charCodeAt(i)
      if (s === 0) continue // unknown 透明不遮挡底图
      const zraw = zCm[i]
      if (zraw <= -32767) continue
      const iy = Math.floor(i / t.nx)
      const ix = i - iy * t.nx
      const ex = ox + (ix + 0.5) * res
      const ey = oy + (iy + 0.5) * res
      const ez = zraw / 100 + 0.05
      pos.push(ex, ez, -ey)
      if (s === 2) {
        // lethal：障碍 / 20° apron / 断崖 / 硬膨胀带 → 警示红
        col.push(0.96, 0.30, 0.35)
      } else {
        // free：低代价绿 → 近障/缓坡软代价琥珀黄
        const u = Math.min(1, Math.max(0, (coBin.charCodeAt(i) - 1) / 140))
        col.push(0.18 + 0.78 * u, 0.88 - 0.16 * u, 0.54 - 0.36 * u)
      }
    }
    if (pos.length) {
      const geo = new THREE.BufferGeometry()
      geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3))
      geo.setAttribute('color', new THREE.Float32BufferAttribute(col, 3))
      const mat = new THREE.PointsMaterial({
        size: Math.max(0.20, res * 1.15),
        vertexColors: true,
        transparent: true,
        opacity: 0.72,
        sizeAttenuation: true,
        depthWrite: false,
      })
      travLayer = new THREE.Points(geo, mat)
      travLayer.frustumCulled = false
      scene3.add(travLayer)
    }
  } catch {
    travData.value = null
  } finally {
    travLoading.value = false
    applyLayers()
  }
}

function toggleNavPick(kind: 'goal' | 'obstacle'): void {
  navPickMode.value = navPickMode.value === kind ? 'none' : kind
  if (navPickMode.value !== 'none') {
    spawnPickMode.value = false
    rangePickMode.value = false
  }
}

function undoNavGoal(): void {
  navGoals.value.pop()
  rebuildNavVisuals()
  if (navGoals.value.length && priorSel.value) void planNavPreview()
  else navPlan.value = null
}

function clearNavGoals(): void {
  navGoals.value = []
  navPlan.value = null
  liveNavWaypoints.value = []
  rebuildNavVisuals()
}

function clearNavObstacles(): void {
  navObstacles.value = []
  rebuildObstacleMeshes([])
}

function removeNavObstacle(idx: number): void {
  navObstacles.value.splice(idx, 1)
  rebuildObstacleMeshes(navObstacles.value)
}

function injectMidpathObstacle(wide = false): void {
  const pts = navPlan.value?.path_enu ?? navPlan.value?.waypoints_enu ?? []
  if (pts.length < 2) {
    errorMsg.value = '请先预览全局路径，再在路径中段一键注入路障'
    return
  }
  const midIdx = Math.floor(pts.length / 2)
  const a = pts[Math.max(0, midIdx - 1)]
  const b = pts[Math.min(pts.length - 1, midIdx + 1)]
  const mx = Math.round(pts[midIdx][0] * 10) / 10
  const my = Math.round(pts[midIdx][1] * 10) / 10
  // 路障长边垂直于路径切向
  const yawDeg = Math.round(((Math.atan2(b[1] - a[1], b[0] - a[0]) * 180) / Math.PI + 90) * 10) / 10
  navObstacles.value.push({
    type: 'box',
    pos: [mx, my],
    size: wide ? [5.0, 0.9, 0.9] : [1.2, 0.8, 0.9],
    yaw_deg: yawDeg,
    label: wide ? '封路路障' : '中段路障',
  })
  rebuildObstacleMeshes(navObstacles.value)
}

function navGroundZ(x: number, y: number): number {
  const t = travData.value
  if (t) {
    const ix = Math.floor((x - t.origin[0]) / t.res)
    const iy = Math.floor((y - t.origin[1]) / t.res)
    if (ix >= 0 && ix < t.nx && iy >= 0 && iy < t.ny) {
      // 回落用 z_median 避免逐格解码
      if (t.z_median != null) return t.z_median
    }
  }
  return sceneGroundY(x, y)
}

function rebuildNavVisuals(): void {
  if (!scene3) return
  if (navPathGroup) {
    scene3.remove(navPathGroup)
    navPathGroup.traverse(o => {
      const m = o as THREE.Mesh
      m.geometry?.dispose?.()
    })
    navPathGroup = null
  }
  const g = new THREE.Group()
  const v = new THREE.Vector3()
  // 1) 目标点 3D 锚标（青色球 + 落地柱）
  for (let i = 0; i < navGoals.value.length; i++) {
    const [gx, gy] = navGoals.value[i]
    const gz = navGroundZ(gx, gy)
    enuToThree(gx, gy, gz + 0.35, v)
    const pin = new THREE.Mesh(
      new THREE.SphereGeometry(0.24, 14, 10),
      new THREE.MeshBasicMaterial({ color: 0x38e8ff, depthWrite: false }),
    )
    pin.position.copy(v)
    g.add(pin)
    const stem = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(v.x, gz + 0.02, v.z),
        v.clone(),
      ]),
      new THREE.LineBasicMaterial({ color: 0x38e8ff, transparent: true, opacity: 0.75 }),
    )
    g.add(stem)
  }
  // 2) 全局规划路径折线（青绿）
  const pth = navPlan.value?.ok ? (navPlan.value.path_enu ?? navPlan.value.waypoints_enu ?? []) : []
  if (pth.length >= 2) {
    const arr: number[] = []
    for (const pt of pth) {
      const gz = navGroundZ(pt[0], pt[1])
      enuToThree(pt[0], pt[1], gz + 0.16, v)
      arr.push(v.x, v.y, v.z)
    }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3))
    g.add(new THREE.Line(geo, new THREE.LineBasicMaterial({ color: 0x38e8ff, linewidth: 2 })))
  }
  // 3) 实时重规划生效路径（琥珀橙，与全局路径区分）
  if (liveNavWaypoints.value.length >= 2 && Number(nav.value?.replan_count ?? 0) > 0) {
    const arr2: number[] = []
    for (const pt of liveNavWaypoints.value) {
      const gz = navGroundZ(pt[0], pt[1])
      enuToThree(pt[0], pt[1], gz + 0.24, v)
      arr2.push(v.x, v.y, v.z)
    }
    const geo2 = new THREE.BufferGeometry()
    geo2.setAttribute('position', new THREE.Float32BufferAttribute(arr2, 3))
    g.add(new THREE.Line(geo2, new THREE.LineBasicMaterial({ color: 0xffa63a, linewidth: 2 })))
  }
  navPathGroup = g
  scene3.add(g)
  applyLayers()
}

function rebuildObstacleMeshes(list: StaticObstacleSpec[]): void {
  if (!scene3) return
  if (obstacleGroup) {
    scene3.remove(obstacleGroup)
    obstacleGroup.traverse(o => {
      const m = o as THREE.Mesh
      m.geometry?.dispose?.()
    })
    obstacleGroup = null
  }
  if (sceneObstacleGroup) {
    scene3.remove(sceneObstacleGroup)
    sceneObstacleGroup.traverse(o => {
      const m = o as THREE.Mesh
      m.geometry?.dispose?.()
    })
    sceneObstacleGroup = null
  }
  // 通道语义分流（2026-12-02 拆分）：user=巡检注入路障→橙箱（票 218 实体语义，醒目）；
  // scene=场景固有障碍 proxy→贴地足迹矩形 debug 层（缺省关）。工业惯例：碰撞代理
  // 不作实体呈现（Gazebo/Isaac/Unity 的 collision 皆不可见）——场景 GLB 里真实花坛
  // 几何本来就在，橙箱只会重复遮挡；足迹层与规划致死区同口径，诚实可视化。
  const userObs = list.filter(o => (o.source ?? 'user') !== 'scene')
  const sceneObs = list.filter(o => o.source === 'scene')
  if (sceneObs.length) {
    const sg = new THREE.Group()
    const v = new THREE.Vector3()
    for (const ob of sceneObs) {
      const rects = ob.footprint_rects ?? []
      const gz = typeof ob.ground_z === 'number' ? ob.ground_z : navGroundZ(ob.pos[0], ob.pos[1])
      for (const [cx, cy, w, h] of rects) {
        const slab = new THREE.Mesh(
          new THREE.BoxGeometry(w, 0.02, h),
          new THREE.MeshStandardMaterial({
            color: 0xe05a4e,
            roughness: 0.8,
            transparent: true,
            opacity: 0.35,
            depthWrite: false,
          }),
        )
        enuToThree(cx, cy, gz + 0.015, v)
        slab.position.copy(v)
        sg.add(slab)
      }
    }
    sceneObstacleGroup = sg
    scene3.add(sg)
  }
  if (!userObs.length) {
    applyLayers()
    return
  }
  const g = new THREE.Group()
  const v = new THREE.Vector3()
  for (const ob of userObs) {
    const [ox, oy] = ob.pos
    const [sx, sy, sz] = ob.size
    const gz = typeof ob.ground_z === 'number' ? ob.ground_z : navGroundZ(ox, oy)
    const cz = typeof ob.center_z === 'number' ? ob.center_z : gz + sz * 0.5
    enuToThree(ox, oy, cz, v)
    // ENU (x,y,z) → Three (x, z, -y)，所以 box 尺寸映射到 (sx, sz, sy)
    const geom = ob.type === 'cylinder'
      ? new THREE.CylinderGeometry(Math.max(sx, sy) * 0.5, Math.max(sx, sy) * 0.5, sz, 20)
      : new THREE.BoxGeometry(sx, sz, sy)
    const mesh = new THREE.Mesh(
      geom,
      new THREE.MeshStandardMaterial({
        color: 0xf4661b,
        emissive: 0x5c1d00,
        roughness: 0.45,
        transparent: true,
        opacity: 0.88,
      }),
    )
    mesh.position.copy(v)
    mesh.rotation.y = ((ob.yaw_deg ?? 0) * Math.PI) / 180
    const edges = new THREE.LineSegments(
      new THREE.EdgesGeometry(geom),
      new THREE.LineBasicMaterial({ color: 0xffe066 }),
    )
    mesh.add(edges)
    g.add(mesh)
  }
  obstacleGroup = g
  scene3.add(g)
  applyLayers()
}

async function planNavPreview(): Promise<void> {
  if (!priorSel.value || !navGoals.value.length || navPlanning.value) return
  navPlanning.value = true
  errorMsg.value = ''
  try {
    const startEnu: [number, number] | null = spawnPick.value
      ? [spawnPick.value[0], spawnPick.value[1]]
      : (sceneInfo.value?.spawn_enu ? [sceneInfo.value.spawn_enu[0], sceneInfo.value.spawn_enu[1]] : null)
    navPlan.value = await api.patrolPlanNav({
      scene: sceneSel.value,
      map_id: priorSel.value,
      start_enu: startEnu,
      goals_enu: navGoals.value,
      loop: navLoop.value,
    })
    rebuildNavVisuals()
  } catch (e: any) {
    errorMsg.value = `导航规划失败: ${e?.message ?? e}`
  } finally {
    navPlanning.value = false
  }
}

function applySuggestedSpawn(sp: [number, number, number]): void {
  spawnPick.value = [Math.round(sp[0] * 100) / 100, Math.round(sp[1] * 100) / 100]
  setSpawnMarker(spawnPick.value)
  spawnPickMode.value = false
  if (navGoals.value.length && priorSel.value) void planNavPreview()
}

/* —— 票 216(M2 三层叠加③):狗眼缺陷 3D 锚定层(预注册实例锚,数据源=
 * GET /api/patrol/defects/<scene>(170B 锚框同源);诚实口径=预注册实例·非实时检测) —— */
let defectLayer: THREE.Group | null = null
const defectN = ref(0)

async function loadDefectAnchors(scene: string): Promise<void> {
  if (defectLayer && scene3) {
    scene3.remove(defectLayer)
    defectLayer.traverse(o => {
      const m = o as THREE.Mesh
      m.geometry?.dispose?.()
    })
    defectLayer = null
  }
  defectN.value = 0
  try {
    const r = await api.patrolDefects(scene)
    const insts = r.instances ?? []
    if (insts.length && scene3) {
      const g = new THREE.Group()
      const v = new THREE.Vector3()
      for (const it of insts) {
        const pos = it.pos
        if (!Array.isArray(pos) || pos.length < 2) continue
        enuToThree(pos[0], pos[1], (pos[2] ?? 0) + 0.15, v)
        const mk = new THREE.Mesh(
          new THREE.OctahedronGeometry(0.22),
          new THREE.MeshBasicMaterial({ color: 0xff6b6b, transparent: true, opacity: 0.9,
                                        depthWrite: false }))
        mk.position.copy(v)
        g.add(mk)
        const stem = new THREE.Line(
          new THREE.BufferGeometry().setFromPoints([v, new THREE.Vector3(v.x, 0.02, v.z)]),
          new THREE.LineBasicMaterial({ color: 0xff6b6b, transparent: true, opacity: 0.5,
                                        depthWrite: false }))
        g.add(stem)
      }
      defectLayer = g
      defectN.value = g.children.length ? Math.floor(g.children.length / 2) : 0
      scene3.add(g)
    }
  } catch {
    defectN.value = 0 // 缺陷注册缺席场景:空层如实
  }
  applyLayers()
}

/* —— 票 172:自选出生点标记(金环,ENU 落位与狗/扫描同帧) —— */
let spawnMarker: THREE.Group | null = null

function buildSpawnMarker(): void {
  if (!scene3 || spawnMarker) return
  spawnMarker = new THREE.Group()
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.5, 0.68, 40),
    new THREE.MeshBasicMaterial({ color: 0xe8b74a, side: THREE.DoubleSide, transparent: true, opacity: 0.9, depthWrite: false }),
  )
  ring.rotation.x = -Math.PI / 2
  const dot = new THREE.Mesh(
    new THREE.CircleGeometry(0.12, 24),
    new THREE.MeshBasicMaterial({ color: 0xe8b74a, side: THREE.DoubleSide, depthWrite: false }),
  )
  dot.rotation.x = -Math.PI / 2
  dot.position.y = 0.01
  spawnMarker.add(ring, dot)
  spawnMarker.visible = false
  scene3.add(spawnMarker)
}

function setSpawnMarker(enu: [number, number] | null): void {
  if (!spawnMarker) return
  spawnMarker.visible = !!enu
  if (enu) spawnMarker.position.set(enu[0], sceneGroundY(enu[0], enu[1]) + 0.02, -enu[1]) // enuToThree 逆:x, y=落面+0.02, z=-y(刀4)
}

function buildPointClouds(): void {
  if (!scene3) return
  cloudPos = new Float32Array(cloudCap * 3)
  cloudCol = new Float32Array(cloudCap * 3)
  const geo = new THREE.BufferGeometry()
  geo.setAttribute('position', new THREE.BufferAttribute(cloudPos, 3))
  geo.setAttribute('color', new THREE.BufferAttribute(cloudCol, 3))
  geo.setDrawRange(0, 0)
  cloudPts = new THREE.Points(geo, new THREE.PointsMaterial({
    size: 0.09, vertexColors: true, transparent: true, opacity: 0.85,
    sizeAttenuation: true, depthWrite: false,
  }))
  cloudPts.frustumCulled = false
  scene3.add(cloudPts)
  hotPos = new Float32Array(HOT_CAP * 3)
  const hgeo = new THREE.BufferGeometry()
  hgeo.setAttribute('position', new THREE.BufferAttribute(hotPos, 3))
  hgeo.setDrawRange(0, 0)
  hotPts = new THREE.Points(hgeo, new THREE.PointsMaterial({
    size: 0.14, color: 0x8dffc0, transparent: true, opacity: 0.95,
    sizeAttenuation: true, depthWrite: false,
  }))
  hotPts.frustumCulled = false
  scene3.add(hotPts)
  applyLayers() // 票 180:重建后按图层开关可见性
}

function applyScanFrame(msg: any): void {
  if (!hotPos || !hotPts) return
  const pts: number[][] = msg.hit_xyz ?? []
  const n = Math.min(pts.length, HOT_CAP)
  const v = new THREE.Vector3()
  for (let i = 0; i < n; i++) {
    const p = pts[i]
    enuToThree(p[0], p[1], p[2], v)
    hotPos[i * 3] = v.x
    hotPos[i * 3 + 1] = v.y
    hotPos[i * 3 + 2] = v.z
  }
  const attr = hotPts.geometry.getAttribute('position') as THREE.BufferAttribute
  attr.needsUpdate = true
  hotPts.geometry.setDrawRange(0, n)
  lastScanPose = msg.pose ?? null
}

function applyScan3dFrame(frame: any): void {
  if (!frame || !hotPos || !hotPts) return
  const bin = atob(frame.points_b64 ?? '')
  const total = Math.floor(bin.length / 6)
  if (total <= 0) return
  const bytes = new Uint8Array(bin.length)
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i)
  const i16 = new Int16Array(bytes.buffer, bytes.byteOffset, Math.floor(bytes.byteLength / 2))
  const step = Math.max(1, Math.ceil(total / HOT_CAP))
  let k = 0
  for (let i = 0; i < total && k < HOT_CAP; i += step) {
    const ex = i16[i * 3] / 100
    const ey = i16[i * 3 + 1] / 100
    const ez = i16[i * 3 + 2] / 100
    hotPos[k * 3] = ex
    hotPos[k * 3 + 1] = ez
    hotPos[k * 3 + 2] = -ey
    k++
  }
  const attr = hotPts.geometry.getAttribute('position') as THREE.BufferAttribute
  attr.needsUpdate = true
  hotPts.geometry.setDrawRange(0, k)
  if (Array.isArray(frame.pose)) lastScanPose = frame.pose
}

function applyCloudFrame(msg: any): void {
  if (!cloudPos || !cloudCol || !cloudPts) return
  const n = msg.n ?? 0
  cloudN.value = n
  if (n <= 0) {
    cloudPts.geometry.setDrawRange(0, 0)
    terrain.reset() // 票 173
    terrainCount = 0 // 票 185 余量刀:精细档切换的重建源同步清零
    terrainUi.cells = 0
    paintTerrainOff()
    renderTerrainPanel()
    return
  }
  const bin = atob(msg.points_b64 ?? '')
  const cnt = Math.min(n, cloudCap)
  const bytes = new Uint8Array(bin.length)
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i)
  const i16 = new Int16Array(bytes.buffer, bytes.byteOffset, Math.floor(bytes.byteLength / 2))
  const c: [number, number, number] = [0, 0, 0]
  for (let i = 0; i < cnt; i++) {
    const ex = i16[i * 3] / 100
    const ey = i16[i * 3 + 1] / 100
    const ez = i16[i * 3 + 2] / 100
    cloudPos[i * 3] = ex
    cloudPos[i * 3 + 1] = ez
    cloudPos[i * 3 + 2] = -ey
    terrainBuf[i * 3] = ex // 票 173:同一解码循环顺路喂地形面板(ENU 米制)
    terrainBuf[i * 3 + 1] = ey
    terrainBuf[i * 3 + 2] = ez
    pointColor(ez, c)
    cloudCol[i * 3] = c[0]
    cloudCol[i * 3 + 1] = c[1]
    cloudCol[i * 3 + 2] = c[2]
  }
  const pattr = cloudPts.geometry.getAttribute('position') as THREE.BufferAttribute
  const cattr = cloudPts.geometry.getAttribute('color') as THREE.BufferAttribute
  pattr.needsUpdate = true
  cattr.needsUpdate = true
  cloudPts.geometry.setDrawRange(0, cnt)
  // 票 173:整帧重建俯视高程栅格+重绘(1Hz)
  terrainCount = cnt // 票 185 余量刀:精细档切换就地重喂用
  terrain.rebuild(terrainBuf, cnt)
  terrainUi.cells = terrain.cellCount
  terrainUi.zTop = terrain.zTop
  terrainUi.zBottom = terrain.zBottom
  terrainUi.res = terrain.res
  paintTerrainOff()
  renderTerrainPanel()
}

let lastScanPose: number[] | null = null
let lidarRangeM = 12

function buildSweep(): void {
  if (!scene3) return
  sweepGroup = new THREE.Group()
  // 扫掠指针:细长三角(带渐隐),绕原点 +X 起转(rotation.y=ENU 方位角)
  const g = new THREE.BufferGeometry()
  const L = 1.0
  const w = 0.05
  g.setAttribute('position', new THREE.Float32BufferAttribute(
    [0, 0, -w, L, 0, 0, 0, 0, w], 3))
  g.setAttribute('normal', new THREE.Float32BufferAttribute([0, 1, 0, 0, 1, 0, 0, 1, 0], 3))
  sweepLine = new THREE.Mesh(g, new THREE.MeshBasicMaterial({
    color: 0x9fe8ff, transparent: true, opacity: 0.85, depthWrite: false,
  }))
  sweepGroup.add(sweepLine)
  scene3.add(sweepGroup)
}

function ensureSector(fovDeg: number, rangeM: number): void {
  if (!scene3) return
  lidarRangeM = rangeM
  if (sectorMesh) {
    sectorMesh.geometry.dispose()
    scene3.remove(sectorMesh)
    sectorMesh = null
  }
  if (sectorRing) {
    sectorRing.geometry.dispose()
    scene3.remove(sectorRing)
    sectorRing = null
  }
  // 扇面(FOV<360)或全圆(360°):faint fill + 外缘线,角度中心 = +X(与 rotation.y=ENU 方位角约定一致)
  const seg = Math.max(12, Math.ceil(fovDeg / 4))
  const verts: number[] = [0, 0.005, 0]
  const ring: number[] = []
  const half = THREE.MathUtils.degToRad(fovDeg) / 2
  for (let i = 0; i <= seg; i++) {
    const a = -half + (2 * half * i) / seg
    const x = rangeM * Math.cos(a)
    const z = -rangeM * Math.sin(a)
    verts.push(x, 0.005, z)
    ring.push(x, 0.005, z)
  }
  const g = new THREE.BufferGeometry()
  g.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3))
  g.setAttribute('normal', new THREE.Float32BufferAttribute(new Array(verts.length).fill(0).map((_, i) => (i % 3 === 1 ? 1 : 0)), 3))
  sectorMesh = new THREE.Mesh(g, new THREE.MeshBasicMaterial({
    color: 0x5da9c9, transparent: true, opacity: 0.07, side: THREE.DoubleSide, depthWrite: false,
  }))
  sectorMesh.frustumCulled = false
  scene3.add(sectorMesh)
  const rg = new THREE.BufferGeometry()
  rg.setAttribute('position', new THREE.Float32BufferAttribute(ring, 3))
  sectorRing = new THREE.LineLoop(rg, new THREE.LineBasicMaterial({
    color: 0x5da9c9, transparent: true, opacity: 0.4,
  }))
  sectorRing.frustumCulled = false
  scene3.add(sectorRing)
}

const _v = new THREE.Vector3()
const _look = new THREE.Vector3()
let sweepPhase = 0
/* 票 180 刀 2:脚注条帧率(EMA) */
let fpsEma = 0
let fpsTickAt = 0
const fpsVal = ref(0)
function renderLoop(now: number): void {
  raf = requestAnimationFrame(renderLoop)
  if (!renderer || !scene3 || !camera || !actor) return
  const dt = Math.min(0.1, (now - lastFrameT) / 1000)
  lastFrameT = now
  // 票 180 刀 2:状态脚注条帧率(EMA 平滑,0.5s 节流回填 reactive)
  if (dt > 0) fpsEma = fpsEma > 0 ? fpsEma * 0.92 + (1 / dt) * 0.08 : 1 / dt
  if (now - fpsTickAt > 500) {
    fpsTickAt = now
    fpsVal.value = Math.round(fpsEma)
  }
  if (poseCur) {
    applyDogPose(now) // 票 214 决策⑤:相邻帧线性插值后套用(位置/姿态/关节)
  }
  actor.updateWorld()
  const p = actor.position()
  // 扇面/扫掠跟随扫描原点(狗位姿)
  const poseSrc = lastScanPose ?? (poseCur ? [poseCur.x, poseCur.y, poseCur.z, 0] : null)
  if (poseSrc && poseSrc.length >= 3) {
    enuToThree(poseSrc[0], poseSrc[1], Math.max(poseSrc[2] - 0.25, 0.05), _v)
    if (sectorMesh) sectorMesh.position.copy(_v)
    if (sectorRing) sectorRing.position.copy(_v)
    if (sweepGroup) {
      sweepGroup.position.copy(_v)
      // 扫掠动画:恒速旋转(可视化节奏,非实测扫描时序——真扫描是整帧瞬时)
      sweepPhase = (sweepPhase + dt * 1.1) % 1
      sweepGroup.rotation.y = sweepPhase * Math.PI * 2
      if (sweepLine) {
        const s = Math.max(2, lidarRangeM)
        sweepLine.scale.set(s, 1, s)
      }
    }
  }
  _look.set(p.x, Math.max(p.y, 0.4) + 0.3, p.z)
  // 票 180 刀 2:相机跟随预设——third=跟随环绕(缺省,票 118 行为)/free=注视点冻结
  // (环绕拖拽/滚轮仍作用于冻结点)/first=狗眼第一人称(eye=base+0.10m,170B ego 同口径)
  if (camMode.value === 'first') {
    const q = poseCur?.quat
    if (Array.isArray(q) && q.length >= 4) firstYaw = quatYawW(q)
    const fx = Math.cos(firstYaw)
    const fz = -Math.sin(firstYaw) // ENU 前向(cos yaw, sin yaw)→three(x, 0, -z)
    actor.root().visible = false // 第一人称隐藏自体网格(170B ego 同语义,相机在体内)
    camera.position.set(p.x, p.y + 0.10, p.z)
    camera.lookAt(_look.set(p.x + fx * 2, p.y + 0.10, p.z + fz * 2))
  } else {
    actor.root().visible = dogPlaced // 票 186:落位前不显示(缺省原点位姿=高程>0 场景半埋假位置)
    const look = camMode.value === 'free' ? freeLook : _look
    camera.position.lerp(
      _v.set(
        look.x + camOrbit.dist * Math.cos(camOrbit.el) * Math.cos(camOrbit.az),
        look.y + camOrbit.dist * Math.sin(camOrbit.el),
        look.z + camOrbit.dist * Math.cos(camOrbit.el) * Math.sin(camOrbit.az),
      ),
      1 - Math.pow(0.001, dt),
    )
    camera.lookAt(look)
  }
  renderer.render(scene3, camera)
}

/* —— 三态地图画布(已知位姿建图) —— */
const mapCanvas = ref<HTMLCanvasElement | null>(null)
let mapOff: HTMLCanvasElement | null = null
let mapMeta: { res: number; x0: number; y0: number; nx: number; ny: number } | null = null

function applyMapFrame(msg: any): void {
  mapStats.value = msg
  const nx = msg.nx
  const ny = msg.ny
  if (!nx || !ny) return
  mapMeta = { res: msg.res, x0: msg.x0, y0: msg.y0, nx, ny }
  const bin = atob(msg.cells_b64 ?? '')
  if (bin.length < nx * ny) return
  mapCells = Uint8Array.from(bin, c => c.charCodeAt(0)) // 票 175:覆盖核算原始字节
  computeRangeCoverage()
  if (!mapOff || mapOff.width !== nx || mapOff.height !== ny) {
    mapOff = document.createElement('canvas')
    mapOff.width = nx
    mapOff.height = ny
  }
  const ctx = mapOff.getContext('2d')
  if (!ctx) return
  const img = ctx.createImageData(nx, ny)
  for (let i = 0; i < nx * ny; i++) {
    const v = bin.charCodeAt(i)
    const o = i * 4
    if (v === 2) {
      img.data[o] = 0x7e
      img.data[o + 1] = 0xe2
      img.data[o + 2] = 0xa8
    } else if (v === 1) {
      img.data[o] = 0x4a
      img.data[o + 1] = 0x54
      img.data[o + 2] = 0x62
    } else {
      img.data[o] = 0x14
      img.data[o + 1] = 0x17
      img.data[o + 2] = 0x1c
    }
    img.data[o + 3] = 255
  }
  ctx.putImageData(img, 0, 0)
  drawMapOverlay()
}

function drawMapOverlay(): void {
  const cv = mapCanvas.value
  if (!cv || !mapOff || !mapMeta) return
  const ctx = cv.getContext('2d')
  if (!ctx) return
  ctx.imageSmoothingEnabled = false
  ctx.clearRect(0, 0, cv.width, cv.height)
  ctx.drawImage(mapOff, 0, 0, cv.width, cv.height)
  // 狗位姿标记(ENU → 格坐标;画布 y 向下 = 行增 = y 增,直接同比)
  const s = lastState.value
  if (s && typeof s.x === 'number') {
    const fx = ((s.x - mapMeta.x0) / mapMeta.res) / mapMeta.nx
    const fy = ((s.y - mapMeta.y0) / mapMeta.res) / mapMeta.ny
    ctx.fillStyle = '#e8b74a'
    ctx.beginPath()
    ctx.arc(fx * cv.width, fy * cv.height, 4, 0, Math.PI * 2)
    ctx.fill()
  }
  // 票 175:自定义范围边界叠加(ENU → 格坐标 → 画布 px;画布 y 与 ENU y 同向)
  const poly = rangePlan.value?.polygon_enu ?? (rangePickMode.value || rangePts.value.length >= 2 ? rangePts.value : null)
  const mm = mapMeta
  if (poly && poly.length >= 2 && mm) {
    ctx.strokeStyle = '#e8b74a'
    ctx.lineWidth = 1.5
    ctx.beginPath()
    poly.forEach(([px, py], i) => {
      const fx = ((px - mm.x0) / mm.res) / mm.nx
      const fy = ((py - mm.y0) / mm.res) / mm.ny
      if (i === 0) ctx.moveTo(fx * cv.width, fy * cv.height)
      else ctx.lineTo(fx * cv.width, fy * cv.height)
    })
    if (rangePlan.value && poly.length >= 3) ctx.closePath()
    ctx.stroke()
  }
}

/* —— 票 173:点云三维地形图面板(俯视高程栅格;数据源=既有 cloud/state 帧,零后端改动) —— */
const terrainOpen = ref(true)
/* —— 票 170B:狗视角实时取景+缺陷锚框(ws cam 帧;框=后端 project_defects 投影,前端零投影) —— */
const camFrame = ref<Record<string, any> | null>(null)
const camBoxes = ref<Array<Record<string, any>>>([])
const terrainMode = ref<TerrainMode>('top')
/* 票 180 刀 1:呈现升级——自适应对比度(p5~p95 拉伸)+坡向明暗(hillshade);固定档=173 原行为 */
const terrainAdaptive = ref(true)
const terrainShade = ref(true)
/* 票 185 余量刀:立体=2.5D 斜射缺省档(调研19 视角行+用户 2.5D 观感点名;
 * 关=正射俯视 2D=173/180 既有行为一键回);精细=0.10m 格+2 次生效阈值(调研19,
 * 关=0.25m/1 次=173 原行为)。relief 底图缓存=数据/档位变化才重绘(轨迹 10Hz 只叠加)。 */
const terrainRelief = ref(true)
const terrainFine = ref(false)
/* 票 186:点阵呈现档(调研19 一-2 中心点渲染,用户点名问询落地;关=整块填充) */
const terrainDots = ref(false)
let reliefBase: HTMLCanvasElement | null = null
let reliefStale = true
let terrainCount = 0 // 最近一次喂入点数(精细档切换免回源重建)
const terrainCanvas = ref<HTMLCanvasElement | null>(null)
const terrainPos = reactive({ x: 12, y: 132 }) // 左上角停靠点(默认在 hud-tl 三行 回放/场景/相机 下方,可拖拽;票 186 用户点名遮挡修复)
const terrainUi = reactive({ cells: 0, zTop: 0, zBottom: 0, res: 0.25, lo: 0, hi: 3, auto: false })
const terrain = new TerrainGrid()
let terrainOff: HTMLCanvasElement | null = null
let terrainImg: ImageData | null = null
let terrainLast = { scale: 1, dx: 0, dy: 0 }
let terrainTrail: number[] = [] // ENU [x,y,...] 扁平面包屑(航点坐标不在 WS 帧,以走过轨迹+进度数字代之)

/* —— 票 180 刀 2:口径注记块(右上角可折叠;页内诚实口径集中呈现,参考「角落半透明语义注记」) —— */
const notesOpen = ref(true)

function paintTerrainOff(): void {
  const meta = terrain.meta
  if (!meta || terrain.cellCount === 0) {
    terrainOff = null
    terrainImg = null
    return
  }
  if (!terrainOff || terrainOff.width !== meta.nx || terrainOff.height !== meta.ny) {
    terrainOff = document.createElement('canvas')
    terrainOff.width = meta.nx
    terrainOff.height = meta.ny
    terrainImg = null
  }
  const octx = terrainOff.getContext('2d')
  if (!octx) return
  if (!terrainImg || terrainImg.width !== meta.nx || terrainImg.height !== meta.ny) {
    terrainImg = octx.createImageData(meta.nx, meta.ny)
  }
  terrain.paint(terrainImg, terrainMode.value)
  reliefStale = true // 票 185 余量刀:底图数据/档位变化,2.5D 缓存失效
  const st = terrain.lastStretch // 票 180:图例动态区间(实际映射范围如实显示)
  terrainUi.lo = st ? st.lo : 0
  terrainUi.hi = st ? st.hi : 3
  terrainUi.auto = st ? st.auto : false
  octx.putImageData(terrainImg, 0, 0)
}

/** 面板重绘(栅格底图+轨迹/位姿叠加);收起时不渲染=不掉帧。
 *  票 185:relief 开=2.5D 斜射矢量绘制;余量刀=底图缓存(数据/档位变化才重绘,
 *  轨迹 10Hz 推送只叠加不整幅重画);关=正射 2D 位图(173/180 原路径)。 */
function renderTerrainPanel(): void {
  const cv = terrainCanvas.value
  if (!cv || !terrainOpen.value) return
  const ctx = cv.getContext('2d')
  if (!ctx) return
  ctx.clearRect(0, 0, cv.width, cv.height)
  const meta = terrain.meta
  if (!meta || terrain.cellCount === 0) return
  if (terrainRelief.value) {
    if (reliefStale || !reliefBase || reliefBase.width !== cv.width || reliefBase.height !== cv.height) {
      if (!reliefBase) reliefBase = document.createElement('canvas')
      reliefBase.width = cv.width
      reliefBase.height = cv.height
      const rctx = reliefBase.getContext('2d')
      if (rctx) {
        rctx.clearRect(0, 0, reliefBase.width, reliefBase.height)
        terrain.paintRelief(rctx, cv.width, cv.height, terrainMode.value, { dots: terrainDots.value })
      }
      reliefStale = false
      const st = terrain.lastStretch
      if (st) {
        terrainUi.lo = st.lo
        terrainUi.hi = st.hi
        terrainUi.auto = st.auto
      }
    }
    if (reliefBase) ctx.drawImage(reliefBase, 0, 0)
  } else if (terrainDots.value) {
    // 票 186:2D 点阵(直绘显示画布,无离屏;terrainLast 同变换=叠加层共落点)
    const t = terrain.paintDots(ctx, cv.width, cv.height, terrainMode.value)
    if (t) terrainLast = { scale: t.scale, dx: t.dx, dy: t.dy }
    const st = terrain.lastStretch
    if (st) {
      terrainUi.lo = st.lo
      terrainUi.hi = st.hi
      terrainUi.auto = st.auto
    }
  } else {
    if (!terrainOff) return
    const scale = Math.min(cv.width / meta.nx, cv.height / meta.ny)
    const dx = Math.round((cv.width - meta.nx * scale) / 2)
    const dy = Math.round((cv.height - meta.ny * scale) / 2)
    ctx.imageSmoothingEnabled = false
    ctx.drawImage(terrainOff, dx, dy, meta.nx * scale, meta.ny * scale)
    terrainLast = { scale, dx, dy }
  }
  drawTerrainOverlay(ctx)
}

function terrainToCanvas(x: number, y: number): [number, number] | null {
  const meta = terrain.meta
  if (!meta) return null
  const fx = ((x - meta.x0) / meta.res + 0.5) / meta.nx
  const fy = ((y - meta.y0) / meta.res + 0.5) / meta.ny
  return [
    terrainLast.dx + fx * meta.nx * terrainLast.scale,
    terrainLast.dy + fy * meta.ny * terrainLast.scale,
  ]
}

/** 票 185:叠加层落点统一入口(relief 开=2.5D 表面贴合投影;关=正射)。 */
function terrainOverlayToCanvas(x: number, y: number): [number, number] | null {
  if (terrainRelief.value) return terrain.reliefProject(x, y)
  return terrainToCanvas(x, y)
}

function drawTerrainOverlay(ctx: CanvasRenderingContext2D): void {
  if (terrainTrail.length >= 4) {
    // 票 185 余量刀(调研19 一-6):面包屑弱化(暗灰细线不抢地图主体);狗位标记保持强调
    ctx.strokeStyle = 'rgba(150, 150, 150, 0.42)'
    ctx.lineWidth = 1
    ctx.beginPath()
    for (let i = 0; i + 1 < terrainTrail.length; i += 2) {
      const p = terrainOverlayToCanvas(terrainTrail[i], terrainTrail[i + 1])
      if (!p) return
      if (i === 0) ctx.moveTo(p[0], p[1])
      else ctx.lineTo(p[0], p[1])
    }
    ctx.stroke()
  }
  const s = lastState.value
  if (s && typeof s.x === 'number' && typeof s.y === 'number') {
    const p = terrainOverlayToCanvas(s.x, s.y)
    if (p) {
      ctx.fillStyle = '#e8b74a'
      ctx.beginPath()
      ctx.arc(p[0], p[1], 4, 0, Math.PI * 2)
      ctx.fill()
    }
  }
}

/** 走过轨迹面包屑(state 10Hz;>5cm 才追加,帽 2000 点)。 */
function pushTrail(s: Record<string, any> | null): void {
  if (!s || typeof s.x !== 'number' || typeof s.y !== 'number') return
  const n = terrainTrail.length
  if (n >= 2) {
    const lx = terrainTrail[n - 2]
    const ly = terrainTrail[n - 1]
    if ((lx - s.x) * (lx - s.x) + (ly - s.y) * (ly - s.y) < 0.0025) return
  }
  if (n >= 4000) terrainTrail.splice(0, 200)
  terrainTrail.push(s.x, s.y)
  renderTerrainPanel()
}

function toggleTerrain(): void {
  terrainOpen.value = !terrainOpen.value
  if (terrainOpen.value) {
    paintTerrainOff()
    renderTerrainPanel()
  }
}

function setTerrainMode(m: TerrainMode): void {
  terrainMode.value = m
  paintTerrainOff()
  renderTerrainPanel()
}

/* 票 180 刀 1:呈现档切换(自动对比=自适应 p5~p95;明暗=坡向 hillshade) */
function setTerrainAdaptive(a: boolean): void {
  terrainAdaptive.value = a
  terrain.adaptive = a
  paintTerrainOff()
  renderTerrainPanel()
}

function setTerrainShade(s: boolean): void {
  terrainShade.value = s
  terrain.shade = s
  paintTerrainOff()
  renderTerrainPanel()
}

/* 票 185:2.5D 斜射档切换(纯呈现档,不触数据;关=正射 2D 一键回) */
function setTerrainRelief(v: boolean): void {
  terrainRelief.value = v
  reliefStale = true
  renderTerrainPanel()
}

/* 票 185 余量刀(调研19 二-1,兜底口径):精细栅格档=0.15m 格(=单层云 0.15m 去重距,
 * 0.10m+2 次阈值真云实证近空图;关=0.25m/帽 300=173 原行为;就地重喂最近点云) */
function setTerrainFine(f: boolean): void {
  terrainFine.value = f
  terrain.setFine(f)
  if (terrainCount > 0) {
    terrain.rebuild(terrainBuf, terrainCount)
    terrainUi.cells = terrain.cellCount
    terrainUi.zTop = terrain.zTop
    terrainUi.zBottom = terrain.zBottom
    terrainUi.res = terrain.res
  }
  paintTerrainOff()
  renderTerrainPanel()
}

/* 票 186:点阵呈现档切换(2D/立体两档正交;关=整块填充=185 既有行为) */
function setTerrainDots(d: boolean): void {
  terrainDots.value = d
  terrain.dots = d
  reliefStale = true
  renderTerrainPanel()
}

/* 面板拖拽(标题栏抓手;window 级监听不依赖 pointer capture,pointerdown 已在面板根 stop) */
let terrainDrag: { px: number; py: number } | null = null
function onTerrainDragStart(e: PointerEvent): void {
  terrainDrag = { px: e.clientX, py: e.clientY }
  window.addEventListener('pointermove', onTerrainDragMove)
  window.addEventListener('pointerup', onTerrainDragEnd)
  window.addEventListener('pointercancel', onTerrainDragEnd)
}
function onTerrainDragMove(e: PointerEvent): void {
  if (!terrainDrag || !stageEl.value) return
  const el = stageEl.value
  terrainPos.x = Math.min(Math.max(0, terrainPos.x + e.clientX - terrainDrag.px), Math.max(0, el.clientWidth - 120))
  terrainPos.y = Math.min(Math.max(0, terrainPos.y + e.clientY - terrainDrag.py), Math.max(0, el.clientHeight - 28))
  terrainDrag = { px: e.clientX, py: e.clientY }
}
function onTerrainDragEnd(): void {
  terrainDrag = null
  window.removeEventListener('pointermove', onTerrainDragMove)
  window.removeEventListener('pointerup', onTerrainDragEnd)
  window.removeEventListener('pointercancel', onTerrainDragEnd)
}

/* —— 会话控制 —— */
/* 票 209 刀 4:会话级视觉态全量清零——上一会话累积点云/扫描/地图/位姿/ego 帧不带入
 * 新会话(用户截图实勘「历史扫描记录和可扫描区域留在地图上」)。ended 终态展示保留
 * (stop 后仍可读终图);进入页面与切场景的清理由各自入口调本函数。 */
function resetSessionVisuals(): void {
  lastState.value = null
  posePrev = null // 票 214:插值缓冲随会话清零(与旧 pendingState 清零同位)
  poseCur = null
  trailTick = 0
  lastScanPose = null
  dogPlaced = false // 票 186:回到落位门控(狗隐藏至新会话首帧真位姿)
  if (cloudPts) cloudPts.geometry.setDrawRange(0, 0)
  if (hotPts) hotPts.geometry.setDrawRange(0, 0)
  cloudN.value = 0
  scanSeq.value = 0
  lidarSummary.value = null
  mapStats.value = null
  camFrame.value = null
  camBoxes.value = []
  mapOff = null
  mapMeta = null
  mapCells = null
  const mctx = mapCanvas.value?.getContext('2d')
  if (mctx && mapCanvas.value) mctx.clearRect(0, 0, mapCanvas.value.width, mapCanvas.value.height)
  terrain.reset()
  terrainCount = 0
  terrainUi.cells = 0
  terrainTrail = []
  paintTerrainOff()
  renderTerrainPanel()
}

async function startSession(): Promise<void> {
  if (starting.value) return
  starting.value = true
  errorMsg.value = ''
  try {
    if (modeSel.value === 'navigate') {
      // 票 218（票 217 定案 4/5）：先验地图多目标导航模式（默认 --lidar3d patrol_light + 局部避障）
      if (!priorSel.value) {
        errorMsg.value = '先验导航模式需先选定一份场景先验 3D 地图（请先在「3D 建图采集」采图保存）'
        return
      }
      const useRangePlan = !!rangePlan.value?.waypoints_enu?.length && !navGoals.value.length
      if (!useRangePlan) {
        if (!navGoals.value.length) {
          errorMsg.value = '请先在 3D 场景中点选至少 1 个目标点，或使用下方「范围建图」生成计划'
          return
        }
        if (!navPlan.value?.ok) {
          await planNavPreview()
          if (!navPlan.value?.ok) {
            errorMsg.value = navPlan.value?.reason ?? '全局路径规划未通过，请调整出生点或目标点'
            return
          }
        }
      }
      const cap3d = Math.min(CLOUD_CAP_MAX, 160000)
      if (cap3d !== cloudCap) {
        cloudCap = cap3d
        terrainBuf = new Float32Array(cloudCap * 3)
        buildPointClouds()
      }
      await loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${sceneSel.value}.glb`)
      ensureSector(360, 12)
      const navWps = useRangePlan ? rangePlan.value!.waypoints_enu : (navPlan.value?.waypoints_enu ?? [])
      const navLp = useRangePlan ? rangePlan.value!.loop : navLoop.value
      const spNav: [number, number, number] | null = spawnPick.value
        ? [spawnPick.value[0], spawnPick.value[1], 0]
        : (navPlan.value?.start_enu ? [navPlan.value.start_enu[0], navPlan.value.start_enu[1], 0] : null)
      const info = await api.patrolStart({
        scene: sceneSel.value,
        mode: 'navigate',
        map_id: priorSel.value,
        goals_enu: useRangePlan ? navWps : navGoals.value,
        loop: navLp,
        custom_plan: navWps.length
          ? { waypoints: navWps, loop: navLp }
          : null,
        spawn_enu: spNav,
        obstacles: navObstacles.value.length ? navObstacles.value : null,
        budget_s: budgetS.value,
      })
      resetSessionVisuals()
      spawnPickMode.value = false
      navPickMode.value = 'none'
      rangePickMode.value = false
      rangeCovPct.value = useRangePlan ? 0 : null
      liveNavWaypoints.value = navWps.length ? [...navWps] : []
      rebuildNavVisuals()
      if (info.obstacles?.length) rebuildObstacleMeshes(info.obstacles)
      terrainTrail = []
      Object.assign(session, info)
      if (!wsOpen.value) connectWs()
      return
    }
    const preset = presets.value[presetSel.value] ?? null
    if (preset?.offline_only) {  // 票 174:离线档前端先行拦截(后端 409 同口径兜底)
      errorMsg.value = '该预设为 3D 离线建图档(仅票 177 扫描管线专用),不进会话 start'
      return
    }
    // 票 174 刀 3:推流链路多线自适应——累积容量按层数放大(4 线试跑档=×4),
    // 容量变化才重建点云/地形缓冲(地形面板栅格逻辑不变,仍按命中累积)。
    const cap = Math.min(CLOUD_CAP_BASE * Math.max(1, preset ? presetLayerN(preset) : 1), CLOUD_CAP_MAX)
    if (cap !== cloudCap) {
      cloudCap = cap
      terrainBuf = new Float32Array(cloudCap * 3)
      buildPointClouds()
    }
    await loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${sceneSel.value}.glb`)
    if (preset) {
      ensureSector(Number(preset.fov_deg ?? 360), Number(preset.range_m ?? 12))
    }
    const info = await api.patrolStart({
      scene: sceneSel.value, mode: modeSel.value, lidar: preset,
      budget_s: budgetS.value,
      // 票 172:自选出生点(ENU x,y + yaw=0);null=缺省 dog_loop 固化 spawn
      spawn_enu: spawnPick.value ? [spawnPick.value[0], spawnPick.value[1], 0] : null,
      // 票 175:自定义计划载荷(waypoints 透传,scene 仍提供世界/出生点);null=现役两模式
      custom_plan: rangePlan.value
        ? { waypoints: rangePlan.value.waypoints_enu, loop: rangePlan.value.loop }
        : null,
      obstacles: navObstacles.value.length ? navObstacles.value : null,
    })
    resetSessionVisuals() // 票 209 刀 4:新会话=干净地图(start 失败则保留旧终态展示)
    spawnPickMode.value = false
    navPickMode.value = 'none'
    rangePickMode.value = false
    rangeCovPct.value = rangePlan.value ? 0 : null // 票 175:覆盖核算重零(map 帧驱动累加)
    terrainTrail = [] // 票 173:新会话轨迹重零(栅格首帧整帧重建,无需清)
    Object.assign(session, info)
    if (!wsOpen.value) connectWs() // 票 182:ended 态重启时 WS 仍在(防双连接)
  } catch (e: any) {
    errorMsg.value = `开启失败: ${e?.message ?? e}`
  } finally {
    starting.value = false
  }
}

async function stopSession(): Promise<void> {
  if (stopping.value) return
  stopping.value = true
  try {
    disconnectWs()
    Object.assign(session, await api.patrolStop())
  } catch (e: any) {
    errorMsg.value = `停止失败: ${e?.message ?? e}`
  } finally {
    stopping.value = false
  }
}

const nav = computed(() => {
  const s = lastState.value
  return s?.nav ?? null
})

/* —— 生命周期 —— */
/* 票 172:切场景即换装(下拉选择不再等到「开始巡检」才生效)+ 出生点选择复位 */
watch(sceneSel, (s) => {
  resetSpawn()
  clearNavGoals()
  clearNavObstacles()
  clearTraversabilityLayer()
  resetSessionVisuals() // 票 209 刀 4:切场景不带旧会话点云/地图/狗位(跨场景残影消除;含地形重零)
  void loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${s}.glb`)
  void loadSceneApron(s)
  void loadCoverageLayer2(s)   // 票 206 件②:可走栅格随场景换装
  void loadScanCloudLayer2(s)  // 票 206 件②:离线管线点云随场景换装
  void refreshPriorMaps(s)     // 票 216:先验地图清单随场景换装(缺省自动载最新)
  void loadDefectAnchors(s)    // 票 216:缺陷 3D 锚定层随场景换装
})

onMounted(async () => {
  try {
    const info = await api.patrolScenes()
    scenes.value = info.scenes
    presets.value = info.lidar_presets
    presetSel.value = Object.keys(info.lidar_presets)[0] ?? ''
    const st = await api.patrolStatus()
    Object.assign(session, st)
    // 票 209 刀 4:仅 running 自重建——ended 不再自动回放冻结帧(用户实勘:进入页面=
    // 干净地图,历史扫描层/狗位残影不带入;上一轮 t265 的「ended 也重连可重建」口径
    // 与之冲突,按用户本轮拍板改为干净进入,终局复盘走「会话回放」页录制件)。
    // chips 仍如实显示 ended(上方 Object.assign(session, st))。
    if (st.status === 'running') {
      sceneSel.value = st.scene ?? sceneSel.value
      modeSel.value = (st.mode as any) ?? modeSel.value
      if (st.lidar) {
        ensureSector(Number((st.lidar as any).fov_deg ?? 360), Number((st.lidar as any).range_m ?? 12))
      }
      const glb = info.scenes.find(s => s.scene === st.scene)?.glb
      if (glb) void loadSceneGlb(glb)
      connectWs()
    }
  } catch {
    /* 后端不可达:保持 idle */
  }
  buildStage()
  lastFrameT = performance.now()
  raf = requestAnimationFrame(renderLoop)
  // 票 135:场景 glb 挂载即预取——开始巡检不再等 66~135MB 首次解析(主线程冻结数十秒);
  // 须在 buildStage 之后(scene3 就位),loadSceneGlb 内部有已加载/进行中去重
  void loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${sceneSel.value}.glb`)
  void loadSceneApron(sceneSel.value) // 票 172:apron 同步预取(无资产场景静默)
  void loadCoverageLayer2(sceneSel.value)  // 票 206 件②:可走栅格预取
  void loadScanCloudLayer2(sceneSel.value) // 票 206 件②:管线点云预取(无产物静默)
  void refreshPriorMaps(sceneSel.value)    // 票 216:先验地图预取(缺省自动载最新)
  void loadDefectAnchors(sceneSel.value)   // 票 216:缺陷 3D 锚定层预取
  ;(window as any).__p118 = {
    session: () => ({ ...session }),
    ws: () => wsOpen.value,
    state: () => lastState.value,
    lidar: () => lidarSummary.value,
    scanSeq: () => scanSeq.value,
    cloudN: () => cloudN.value,
    map: () => mapStats.value,
    glbLoaded: () => !!sceneGlb,
    apronLoaded: () => !!apronObj,
    spawnPick: () => spawnPick.value,
    setSpawn: (x: number, y: number) => { spawnPick.value = [x, y]; setSpawnMarker(spawnPick.value) },
    // 票 173:地形面板可观测面
    terrain: () => ({
      open: terrainOpen.value, mode: terrainMode.value, cells: terrain.cellCount,
      meta: terrain.meta ? { ...terrain.meta } : null,
      zTop: terrain.zTop, zBottom: terrain.zBottom,
      trail: terrainTrail.length / 2, pos: { ...terrainPos },
    }),
    feedTerrain: (pts: number[][], mode?: 'top' | 'ground') => {
      // E2E/调试注入:ENU 米制点(不依赖后端会话)
      const n = pts.length
      terrainCount = n // 票 185 余量刀:精细档切换就地重喂用
      for (let i = 0; i < n; i++) {
        terrainBuf[i * 3] = pts[i][0]
        terrainBuf[i * 3 + 1] = pts[i][1]
        terrainBuf[i * 3 + 2] = pts[i][2]
      }
      terrain.rebuild(terrainBuf, n)
      terrainUi.cells = terrain.cellCount
      terrainUi.zTop = terrain.zTop
      terrainUi.zBottom = terrain.zBottom
      terrainUi.res = terrain.res
      if (mode) terrainMode.value = mode
      paintTerrainOff()
      renderTerrainPanel()
      return terrainUi
    },
    // 票 175:范围建图可观测面/驱动面(E2E/调试——画范围点击的射线拾取段由
    // 票 172 出生点同路径覆盖,此处直达 addRangePt 后的同一代码路径)
    range: () => ({
      pick: rangePickMode.value, pts: rangePts.value.length,
      plan: rangePlan.value ? { mode: rangePlan.value.mode, wp: rangePlan.value.n_waypoints,
                                loop: rangePlan.value.loop } : null,
      cov: rangeCovPct.value,
    }),
    addRangePt: (x: number, y: number) => {
      rangePts.value.push([Math.round(x * 10) / 10, Math.round(y * 10) / 10])
      rebuildRangeMesh()
      return rangePts.value.length
    },
    clearRangePts: () => { clearRange() },
    // 票 180:UI 参考件可观测面/驱动面(E2E/调试)
    cam: () => ({ mode: camMode.value, orbit: { ...camOrbit } }),
    setCam: (m: 'third' | 'free' | 'first') => { camMode.value = m },
    focusDog: () => { focusDog() },
    layers: () => layers.map(l => ({ key: l.key, on: l.on })),
    setLayer: (k: string, on: boolean) => {
      const l = layers.find(x => x.key === k)
      if (l) l.on = on
      return layers.map(x => ({ key: x.key, on: x.on }))
    },
    // 票 206 件②:栅格/点云层可观测面(E2E)
    cov: () => ({ cells: covCells.value, note: covNote.value, opacity: covOpacity.value,
                  visible: covLayer?.group.visible ?? false }),
    scan: () => ({ n: scanCloudN.value, opacity: scanOpacity.value,
                   visible: scanLayer?.group.visible ?? false }),
    setOpacity: (k: string, v: number) => {
      if (k === 'grid') covOpacity.value = v
      if (k === 'cloud') scanOpacity.value = v
      return { grid: covOpacity.value, cloud: scanOpacity.value }
    },
    notes: () => notesOpen.value,
    fps: () => fpsVal.value,
    dog: () => ({ placed: dogPlaced }), // 票 186:落位门控可观测面(E2E)
    terrainStyle: () => ({ adaptive: terrainAdaptive.value, shade: terrainShade.value,
                           relief: terrainRelief.value, fine: terrainFine.value, dots: terrainDots.value,
                           stretch: terrain.lastStretch ? { ...terrain.lastStretch } : null,
                           reliefXf: terrain.lastRelief ? { ...terrain.lastRelief } : null }),
    setTerrainStyle: (a?: boolean, s?: boolean, r?: boolean, f?: boolean, d?: boolean) => {
      if (a != null) setTerrainAdaptive(a)
      if (s != null) setTerrainShade(s)
      if (r != null) setTerrainRelief(r)
      if (f != null) setTerrainFine(f) // 票 185 余量刀:精细栅格档
      if (d != null) setTerrainDots(d) // 票 186:点阵呈现档
      return { adaptive: terrainAdaptive.value, shade: terrainShade.value,
               relief: terrainRelief.value, fine: terrainFine.value, dots: terrainDots.value,
               stretch: terrain.lastStretch ? { ...terrain.lastStretch } : null,
               reliefXf: terrain.lastRelief ? { ...terrain.lastRelief } : null }
    },
  }
  // 票 218（M3 可观测面/E2E 辅助，不触既有 __p118 契约）
  ;(window as any).__p218 = {
    mode: () => modeSel.value,
    setMode: (m: 'loop' | 'coverage' | 'navigate') => { modeSel.value = m },
    setScene: (s: string) => { sceneSel.value = s },
    setPrior: (id: string) => { priorSel.value = id },
    setSpawn: (xy: [number, number]) => { spawnPick.value = [xy[0], xy[1]]; setSpawnMarker(spawnPick.value) },
    setGoals: (gs: [number, number][]) => { navGoals.value = gs.map(p => [p[0], p[1]]); rebuildNavVisuals() },
    setObstacles: (obs: StaticObstacleSpec[]) => { navObstacles.value = [...obs]; rebuildObstacleMeshes(navObstacles.value) },
    planPreview: () => planNavPreview(),
    applySuggestedSpawn,
    trav: () => travData.value ? { free_area_m2: travData.value.free_area_m2, n_components: travData.value.n_components, recommended_spawn: travData.value.recommended_spawn, cache_hit: travData.value.cache_hit } : null,
    plan: () => navPlan.value,
    liveWaypoints: () => [...liveNavWaypoints.value],
    session: () => ({ ...session }),
    state: () => lastState.value,
  }
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  disconnectWs()
  covLayer?.dispose()
  covLayer = null
  scanLayer?.dispose()
  scanLayer = null
  actor?.dispose()
  actor = null
  renderer?.dispose()
  void api.patrolStop().catch(() => {})
})
</script>

<template>
  <div class="patrol-view">
    <div
      ref="stageEl"
      class="patrol-stage"
      :class="{ picking: spawnPickMode || rangePickMode || navPickMode !== 'none' }"
      @pointerdown="onDragStart"
      @pointermove="onDragMove"
      @pointerup="onDragEnd"
      @pointerleave="onDragEnd"
      @wheel.prevent="onWheel"
      @click="onStageClick"
    >
      <canvas></canvas>

      <div v-if="spawnPickMode" class="hud hud-pick">点选模式:在地图上点击 = 设为出生点(可走性由后端校验) · 再点「地图点选」退出</div>
      <div v-else-if="navPickMode === 'goal'" class="hud hud-pick">目标点选模式:在 3D 场景可走地面点击依次添加导航目标点 · 再点「点选目标」退出</div>
      <div v-else-if="navPickMode === 'obstacle'" class="hud hud-pick">路障点选模式:在 3D 场景点击放置未建图静态路障(1.2×0.8×0.9m) · 再点「点选放路障」退出</div>
      <div v-else-if="rangePickMode" class="hud hud-pick">画范围模式:在 3D 场景地面依次点击添加多边形顶点(≥3 点可生成计划) · 再点「画范围」退出</div>

      <div class="hud hud-tl">
        <div class="hud-row">
          <button class="btn btn-ghost" @click="router.push('/dog-replay')">← 返回回放</button>
          <!-- 票 206:巡检会话回放并列路由入口(会话详情面) -->
          <button class="btn-mini" @click="router.push('/dog-patrol-replay')">会话回放</button>
          <strong>狗巡检 · 雷达扫描</strong>
          <span class="chip" :class="session.status === 'running' ? 'chip-ok' : session.status === 'ended' ? 'chip-warn' : ''">
            会话 {{ session.status === 'running' ? '运行中' : session.status === 'ended' ? '已结束' : '未开启' }}
          </span>
          <span class="chip" :class="wsOpen ? 'chip-ok' : 'chip-warn'">WS {{ wsOpen ? '已连' : '未连' }}</span>
        </div>
        <div class="hud-row hud-sub">
          <span>场景 {{ session.scene ?? '—' }} ·
            {{ session.mode === 'navigate' ? '先验导航(3D避障)' : session.mode === 'coverage' ? '覆盖巡检' : session.mode === 'custom' ? '自定义范围' : '环线' }}</span>
          <span v-if="nav">航点 {{ nav.wp_index }}/{{ nav.waypoints }}<template v-if="nav.laps"> · 圈 {{ nav.laps }}</template></span>
          <span v-if="nav?.avoid_mode" class="chip" :class="nav.avoid_mode === 'blocked' || nav.avoid_mode === 'blocked_wait' ? 'chip-warn' : 'chip-ok'">
            避障 {{ nav.avoid_mode }}<template v-if="nav.replan_count"> · 重规划 {{ nav.replan_count }}</template>
          </span>
          <span v-if="lastState">t={{ lastState.t }}s</span>
          <span v-if="lastState?.result" class="chip chip-warn">
            {{ lastState.result === 'blocked' ? '路径受阻已安全停定 (blocked)' : `终局: ${lastState.result}` }}
          </span>
        </div>
        <!-- 票 215 定案 7:常驻诚实角标(M2 双模式·仿真 3D 建图≠真 SLAM) -->
        <div class="hud-row">
          <span class="chip chip-badge">仿真 3D 建图（已知位姿）· 非真 SLAM</span>
        </div>
        <!-- 票 180 刀 2:相机跟随预设(Third/Free/First+回到狗;缺省 third=票 118 行为) -->
        <div class="hud-row small cam-row">
          <span class="dim">相机</span>
          <button class="btn-mini" :class="{ on: camMode === 'third' }" @click="camMode = 'third'">跟随</button>
          <button class="btn-mini" :class="{ on: camMode === 'free' }" @click="camMode = 'free'">自由</button>
          <button class="btn-mini" :class="{ on: camMode === 'first' }" @click="camMode = 'first'">第一人称</button>
          <button class="btn-mini" title="注视点回到狗位(自由档跳转不恢复跟随)" @click="focusDog">回到狗</button>
        </div>
      </div>

      <!-- 票 180 刀 2:口径注记块(右上角可折叠;页内诚实口径集中呈现) -->
      <div class="notes-panel" :class="{ collapsed: !notesOpen }" @pointerdown.stop @click.stop @wheel.stop>
        <button class="notes-head" @click="notesOpen = !notesOpen">
          <span>口径注记</span>
          <span class="tag">如实</span>
          <span class="notes-fold">{{ notesOpen ? '▾' : '▸' }}</span>
        </button>
        <ul v-show="notesOpen" class="notes-body">
          <li>已知位姿建图 · 非 SLAM(位姿取真值累积)</li>
          <li>扫描扇面=配置范围;命中点=仿真射线实测</li>
          <li>狗视角锚框=预注册实例投影 · 非 YOLO 实时检测</li>
          <li>单层 2D 传感器形态,高程带受限(票 169)</li>
        </ul>
      </div>

      <!-- 票 180 刀 2:图层开关组(缺省全开=零回退);票 206 件②栅格/点云透明度;票 216 先验地图 -->
      <div class="layers-panel" @pointerdown.stop @click.stop @wheel.stop>
        <span class="layers-title">图层</span>
        <label v-for="l in layers" :key="l.key" class="layer-item">
          <input type="checkbox" v-model="l.on" />{{ l.label }}
        </label>
        <label class="layer-item">
          栅格α<input type="range" min="0.05" max="1" step="0.05" v-model.number="covOpacity" />
        </label>
        <label class="layer-item">
          云α<input type="range" min="0.05" max="1" step="0.05" v-model.number="scanOpacity" />
        </label>
        <label v-if="priorMaps.length" class="layer-item layer-prior">
          先验<select v-model="priorSel" class="prior-sel" title="3D 建图采集保存的场景先验地图(一键加载·0.20m 降采样叠加)">
            <option v-for="m in priorMaps" :key="m.map_id" :value="m.map_id">{{ m.map_id }}</option>
          </select>
          α<input type="range" min="0.05" max="1" step="0.05" v-model.number="priorOpacity" />
        </label>
        <span v-if="priorMeta" class="layer-item layer-note" :title="`扫描 ${priorMeta.n_scans ?? '—'} 帧 · ${priorMeta.created_at ?? ''}`">
          {{ priorMeta.n?.toLocaleString() }} 点 · {{ priorMeta.pose_source }}
        </span>
      </div>

      <!-- 票 170B:狗视角实时取景+缺陷锚框(ego 相机 2Hz ws cam 帧;框=后端投影) -->
      <div class="cam-panel" v-show="camFrame">
        <div class="cam-head">
          <span class="cam-title">狗视角</span>
          <span class="tag">ego 2Hz</span>
          <span v-if="camFrame" class="cam-t">t={{ camFrame.t }}s</span>
        </div>
        <div v-if="camFrame" class="cam-body" :style="{ aspectRatio: camFrame.w + ' / ' + camFrame.h }">
          <img class="cam-img" :src="'data:image/jpeg;base64,' + camFrame.b64" alt="狗视角取景" />
          <div
            v-for="b in camBoxes"
            :key="b.id"
            class="cam-box"
            :style="{ left: (b.x / camFrame.w) * 100 + '%', top: (b.y / camFrame.h) * 100 + '%', width: (b.w / camFrame.w) * 100 + '%', height: (b.h / camFrame.h) * 100 + '%' }"
          >
            <span class="cam-box-tag">{{ b.id }} {{ b.type }} {{ b.dist_m }}m</span>
          </div>
          <div v-if="!camBoxes.length" class="cam-none">视野内无已注册缺陷</div>
        </div>
      </div>

      <!-- 票 173:点云三维地形图面板(左上角可拖拽停靠/可收起;俯视高程栅格,零后端改动) -->
      <div
        class="terrain-panel"
        :class="{ collapsed: !terrainOpen }"
        :style="{ left: terrainPos.x + 'px', top: terrainPos.y + 'px' }"
        @pointerdown.stop
        @click.stop
        @wheel.stop
      >
        <div
          class="terrain-head"
          @pointerdown="onTerrainDragStart"
        >
          <span class="terrain-title">点云地形图</span>
          <span class="tag">已知位姿建图</span>
          <button class="terrain-fold" :title="terrainOpen ? '收起' : '展开'"
                  @click.stop="toggleTerrain">{{ terrainOpen ? '▾' : '▸' }}</button>
        </div>
        <div v-show="terrainOpen" class="terrain-body">
          <canvas ref="terrainCanvas" class="terrain-canvas" width="264" height="176"></canvas>
          <div class="terrain-legend">
            <span class="lg-txt">{{ terrainUi.auto ? terrainUi.lo.toFixed(2) + 'm' : '0m' }}</span>
            <span class="lg-bar" aria-hidden="true"></span>
            <span class="lg-txt">{{ terrainUi.auto ? terrainUi.hi.toFixed(2) + 'm' : '3m+' }}</span>
            <span class="lg-gap"></span>
            <button class="btn-mini" :class="{ on: terrainMode === 'top' }" @click="setTerrainMode('top')">结构</button>
            <button class="btn-mini" :class="{ on: terrainMode === 'ground' }" @click="setTerrainMode('ground')">地面</button>
            <span class="lg-gap"></span>
            <!-- 票 180 刀 1:呈现档(自动对比=自适应 p5~p95;明暗=坡向 hillshade;固定+平面=173 原行为) -->
            <button class="btn-mini" :class="{ on: terrainAdaptive }" @click="setTerrainAdaptive(!terrainAdaptive)">自动对比</button>
            <button class="btn-mini" :class="{ on: terrainShade }" @click="setTerrainShade(!terrainShade)">明暗</button>
            <!-- 票 185:2.5D 斜射缺省档;余量刀增精细栅格档(调研19:0.15m 格=单层云去重距,关=0.25m 原行为);票 186 点阵档(调研19 一-2 中心点渲染) -->
            <button class="btn-mini" :class="{ on: terrainRelief }" @click="setTerrainRelief(!terrainRelief)">立体</button>
            <button class="btn-mini" :class="{ on: terrainFine }" @click="setTerrainFine(!terrainFine)">精细</button>
            <button class="btn-mini" :class="{ on: terrainDots }" title="点阵=格心单点(点云风格;关=整块填充)"
                    @click="setTerrainDots(!terrainDots)">点阵</button>
          </div>
          <div class="terrain-stats">
            <span>格 {{ terrainUi.cells }}</span>
            <span v-if="terrainUi.cells > 0">z {{ terrainUi.zBottom.toFixed(2) }}~{{ terrainUi.zTop.toFixed(2) }}m · {{ terrainUi.res }}m</span>
            <span v-if="nav">航点 {{ nav.wp_index }}/{{ nav.waypoints }}</span>
            <span v-if="mapStats">观测覆盖 {{ (mapStats.observed_frac * 100).toFixed(0) }}%</span>
          </div>
          <p class="hint terrain-hint">高程栅格(地形色带=低深绿→高暖黄;主视口点云=118 冻结配色);单层 2D 形态,高程带受限(票 169);立体=2.5D 斜射档,点阵=格心单点,精细=0.15m 格(大场景超帽自动加粗,以格距如实显示);轨迹=弱化面包屑。</p>
        </div>
      </div>

      <div class="hud hud-bl">
        <div class="hud-row small">
          <span class="dot scan-dot"></span> 最新扫描命中(仿真射线实测)
        </div>
        <div class="hud-row small"><span class="dot cloud-dot"></span> 累积点云 {{ cloudN }} 点(0.15m 体素)</div>
        <div class="hud-row small"><span class="dot sector-dot"></span> 扇面=扫描范围(配置值,非命中)</div>
        <div class="hud-row small dim">扫掠线=可视化节奏,非实测扫描时序(真扫描整帧瞬时)</div>
      </div>

      <!-- 票 180 刀 2:状态脚注条(点云数·帧率·WS 通道·sim t;Web SLAM Viewer 底部状态条形态) -->
      <div class="status-footer">
        <span>点云 {{ cloudN }}</span>
        <span>{{ fpsVal }} fps</span>
        <span :class="wsOpen ? 'sf-ok' : 'sf-warn'">WS {{ wsOpen ? '已连' : '未连' }}</span>
        <span v-if="lastState">t={{ lastState.t }}s</span>
        <span v-if="session.scene" class="dim">{{ session.scene }}</span>
      </div>
    </div>

    <aside class="patrol-panel">
      <h2>巡检雷达</h2>
      <p v-if="errorMsg" class="err">{{ errorMsg }}</p>

      <div class="field">
        <label>场景</label>
        <select v-model="sceneSel" :disabled="session.status === 'running'">
          <option v-for="s in scenes" :key="s.scene" :value="s.scene">
            {{ s.scene }}{{ s.has_coverage ? ' (含覆盖路径)' : '' }}
          </option>
        </select>
      </div>

      <div class="field">
        <label>任务</label>
        <div class="seg">
          <button :class="{ on: modeSel === 'loop' }" :disabled="session.status === 'running'"
                  @click="modeSel = 'loop'">环线巡检</button>
          <button :class="{ on: modeSel === 'coverage' }" :disabled="session.status === 'running' || !coverageAvailable"
                  :title="coverageAvailable ? '' : '该场景无 coverage_patrol.json'"
                  @click="modeSel = 'coverage'">覆盖巡检</button>
          <button :class="{ on: modeSel === 'navigate' }" :disabled="session.status === 'running'"
                  title="票 218(M3):基于先验 3D 地图可通行性代价图的多目标规划 + 10Hz 3D 局部避障"
                  @click="modeSel = 'navigate'">先验导航</button>
        </div>
      </div>

      <!-- 票 218（M3 增量）：先验地图多目标规划 + 静态路障注入（仅 navigate 模式展开） -->
      <div class="field nav-card" v-if="modeSel === 'navigate'">
        <label>先验地图与可通行性</label>
        <select v-model="priorSel" :disabled="session.status === 'running'">
          <option value="" disabled>{{ priorMaps.length ? '选择先验地图…' : '暂无先验地图(先去 3D 建图采集)' }}</option>
          <option v-for="m in priorMaps" :key="m.map_id" :value="m.map_id">
            {{ m.map_id }} ({{ (m.n_points ?? 0).toLocaleString() }}点)
          </option>
        </select>
        <p class="hint" v-if="travLoading">正在构建 2.5D 可通行性代价图…</p>
        <p class="hint" v-else-if="travData">
          可走 {{ travData.free_area_m2 }}m² · {{ travData.n_components }} 连通域 · z中位 {{ travData.z_median ?? '—' }}m
          <span v-if="travData.cache_hit" class="dim">(缓存命中)</span>
        </p>
        <div class="spawn-row" v-if="travData?.recommended_spawn">
          <button class="btn-mini" :disabled="session.status === 'running'"
                  @click="applySuggestedSpawn(travData.recommended_spawn!)">
            采用本图推荐出生点 ({{ travData.recommended_spawn[0].toFixed(1) }}, {{ travData.recommended_spawn[1].toFixed(1) }})
          </button>
        </div>

        <label style="margin-top:6px;">多目标点 ({{ navGoals.length }})</label>
        <div class="spawn-row wrap">
          <button class="btn-mini" :class="{ on: navPickMode === 'goal' }" :disabled="session.status === 'running'"
                  @click="toggleNavPick('goal')">{{ navPickMode === 'goal' ? '点选目标中…' : '点选目标' }}</button>
          <button class="btn-mini" :disabled="!navGoals.length || session.status === 'running'" @click="undoNavGoal">撤销</button>
          <button class="btn-mini" :disabled="!navGoals.length || session.status === 'running'" @click="clearNavGoals">清空</button>
          <label class="inline-chk"><input type="checkbox" v-model="navLoop" :disabled="session.status === 'running'" />闭环</label>
        </div>
        <div class="hint" v-if="navGoals.length">
          <span v-for="(g, gi) in navGoals" :key="gi" style="margin-right:6px;">
            G{{ gi + 1 }}({{ g[0].toFixed(1) }},{{ g[1].toFixed(1) }})
          </span>
        </div>
        <div class="spawn-row" v-if="navGoals.length && priorSel">
          <button class="btn-mini on" :disabled="navPlanning || session.status === 'running'" @click="planNavPreview">
            {{ navPlanning ? '规划中…' : '预览全局路径' }}
          </button>
        </div>
        <p class="hint" v-if="navPlan?.ok">
          ✓ 全局路径 {{ navPlan.length_m }}m · {{ navPlan.n_waypoints }} 航点 · {{ navPlan.elapsed_ms }}ms（默认 patrol_light 10Hz 3D 避障）
        </p>
        <div v-if="navPlan && !navPlan.ok" class="nav-refuse">
          <p class="hint preset-warn">✗ {{ navPlan.reason }}</p>
          <button v-if="navPlan.suggested_spawn" class="btn-mini on" :disabled="session.status === 'running'"
                  @click="applySuggestedSpawn(navPlan.suggested_spawn)">
            一键切换出生点至目标台地 ({{ navPlan.suggested_spawn[0].toFixed(1) }}, {{ navPlan.suggested_spawn[1].toFixed(1) }})
          </button>
        </div>

        <label style="margin-top:6px;">未建图静态路障 ({{ navObstacles.length }})</label>
        <div class="spawn-row wrap">
          <button class="btn-mini" :class="{ on: navPickMode === 'obstacle' }" :disabled="session.status === 'running'"
                  @click="toggleNavPick('obstacle')">{{ navPickMode === 'obstacle' ? '点选放路障中…' : '点选放路障' }}</button>
          <button class="btn-mini" :disabled="!navPlan?.ok || session.status === 'running'"
                  title="在规划路径中段注入 1.2×0.8×0.9m 未建图路障测试绕行"
                  @click="injectMidpathObstacle(false)">中段路障</button>
          <button class="btn-mini" :disabled="!navPlan?.ok || session.status === 'running'"
                  title="在规划路径中段注入 5.0m 宽封路路障测试 blocked 停定"
                  @click="injectMidpathObstacle(true)">封路测试</button>
          <button v-if="navObstacles.length" class="btn-mini" :disabled="session.status === 'running'"
                  @click="clearNavObstacles">清空路障</button>
        </div>
        <div v-for="(ob, oi) in navObstacles" :key="oi" class="spawn-row" style="font-size:11px;">
          <span>{{ ob.label ?? `路障${oi + 1}` }} ({{ ob.pos[0].toFixed(1) }}, {{ ob.pos[1].toFixed(1) }}) {{ ob.size[0] }}×{{ ob.size[1] }}m</span>
          <button class="btn-mini" :disabled="session.status === 'running'" @click="removeNavObstacle(oi)">删</button>
        </div>
      </div>

      <div class="field">
        <!-- 票 172:出生点自选(缺省 = dog_loop.json spawn_enu;点选经后端可走栅格校验) -->
        <label>出生点</label>
        <div class="spawn-row">
          <span class="spawn-val" :title="spawnPick ? '自选出生点(场景系 ENU)' : defaultSpawnText">
            {{ spawnPick ? `自选 (${spawnPick[0]}, ${spawnPick[1]})` : defaultSpawnText }}
          </span>
          <button class="btn-mini" :class="{ on: spawnPickMode }" :disabled="session.status === 'running'"
                  @click="toggleSpawnPick">{{ spawnPickMode ? '点选中…' : '地图点选' }}</button>
          <button v-if="spawnPick" class="btn-mini" :disabled="session.status === 'running'"
                  title="恢复场景缺省出生点" @click="resetSpawn">缺省</button>
        </div>
        <!-- 票 218:场景台地预置出生点（北广场/建筑正面广场） -->
        <div class="spawn-row wrap" v-if="spawnPresets.length">
          <button v-for="pr in spawnPresets" :key="pr.id" class="btn-mini"
                  :class="{ on: spawnPick?.[0] === pr.spawn_enu[0] && spawnPick?.[1] === pr.spawn_enu[1] }"
                  :disabled="session.status === 'running'"
                  :title="`预置台地 ENU (${pr.spawn_enu[0]}, ${pr.spawn_enu[1]})`"
                  @click="pickPresetSpawn(pr.spawn_enu)">{{ pr.label }}</button>
        </div>
        <!-- 票 209 刀 4:出生点候选(一键设值;可走性后端兜底) -->
        <div class="spawn-row wrap" v-if="spawnCandidates.length && !spawnPresets.length">
          <button v-for="(c, ci) in spawnCandidates" :key="ci" class="btn-mini"
                  :class="{ on: spawnPick?.[0] === c[0] && spawnPick?.[1] === c[1] }"
                  :disabled="session.status === 'running'"
                  :title="`候选出生点 ENU (${c[0]}, ${c[1]})`"
                  @click="pickCandidate(c)">候选{{ ci + 1 }} ({{ c[0] }}, {{ c[1] }})</button>
        </div>
      </div>

      <div class="field" v-if="modeSel !== 'navigate'">
        <!-- 票 174:观测域三分——现役 2D / 3D 在线试跑(169 no-go 标注,可起会话)/
             3D 离线建图(offline_only 灰显,仅票 177 扫描管线) -->
        <label>雷达参数(观测域三分)</label>
        <select v-model="presetSel" :disabled="session.status === 'running'">
          <optgroup v-if="stockPresets.length" label="现役 2D">
            <option v-for="[pk] in stockPresets" :key="pk" :value="pk">{{ pk }}</option>
          </optgroup>
          <optgroup v-if="trialPresets.length" label="3D 在线试跑(票 169 no-go)">
            <option v-for="[pk] in trialPresets" :key="pk" :value="pk">{{ pk }} · no-go·试跑/演示用</option>
          </optgroup>
          <optgroup v-if="offlinePresets.length" label="3D 离线建图(仅离线)">
            <option v-for="[pk] in offlinePresets" :key="pk" :value="pk" disabled>
              {{ pk }} · 仅离线(票 177 扫描管线专用)
            </option>
          </optgroup>
        </select>
        <p class="hint" v-if="curPreset">
          FOV {{ curPreset.fov_deg }}° · 量程 {{ curPreset.range_m }}m ·
          {{ curPreset.rays }} 线 × {{ presetLayerN(curPreset) }}{{ typeof curPreset.layers === 'number' ? '环' : '层' }} ·
          {{ curPreset.rate_hz }}Hz · 点率≈{{ presetRate(curPreset).toLocaleString() }} 点/s
        </p>
        <p v-if="curPreset?.notice" class="hint" :class="{ 'preset-warn': curPreset?.tier === 'online_trial' }">
          {{ curPreset.notice }}
        </p>
        <p v-if="curPresetOffline" class="hint preset-warn">
          48 环超网关 4 层域,不进会话 start——扫描走票 177 离线管线(扫描 138s+后段 94s/场景)。
        </p>
      </div>

      <div class="field">
        <!-- 票 175:自定义范围建图——画范围(3D 地面点选)→生成计划(蛇形/周界环)→
             会话执行(载荷透传)→建图覆盖核算(观测格∩范围/范围可走格) -->
        <label>范围建图</label>
        <div class="spawn-row">
          <button class="btn-mini" :class="{ on: rangePickMode }" :disabled="session.status === 'running'"
                  @click="toggleRangePick">{{ rangePickMode ? '画范围中…' : '画范围' }}</button>
          <button class="btn-mini" :disabled="!rangePts.length || session.status === 'running'"
                  @click="undoRangePt">撤销点</button>
          <button class="btn-mini" :disabled="!rangePts.length || session.status === 'running'"
                  @click="clearRange">清空</button>
        </div>
        <p class="hint" v-if="rangePts.length">
          已画 {{ rangePts.length }} 顶点{{ rangePts.length >= 3 ? '(可生成计划)' : '(至少 3 点闭合范围)' }}
        </p>
        <div class="spawn-row" v-if="rangePts.length >= 3">
          <button class="btn-mini" :disabled="planLoading || session.status === 'running'" @click="genPlan">
            {{ planLoading ? '规划中…' : (rangePlan ? '重新生成计划' : '生成计划') }}
          </button>
        </div>
        <p class="hint" v-if="rangePlan">
          计划已装载:{{ rangePlan.shape_mode === 'v4_traversability' ? '先验2.5D蛇形' : '蛇形' }} ·
          {{ rangePlan.n_waypoints }} 航点 · 路径 {{ rangePlan.path_len_m }}m ·
          范围可走 {{ rangePlan.walkable_area_m2 }}m²(多边形 {{ rangePlan.polygon_area_m2 }}m²)
          <button class="btn-mini" :disabled="session.status === 'running'" @click="clearPlan">卸载</button>
        </p>
        <p class="hint preset-warn" v-if="rangePlan?.fallback_reason">{{ rangePlan.fallback_reason }}</p>
        <p class="hint" v-if="rangePlan">开始巡检即按该范围计划执行{{ priorSel ? '（已结合先验2.5D可通行性图与3D避障）' : '' }}。</p>
      </div>

      <div class="field">
        <label>预算 s</label>
        <input v-model.number="budgetS" type="number" min="30" max="2400" step="30"
               :disabled="session.status === 'running'" />
      </div>

      <div class="actions">
        <button class="btn btn-primary" :disabled="starting || session.status === 'running'"
                @click="startSession">
          {{ starting ? '拉起中…' : '开始巡检' }}
        </button>
        <button class="btn" :disabled="stopping || (session.status !== 'running' && session.status !== 'ended')"
                @click="stopSession">停止</button>
      </div>

      <h3>雷达遥测</h3>
      <dl class="tele">
        <dt>扫描帧</dt><dd>{{ lidarSummary?.n_scans ?? '—' }}</dd>
        <dt>命中点(最近帧)</dt><dd>{{ lidarSummary?.params ? lastState?.lidar?.cloud_n ?? '—' : '—' }}</dd>
        <dt>累积点云</dt><dd>{{ cloudN }}</dd>
        <dt>单帧耗时</dt>
        <dd>{{ lidarSummary?.scan_ms_last != null ? `${lidarSummary.scan_ms_last}ms` : '—' }}
          <span v-if="lidarSummary?.scan_ms_mean != null" class="dim">(均值 {{ lidarSummary.scan_ms_mean }}ms)</span></dd>
      </dl>

      <h3>占据栅格 <span class="tag">已知位姿建图 · 非 SLAM</span></h3>
      <canvas ref="mapCanvas" class="map-canvas" width="360" height="170"></canvas>
      <dl class="tele" v-if="mapStats">
        <dt>free / occupied</dt>
        <dd>{{ mapStats.free }} / {{ mapStats.occupied }}</dd>
        <dt>观测覆盖</dt><dd>{{ (mapStats.observed_frac * 100).toFixed(1) }}%</dd>
        <dt v-if="rangePlan">范围覆盖</dt>
        <dd v-if="rangePlan">{{ rangeCovPct != null ? rangeCovPct.toFixed(1) + '%' : '—' }}
          <span class="dim">(观测格∩范围/范围可走格)</span></dd>
        <dt>分辨率</dt><dd>{{ mapStats.res }}m · {{ mapStats.nx }}×{{ mapStats.ny }}</dd>
      </dl>
      <p class="hint">三态:深底=unknown · 灰=free(射线穿越) · 绿=occupied(射线命中);位姿取 MuJoCo 真值。</p>

      <h3>策略</h3>
      <p class="hint">
        {{ session.policy ?? 'm4_vel_b2_t117nav4' }}(crab 律,117 环线终局策略)。
        雷达不进策略观测——扫描与控制解耦(盲走策略不改)。
      </p>
    </aside>
  </div>
</template>

<style scoped>
.patrol-view {
  display: grid;
  grid-template-columns: 1fr 320px;
  height: 100%;
  min-height: 0;
}

.patrol-stage {
  position: relative;
  min-width: 0;
  background: #0d0f12;
}

.patrol-stage canvas {
  display: block;
  width: 100%;
  height: 100%;
}

.hud {
  position: absolute;
  display: flex;
  flex-direction: column;
  gap: 4px;
  pointer-events: none;
}

.hud-tl {
  top: 10px;
  left: 12px;
}

.hud-bl {
  bottom: 32px; /* 票 180:上移让位状态脚注条(原 10px) */
  left: 12px;
}

/* —— 票 180 刀 2:状态脚注条(底部整条;点云数·帧率·WS·t) —— */
.status-footer {
  position: absolute;
  left: 0;
  right: 0;
  bottom: 0;
  display: flex;
  align-items: center;
  gap: 14px;
  padding: 3px 12px;
  font-size: 11px;
  font-family: var(--mono, monospace);
  color: var(--text-secondary);
  background: rgba(13, 15, 18, 0.82);
  border-top: 1px solid var(--line-soft);
  pointer-events: none;
}

.status-footer .sf-ok {
  color: #7ee2a8;
}

.status-footer .sf-warn {
  color: var(--warn, #e8b74a);
}

/* —— 票 180 刀 2:口径注记块(右上角可折叠) —— */
.notes-panel {
  position: absolute;
  top: 10px;
  right: 12px;
  width: 252px;
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  z-index: 26;
  pointer-events: auto;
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

/* —— 票 180 刀 2:图层开关组(右下;缺省全开) —— */
.layers-panel {
  position: absolute;
  right: 12px;
  bottom: 32px;
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px 10px;
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  padding: 4px 10px;
  font-size: 11px;
  color: var(--text-secondary);
  pointer-events: auto;
  z-index: 25;
}

.layers-title {
  color: var(--text-muted);
}

.layer-item {
  display: flex;
  align-items: center;
  gap: 3px;
  cursor: pointer;
  user-select: none;
}

.layer-item input {
  accent-color: var(--warn, #e8b74a);
}

/* 票 216:先验地图选择/透明度/诚实注记(图层面板内) */
.prior-sel {
  background: var(--bg-panel, #171a1f);
  color: var(--text-secondary);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  font-size: 11px;
  padding: 1px 4px;
  max-width: 170px;
}
.layer-note {
  cursor: default;
  color: var(--text-muted, #7b8494);
}
.chip-badge {
  color: #e8b74a;
  border-color: #e8b74a;
}

.hud-pick {
  top: 56px;
  left: 12px;
  color: var(--warn, #e8b74a);
  font-size: 12px;
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  padding: 3px 8px;
  width: fit-content;
}

.patrol-stage.picking {
  cursor: crosshair;
}

.spawn-row {
  display: flex;
  align-items: center;
  gap: 6px;
}

/* 票 209 刀 4:出生点候选行(按钮带坐标文本,允许换行) */
.spawn-row.wrap {
  flex-wrap: wrap;
}

.spawn-val {
  flex: 1;
  font-family: var(--mono, monospace);
  font-size: 11px;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.btn-mini {
  background: transparent;
  border: 1px solid var(--line-soft);
  color: var(--text-secondary);
  font-size: 11px;
  padding: 2px 8px;
  cursor: pointer;
  white-space: nowrap;
}

.btn-mini.on {
  color: var(--warn, #e8b74a);
  border-color: currentColor;
}

.btn-mini:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.hud-row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: var(--text-secondary);
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  padding: 3px 8px;
  width: fit-content;
}

.hud-sub {
  color: var(--text-muted);
}

.hud-row.small {
  font-size: 11px;
  padding: 2px 8px;
}

.hud-row.dim,
.dim {
  color: var(--text-muted);
}

/* 票 180 刀 2:相机跟随预设行(hud 内可点;hud 本体 pointer-events:none) */
.cam-row {
  pointer-events: auto;
}

.dot {
  display: inline-block;
  width: 8px;
  height: 8px;
  border-radius: 50%;
}

.scan-dot {
  background: #8dffc0;
}

.cloud-dot {
  background: #e0b58a;
}

.sector-dot {
  background: #5da9c9;
}

.chip {
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  padding: 1px 6px;
  font-size: 11px;
}

.chip-ok {
  color: var(--ok, #7ee2a8);
  border-color: currentColor;
}

.chip-warn {
  color: var(--warn, #e8b74a);
  border-color: currentColor;
}

.patrol-panel {
  border-left: 1px solid var(--line-soft);
  padding: 14px 16px;
  overflow-y: auto;
  background: var(--bg-secondary, #14161a);
}

.patrol-panel h2 {
  font-size: 14px;
  margin: 0 0 10px;
}

.patrol-panel h3 {
  font-size: 12px;
  margin: 16px 0 6px;
  color: var(--text-secondary);
  display: flex;
  align-items: center;
  gap: 8px;
}

.tag {
  font-size: 10px;
  border: 1px dashed var(--line-soft);
  color: var(--text-muted);
  border-radius: 2px;
  padding: 0 4px;
}

.field {
  margin-bottom: 10px;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.field label {
  font-size: 11px;
  color: var(--text-muted);
}

select,
input {
  background: var(--bg-primary, #0f1114);
  border: 1px solid var(--line-soft);
  color: var(--text-primary);
  border-radius: 2px;
  padding: 4px 6px;
  font-size: 12px;
}

.seg {
  display: flex;
  gap: 0;
}

.seg button {
  flex: 1;
  background: transparent;
  border: 1px solid var(--line-soft);
  color: var(--text-secondary);
  font-size: 12px;
  padding: 4px 0;
  cursor: pointer;
}

.seg button + button {
  border-left: none;
}

.seg button.on {
  color: var(--text-primary);
  border-color: var(--accent, #7ee2a8);
  background: rgba(126, 226, 168, 0.08);
}

.seg button:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.actions {
  display: flex;
  gap: 8px;
  margin: 12px 0 4px;
}

.hint {
  font-size: 11px;
  color: var(--text-muted);
  margin: 4px 0 0;
}

/* 票 174:试跑档 no-go 标注/离线档用途指引警示色 */
.preset-warn {
  color: var(--warn, #e8b74a);
}

.err {
  color: var(--danger, #d97474);
  font-size: 12px;
  margin: 6px 0;
}

.tele {
  display: grid;
  grid-template-columns: 1fr auto;
  gap: 2px 10px;
  font-size: 12px;
  margin: 0;
}

.tele dt {
  color: var(--text-muted);
}

.tele dd {
  margin: 0;
  font-variant-numeric: tabular-nums;
  text-align: right;
}

.map-canvas {
  width: 100%;
  height: auto;
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  background: #14171c;
  image-rendering: pixelated;
}

/* —— 票 173:点云三维地形图面板 —— */
.cam-panel {
  position: absolute;
  /* 票 186 用户点名遮挡修复:地形面板(x12 宽 280)右侧平行列,不再与其展开高度/hint 长度耦合 */
  left: 304px;
  top: 132px;
  width: 264px;
  background: rgba(10, 14, 18, 0.86);
  border: 1px solid rgba(255, 255, 255, 0.14);
  border-radius: 10px;
  padding: 8px;
  z-index: 24;
  pointer-events: auto;
}
.cam-head {
  display: flex;
  align-items: center;
  gap: 6px;
  margin-bottom: 6px;
}
.cam-title {
  font-size: 12px;
  font-weight: 600;
  color: #d8e2ea;
}
.cam-t {
  font-size: 10px;
  color: #7d8b96;
  margin-left: auto;
}
.cam-body {
  position: relative;
  width: 100%;
  border-radius: 6px;
  overflow: hidden;
  background: #000;
}
.cam-img {
  display: block;
  width: 100%;
  height: 100%;
}
.cam-box {
  position: absolute;
  border: 1.5px solid #ff4646;
  border-radius: 2px;
  box-shadow: 0 0 0 1px rgba(0, 0, 0, 0.5);
}
.cam-box-tag {
  position: absolute;
  left: 0;
  top: -14px;
  font-size: 9px;
  line-height: 13px;
  color: #ffd7d7;
  background: rgba(120, 10, 10, 0.85);
  padding: 0 4px;
  border-radius: 2px;
  white-space: nowrap;
}
.cam-none {
  position: absolute;
  left: 6px;
  bottom: 4px;
  font-size: 9px;
  color: rgba(255, 255, 255, 0.45);
}
.terrain-panel {
  position: absolute;
  width: 280px;
  background: rgba(13, 15, 18, 0.82);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  pointer-events: auto;
  z-index: 6;
  user-select: none;
}

.terrain-panel.collapsed {
  width: auto;
}

.terrain-head {
  display: flex;
  align-items: center;
  gap: 6px;
  padding: 4px 8px;
  cursor: move;
  touch-action: none;
}

.terrain-title {
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
}

.terrain-fold {
  margin-left: auto;
  background: transparent;
  border: none;
  color: var(--text-secondary);
  cursor: pointer;
  font-size: 12px;
  padding: 0 2px;
}

.terrain-body {
  padding: 0 8px 8px;
}

.terrain-canvas {
  display: block;
  width: 100%;
  height: auto;
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  background: #0a0a0a; /* 票 185 余量刀(调研19 一-5):纯黑强化对比(空格透底=扫描域轮廓) */
  image-rendering: pixelated;
}

.terrain-legend {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 4px;
  margin-top: 5px;
  font-size: 10px;
  color: var(--text-muted);
}

.lg-bar {
  flex: 1;
  height: 6px;
  border-radius: 1px;
  /* 票 185 余量刀(调研19 一-3):地形色带三停字面=terrainPanel.ts TERRAIN_RAMP 同源 */
  background: linear-gradient(90deg, #1f5f30, #86c97e, #e2d38f);
}

.lg-txt {
  font-variant-numeric: tabular-nums;
}

.lg-gap {
  width: 6px;
}

.terrain-stats {
  display: flex;
  flex-wrap: wrap;
  gap: 4px 10px;
  margin-top: 3px;
  font-size: 10px;
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}

.terrain-hint {
  margin: 4px 0 0;
  font-size: 10px;
}

.nav-card {
  padding: 8px;
  border: 1px solid rgba(56, 232, 255, 0.25);
  border-radius: 6px;
  background: rgba(18, 28, 36, 0.55);
}

.nav-refuse {
  padding: 6px 8px;
  border: 1px solid rgba(255, 110, 80, 0.45);
  border-radius: 5px;
  background: rgba(65, 22, 16, 0.45);
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.inline-chk {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 11px;
  color: var(--text-secondary);
}
</style>

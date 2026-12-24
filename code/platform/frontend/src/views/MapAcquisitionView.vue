<script setup lang="ts">
/**
 * 票 216 · 3D 建图采集（Map Acquisition,双模式拆分独立路由 /dog-mapping):
 * - 真链路:POST /api/mapping/start → 平台拉起 gateway_velocity(:8425,场景模式 +
 *   --lidar3d GPU 深度 4×90° 反投影雷达 + --profile b2_rl_sar + --cam)→ /ws/mapping 推流;
 * - 采集通道:①沿线巡游(route=dog_loop 航点任务,档案 pure_pursuit 跟随,0.6m/s 带内);
 *   ②遥操作自由巡游(teleop=free_roam 跨截断连续步进,Gamepad/键盘 cmd 20Hz keepalive,
 *   静默 500ms 回零双层看门狗);
 * - 实时呈现:50Hz 逐物理帧插值狗模型(票 214 同款)+ 3D 扫描帧高亮点 + 累积点云
 *   (b64 int16 cm,1Hz)+ 三态占据栅格(虚拟射线,2s)+ ego 取景;
 * - 先验地图:手动「保存当前地图」(assets/maps/<scene>/<map_id>/,pose_source=sim_truth
 *   强制) + 版本列表/删除;统计=体素点数/覆盖面积估算/时长/档位(票 215 定案 5,无自动判据);
 * - 诚实标注:常驻角标「仿真 3D 建图(已知位姿)· 非真 SLAM」+ 口径注记。
 */
import { onBeforeUnmount, onMounted, reactive, ref, computed, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type MappingSession, type PatrolSceneInfo, type PriorMapSummary } from '@/api/client'
import { createDogActor, type DogActor } from '@/three/dogActor'
import { addOutdoorGround, loadApronGlb, setupOutdoorSky } from '@/three/outdoorStage'
import { enuToThree } from '@/three/coverageLayer'
import { heightColor as pointColor } from '@/three/terrainPanel'
import { TeleopInput, type TeleopMapping } from '@/lib/gamepad'
import { useUiStore } from '@/stores/ui'
import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'

const ui = useUiStore()
const router = useRouter()

/* —— 会话状态 —— */
const session = reactive<MappingSession>({
  status: 'idle', scene: null, channel: null, port: 8425, policy: null,
  lidar3d: null, task_id: null, started_at: null, pid: null, state: null,
})
const starting = ref(false)
const stopping = ref(false)
const saving = ref(false)
const scenes = ref<PatrolSceneInfo[]>([])
const presets = ref<Record<string, Record<string, any>>>({})
const sceneSel = ref('hautefort')
const channelSel = ref<'route' | 'teleop'>('route')
const presetSel = ref('')
const presetKeys = computed(() => Object.keys(presets.value))
const curPreset = computed(() => presets.value[presetSel.value] ?? null)
const errorMsg = ref('')
const lastState = ref<Record<string, any> | null>(null)
const lidar3dSummary = ref<Record<string, any> | null>(null)
const cloudFull = ref(false)
const sceneInfo = computed(() => scenes.value.find(s => s.scene === sceneSel.value) ?? null)

/* —— 票 218（票 217 定案 5）：场景预置区域与 3D 点选出生点（北广场/正面广场分版本采图） —— */
const spawnPresets = computed(() => sceneInfo.value?.spawn_presets ?? [])
const routePresetSel = ref<string | null>(null)
const spawnPickMode = ref(false)
const spawnPick = ref<[number, number, number] | null>(null)
const spawnLabel = computed(() => {
  if (routePresetSel.value) {
    const hit = spawnPresets.value.find(p => p.id === routePresetSel.value)
    if (hit) return hit.label
  }
  if (spawnPick.value) return `自选 (${spawnPick.value[0].toFixed(1)}, ${spawnPick.value[1].toFixed(1)})`
  const s = sceneInfo.value?.spawn_enu
  return s ? `缺省 (${Number(s[0]).toFixed(1)}, ${Number(s[1]).toFixed(1)})` : '缺省'
})

/* —— 先验地图面板 —— */
const maps = ref<PriorMapSummary[]>([])
const lastSaved = ref<{ map_id: string; n_points: number; voxel: number } | null>(null)

async function refreshMaps(): Promise<void> {
  try {
    maps.value = (await api.listMaps(sceneSel.value)).maps
  } catch {
    maps.value = []
  }
}

async function saveMap(): Promise<void> {
  if (saving.value) return
  saving.value = true
  errorMsg.value = ''
  try {
    const r = await api.mappingSaveMap({})
    lastSaved.value = { map_id: r.map_id, n_points: r.n_points, voxel: r.voxel }
    ui.push('ok', `先验地图已保存 ${r.map_id}(${r.n_points.toLocaleString()} 点)`)
    void refreshMaps()
  } catch (e: any) {
    errorMsg.value = `保存失败: ${e?.message ?? e}`
  } finally {
    saving.value = false
  }
}

async function deleteMap(m: PriorMapSummary): Promise<void> {
  try {
    await api.deleteMap(m.scene, m.map_id)
    void refreshMaps()
  } catch (e: any) {
    ui.push('err', `删除失败: ${e?.message ?? e}`)
  }
}

/* —— 累积统计展示(票 215 定案 5:体素点数/覆盖面积估算/时长/档位;无自动完成判据) —— */
const accumStats = computed(() => {
  const s = lidar3dSummary.value
  const vox = Number(curPreset.value?.voxel ?? s?.params?.voxel ?? 0.15)
  const n = Number(s?.cloud_n ?? 0)
  return {
    n,
    full: cloudFull.value,
    maxPoints: Number(s?.params?.max_points ?? 0),
    coverageM2: Math.round(n * vox * vox),
    durationS: lastState.value?.t ?? 0,
    tier: presetSel.value || '—',
    scans: Number(s?.n_scans ?? 0),
    scanMs: s?.scan_ms_mean,
  }
})

/* —— WS /ws/mapping —— */
let ws: WebSocket | null = null
const wsOpen = ref(false)
let pingTimer = 0

function wsUrl(): string {
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws/mapping`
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
        posePush(msg.frame)
        trailTick++
        if (trailTick % 10 === 0) pushTrail(msg.frame)
      } else if (msg.type === 'state') {
        lastState.value = msg.state
        if (msg.state?.lidar3d) lidar3dSummary.value = msg.state.lidar3d
        if (poseCur == null) posePush(msg.state)
      } else if (msg.type === 'session') {
        Object.assign(session, msg)
      } else if (msg.type === 'scan3d') {
        applyScan3dFrame(msg.frame)
      } else if (msg.type === 'cloud3d') {
        applyCloud3dFrame(msg)
      } else if (msg.type === 'map3d') {
        applyMap3dFrame(msg)
      } else if (msg.type === 'cam') {
        camFrame.value = msg
      } else if (msg.type === 'fsm') {
        if (msg.ok === false) ui.push('err', String(msg.reason ?? 'FSM 指令未生效'))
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

/** 票 124 同款:步态 FSM 急停/显式恢复(e_stop 输出恒零,恢复需显式 resume)。 */
function sendFsm(action: 'estop' | 'resume'): void {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ type: action }))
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
let dogPlaced = false

/* 票 214 决策⑤同款:50Hz 推送 × 60fps 渲染的帧间插值缓冲(位置 lerp+姿态 Nlerp+关节 lerp) */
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
  if (poseCur && f.recv - poseCur.recv < 1) return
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
    _qa0.set(posePrev.quat[1], posePrev.quat[2], posePrev.quat[3], posePrev.quat[0])
    _qa1.set(poseCur.quat[1], poseCur.quat[2], poseCur.quat[3], poseCur.quat[0])
    if (_qa0.dot(_qa1) < 0) _qa1.set(-_qa1.x, -_qa1.y, -_qa1.z, -_qa1.w)
    _qmix.set(
      (1 - a) * _qa0.x + a * _qa1.x,
      (1 - a) * _qa0.y + a * _qa1.y,
      (1 - a) * _qa0.z + a * _qa1.z,
      (1 - a) * _qa0.w + a * _qa1.w,
    ).normalize()
    quat = [_qmix.w, _qmix.x, _qmix.y, _qmix.z]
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
  dogPlaced = true
  actor.setJoints(joints)
  actor.setContacts(poseCur.contacts)
}

/* 轨迹面包屑(建图足迹;10Hz 采样,轻量折线) */
let trailPts: THREE.Vector3[] = []
let trailLine: THREE.Line | null = null
function pushTrail(s: Record<string, any> | null): void {
  if (!s || typeof s.x !== 'number' || typeof s.y !== 'number' || !scene3) return
  const v = enuToThree(s.x, s.y, Math.max(s.z - 0.35, 0.05), new THREE.Vector3())
  const last = trailPts[trailPts.length - 1]
  if (last && last.distanceToSquared(v) < 0.0025) return
  if (trailPts.length >= 4000) trailPts.splice(0, 200)
  trailPts.push(v)
  const g = new THREE.BufferGeometry().setFromPoints(trailPts)
  if (trailLine) {
    trailLine.geometry.dispose()
    trailLine.geometry = g
  } else {
    trailLine = new THREE.Line(g, new THREE.LineBasicMaterial({
      color: 0xe8b74a, transparent: true, opacity: 0.8, depthWrite: false,
    }))
    trailLine.frustumCulled = false
    scene3.add(trailLine)
  }
}

/* —— 点云层:累积(1Hz cloud3d)+ 实时扫描高亮(scan3d 帧)—— */
/* 容量=250k 上限+余量(网关 max_points 硬护栏;精细档 0.10m 全场景可达上限) */
const CLOUD_CAP = 260000
const HOT_CAP = 49152 // 单帧上限(精细档 4×128×86=44k 像素)
let cloudPts: THREE.Points | null = null
let cloudPos: Float32Array | null = null
let cloudCol: Float32Array | null = null
let hotPts: THREE.Points | null = null
let hotPos: Float32Array | null = null

function buildPointClouds(): void {
  if (!scene3) return
  cloudPos = new Float32Array(CLOUD_CAP * 3)
  cloudCol = new Float32Array(CLOUD_CAP * 3)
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
}

function decodeCmB64(b64: string, n: number, cap: number, dst: Float32Array): number {
  /** b64 int16 cm → Float32 three 坐标(ENU z-up → three y-up),返回写入点数。 */
  const bin = atob(b64 ?? '')
  const cnt = Math.min(n, cap)
  const bytes = new Uint8Array(bin.length)
  for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i)
  const i16 = new Int16Array(bytes.buffer, bytes.byteOffset, Math.floor(bytes.byteLength / 2))
  for (let i = 0; i < cnt; i++) {
    const ex = i16[i * 3] / 100
    const ey = i16[i * 3 + 1] / 100
    const ez = i16[i * 3 + 2] / 100
    dst[i * 3] = ex
    dst[i * 3 + 1] = ez
    dst[i * 3 + 2] = -ey
  }
  return cnt
}

const _c: [number, number, number] = [0, 0, 0]
function applyCloud3dFrame(msg: any): void {
  if (!cloudPos || !cloudCol || !cloudPts) return
  const n = msg.n ?? 0
  cloudFull.value = !!msg.full
  if (n <= 0) {
    cloudPts.geometry.setDrawRange(0, 0)
    return
  }
  const cnt = decodeCmB64(msg.points_b64, n, CLOUD_CAP, cloudPos)
  for (let i = 0; i < cnt; i++) {
    pointColor(cloudPos[i * 3 + 1], _c) // three y=ENU z(高程配色 118 口径单源)
    cloudCol[i * 3] = _c[0]
    cloudCol[i * 3 + 1] = _c[1]
    cloudCol[i * 3 + 2] = _c[2]
  }
  ;(cloudPts.geometry.getAttribute('position') as THREE.BufferAttribute).needsUpdate = true
  ;(cloudPts.geometry.getAttribute('color') as THREE.BufferAttribute).needsUpdate = true
  cloudPts.geometry.setDrawRange(0, cnt)
}

function applyScan3dFrame(frame: any): void {
  if (!hotPos || !hotPts || !frame) return
  const cnt = decodeCmB64(frame.points_b64, frame.n_hits ?? 0, HOT_CAP, hotPos)
  const attr = hotPts.geometry.getAttribute('position') as THREE.BufferAttribute
  attr.needsUpdate = true
  hotPts.geometry.setDrawRange(0, cnt)
}

/* —— 三态栅格小画布(虚拟射线喂入;已知位姿建图) —— */
const mapCanvas = ref<HTMLCanvasElement | null>(null)
let mapMeta: { res: number; x0: number; y0: number; nx: number; ny: number } | null = null
function applyMap3dFrame(msg: any): void {
  const nx = msg.nx
  const ny = msg.ny
  if (!nx || !ny) return
  mapMeta = { res: msg.res, x0: msg.x0, y0: msg.y0, nx, ny }
  const bin = atob(msg.cells_b64 ?? '')
  if (bin.length < nx * ny) return
  const cv = mapCanvas.value
  if (!cv) return
  const off = document.createElement('canvas')
  off.width = nx
  off.height = ny
  const octx = off.getContext('2d')
  if (!octx) return
  const img = octx.createImageData(nx, ny)
  for (let i = 0; i < nx * ny; i++) {
    const v = bin.charCodeAt(i)
    const o = i * 4
    if (v === 2) {
      img.data[o] = 0x7e; img.data[o + 1] = 0xe2; img.data[o + 2] = 0xa8
    } else if (v === 1) {
      img.data[o] = 0x4a; img.data[o + 1] = 0x54; img.data[o + 2] = 0x62
    } else {
      img.data[o] = 0x14; img.data[o + 1] = 0x17; img.data[o + 2] = 0x1c
    }
    img.data[o + 3] = 255
  }
  octx.putImageData(img, 0, 0)
  const ctx = cv.getContext('2d')
  if (!ctx) return
  ctx.imageSmoothingEnabled = false
  ctx.clearRect(0, 0, cv.width, cv.height)
  ctx.drawImage(off, 0, 0, cv.width, cv.height)
  if (poseCur) { // 狗位姿标记(ENU→格坐标,画布 y 与 ENU y 同向)
    const fx = ((poseCur.x - mapMeta.x0) / mapMeta.res) / nx
    const fy = ((poseCur.y - mapMeta.y0) / mapMeta.res) / ny
    ctx.fillStyle = '#e8b74a'
    ctx.beginPath()
    ctx.arc(fx * cv.width, fy * cv.height, 4, 0, Math.PI * 2)
    ctx.fill()
  }
}

/* —— ego 取景(网关 2Hz;建图现场上下文) —— */
const camFrame = ref<Record<string, any> | null>(null)

/* —— 相机:跟狗+拖拽环绕+滚轮缩放(同巡检页口径) —— */
const camOrbit = reactive({ az: Math.PI * 0.75, el: 0.5, dist: 16 })
let dragging = false
let dragDist = 0
let lastPx = 0
let lastPy = 0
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

/* —— 票 218：建图页 3D 出生点拾取与标记 —— */
const raycaster = new THREE.Raycaster()
const pickNdc = new THREE.Vector2()
const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0)
let spawnMarker: THREE.Group | null = null

function ensureSpawnMarker(): void {
  if (!scene3 || spawnMarker) return
  spawnMarker = new THREE.Group()
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.55, 0.75, 36),
    new THREE.MeshBasicMaterial({ color: 0xe8b74a, side: THREE.DoubleSide, transparent: true, opacity: 0.9, depthWrite: false }),
  )
  ring.rotation.x = -Math.PI / 2
  const dot = new THREE.Mesh(
    new THREE.CircleGeometry(0.14, 24),
    new THREE.MeshBasicMaterial({ color: 0xe8b74a, side: THREE.DoubleSide, depthWrite: false }),
  )
  dot.rotation.x = -Math.PI / 2
  dot.position.y = 0.01
  spawnMarker.add(ring, dot)
  spawnMarker.visible = false
  scene3.add(spawnMarker)
}

function updateSpawnMarker(enu: [number, number, number] | null): void {
  ensureSpawnMarker()
  if (!spawnMarker) return
  spawnMarker.visible = !!enu
  if (!enu) return
  let gy = 0.05
  if (sceneGlb) {
    const pr = new THREE.Raycaster(new THREE.Vector3(enu[0], 60, -enu[1]), new THREE.Vector3(0, -1, 0))
    const hits = pr.intersectObject(sceneGlb, true)
    if (hits.length) gy = hits[0].point.y
  }
  spawnMarker.position.set(enu[0], gy + 0.04, -enu[1])
}

function selectSpawnPreset(presetId: string): void {
  const hit = spawnPresets.value.find(p => p.id === presetId)
  if (!hit) return
  routePresetSel.value = hit.id
  spawnPick.value = [hit.spawn_enu[0], hit.spawn_enu[1], hit.spawn_enu[2] ?? 0]
  spawnPickMode.value = false
  updateSpawnMarker(spawnPick.value)
}

function resetSpawnPick(): void {
  routePresetSel.value = null
  spawnPick.value = null
  spawnPickMode.value = false
  updateSpawnMarker(null)
}

function onStageClick(e: PointerEvent): void {
  if (!spawnPickMode.value || dragDist > 6 || !renderer || !camera) return
  const rect = renderer.domElement.getBoundingClientRect()
  pickNdc.set(
    ((e.clientX - rect.left) / rect.width) * 2 - 1,
    -((e.clientY - rect.top) / rect.height) * 2 + 1,
  )
  raycaster.setFromCamera(pickNdc, camera)
  let pt: [number, number] | null = null
  if (sceneGlb) {
    const hits = raycaster.intersectObject(sceneGlb, true)
    if (hits.length) pt = [hits[0].point.x, -hits[0].point.z]
  }
  if (!pt) {
    const hit = new THREE.Vector3()
    if (raycaster.ray.intersectPlane(groundPlane, hit)) pt = [hit.x, -hit.z]
  }
  if (!pt) return
  const sx = Math.round(pt[0] * 10) / 10
  const sy = Math.round(pt[1] * 10) / 10
  routePresetSel.value = null
  spawnPick.value = [sx, sy, 0]
  updateSpawnMarker(spawnPick.value)
}

const _v = new THREE.Vector3()
const _look = new THREE.Vector3()
function renderLoop(now: number): void {
  raf = requestAnimationFrame(renderLoop)
  if (!renderer || !scene3 || !camera || !actor) return
  const dt = Math.min(0.1, (now - lastFrameT) / 1000)
  lastFrameT = now
  const st = input.read() // 输入源轮询(gamepad/keyboard 检出;HUD chips 数据源)
  inputSource.value = st.source
  if (poseCur) applyDogPose(now)
  actor.updateWorld()
  const p = actor.position()
  _look.set(p.x, Math.max(p.y, 0.4) + 0.3, p.z)
  actor.root().visible = dogPlaced
  camera.position.lerp(
    _v.set(
      _look.x + camOrbit.dist * Math.cos(camOrbit.el) * Math.cos(camOrbit.az),
      _look.y + camOrbit.dist * Math.sin(camOrbit.el),
      _look.z + camOrbit.dist * Math.cos(camOrbit.el) * Math.sin(camOrbit.az),
    ),
    1 - Math.pow(0.001, dt),
  )
  camera.lookAt(_look)
  renderer.render(scene3, camera)
}

/* —— 场景 GLB 换装(巡检页同口径:去重预取+RotX(-90°)) —— */
let glbLoadedUrl: string | null = null
async function loadSceneGlb(url: string): Promise<void> {
  if (!scene3 || glbLoadedUrl === url) return
  try {
    const gltf = await new GLTFLoader().loadAsync(url)
    if (glbLoadedUrl === url) return // 并发去重(预取+watch 竞态)
    if (sceneGlb) scene3.remove(sceneGlb)
    sceneGlb = gltf.scene
    sceneGlb.rotation.x = -Math.PI / 2
    scene3.add(sceneGlb)
    glbLoadedUrl = url
  } catch {
    /* 场景资产缺席静默(网格舞台兜底) */
  }
}

/* —— 遥操作输入(Gamepad/键盘兜底;与 DogTeleopView 同源 lib) —— */
const input = new TeleopInput()
const mapping = ref<TeleopMapping>('fps')
const inputSource = ref<'gamepad' | 'keyboard' | 'none'>('none')
let cmdTimer = 0

function startCmdKeepalive(): void {
  window.clearInterval(cmdTimer)
  cmdTimer = window.setInterval(() => {
    if (ws && ws.readyState === WebSocket.OPEN && session.status === 'running'
        && session.channel === 'teleop') {
      const c = input.currentCmd()
      ws.send(JSON.stringify({ type: 'cmd', vx: c.vx, vy: c.vy, wyaw: c.wyaw }))
    }
  }, 50)
}

function setMapping(m: TeleopMapping): void {
  mapping.value = m
  input.mapping = m
}

/* —— 会话控制 —— */
function resetSessionVisuals(): void {
  lastState.value = null
  posePrev = null
  poseCur = null
  trailTick = 0
  dogPlaced = false
  cloudFull.value = false
  lidar3dSummary.value = null
  camFrame.value = null
  mapMeta = null
  trailPts = []
  if (trailLine && scene3) {
    scene3.remove(trailLine)
    trailLine.geometry.dispose()
    trailLine = null
  }
  if (cloudPts) cloudPts.geometry.setDrawRange(0, 0)
  if (hotPts) hotPts.geometry.setDrawRange(0, 0)
  const mctx = mapCanvas.value?.getContext('2d')
  if (mctx && mapCanvas.value) mctx.clearRect(0, 0, mapCanvas.value.width, mapCanvas.value.height)
  lastSaved.value = null
}

async function startSession(): Promise<void> {
  if (starting.value) return
  starting.value = true
  errorMsg.value = ''
  try {
    await loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${sceneSel.value}.glb`)
    const info = await api.mappingStart({
      scene: sceneSel.value,
      channel: channelSel.value,
      lidar3d: curPreset.value ?? null,
      spawn_enu: spawnPick.value,
      route_preset: routePresetSel.value,
    })
    resetSessionVisuals()
    spawnPickMode.value = false
    Object.assign(session, info)
    if (!wsOpen.value) connectWs()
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
    Object.assign(session, await api.mappingStop())
    void refreshMaps() // 保存过的先验地图在停会话后仍可列(资产在盘)
  } catch (e: any) {
    errorMsg.value = `停止失败: ${e?.message ?? e}`
  } finally {
    stopping.value = false
  }
}

const nav = computed(() => lastState.value?.nav ?? null)

/* —— 生命周期 —— */
watch(sceneSel, (s) => {
  resetSpawnPick()
  resetSessionVisuals()
  void loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${s}.glb`)
  void refreshMaps()
})

onMounted(async () => {
  try {
    const info = await api.mappingScenes()
    scenes.value = info.scenes
    presets.value = info.lidar3d_presets
    presetSel.value = Object.keys(info.lidar3d_presets)[0] ?? ''
    const st = await api.mappingStatus()
    Object.assign(session, st)
    if (st.status === 'running') {
      sceneSel.value = st.scene ?? sceneSel.value
      channelSel.value = (st.channel as any) ?? channelSel.value
      const glb = info.scenes.find(s => s.scene === st.scene)?.glb
      if (glb) void loadSceneGlb(glb)
      connectWs()
    }
  } catch {
    /* 后端不可达:保持 idle */
  }
  buildStage()
  void refreshMaps()
  input.mapping = mapping.value
  input.start()
  startCmdKeepalive()
  lastFrameT = performance.now()
  raf = requestAnimationFrame(renderLoop)
  // 场景 glb 挂载即预取(巡检页同口径:开始建图不等 66~135MB 首次解析);apron 同步预取
  void loadSceneGlb(sceneInfo.value?.glb ?? `/assets/replica/${sceneSel.value}.glb`)
  void loadApronGlb(scene3!, `/assets/replica/${sceneSel.value}_apron.glb`)
  ;(window as any).__p216 = {
    session: () => ({ ...session }),
    ws: () => wsOpen.value,
    state: () => lastState.value,
    lidar3d: () => lidar3dSummary.value,
    maps: () => maps.value.map(m => ({ ...m })),
    accum: () => ({ ...accumStats.value }),
    input: () => inputSource.value,
    setMapping,
    spawn: () => ({ preset: routePresetSel.value, enu: spawnPick.value }),
    setSpawnPreset: selectSpawnPreset,
  }
})

function buildStage(): void {
  const el = stageEl.value
  const canvas = el?.querySelector('canvas')
  if (!el || !canvas) return
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio || 1))
  renderer.setSize(el.clientWidth, el.clientHeight, false)
  scene3 = new THREE.Scene()
  setupOutdoorSky(scene3)
  camera = new THREE.PerspectiveCamera(55, el.clientWidth / Math.max(el.clientHeight, 1), 0.1, 2500)
  scene3.add(new THREE.HemisphereLight(0xdfe6ee, 0x2c313a, 1.35))
  addOutdoorGround(scene3, 90, renderer.capabilities.getMaxAnisotropy())
  actor = createDogActor(scene3, 'b2')
  actor.setTier('L3')
  buildPointClouds()
}

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  window.clearInterval(cmdTimer)
  disconnectWs()
  input.stop()
  actor?.dispose()
  actor = null
  renderer?.dispose()
})

function onKey(e: KeyboardEvent): void {
  if (e.code === 'Escape' && session.status === 'running') void stopSession()
}
window.addEventListener('keydown', onKey)
onBeforeUnmount(() => window.removeEventListener('keydown', onKey))
</script>

<template>
  <div class="mapping-view">
    <div
      ref="stageEl"
      class="mapping-stage"
      @pointerdown="onDragStart"
      @pointermove="onDragMove"
      @pointerup="onDragEnd"
      @pointerleave="onDragEnd"
      @wheel.prevent="onWheel"
      @click="onStageClick"
    >
      <canvas></canvas>

      <div v-if="spawnPickMode" class="hud" style="top: 10px; left: 50%; transform: translateX(-50%); background: rgba(20,24,32,.88); padding: 6px 12px; border-radius: 6px; border: 1px solid #e8b74a; color: #f5d88b;">
        点选模式：在 3D 场景地面点击设置采集出生点 · 再点「地图点选」退出
      </div>

      <!-- 左上:标题/返回/会话态 + 常驻诚实角标(票 215 定案 7) -->
      <div class="hud hud-tl">
        <div class="hud-row">
          <button class="btn btn-ghost" @click="router.push('/dog-replay')">← 返回回放</button>
          <button class="btn-mini" @click="router.push('/dog-patrol')">前往自主巡检</button>
          <strong>3D 建图采集</strong>
          <span class="chip" :class="session.status === 'running' ? 'chip-ok' : session.status === 'ended' ? 'chip-warn' : ''">
            会话 {{ session.status === 'running' ? '运行中' : session.status === 'ended' ? '已结束' : '未开启' }}
          </span>
          <span class="chip" :class="wsOpen ? 'chip-ok' : 'chip-warn'">WS {{ wsOpen ? '已连' : '未连' }}</span>
        </div>
        <div class="hud-row hud-sub">
          <span>场景 {{ session.scene ?? sceneSel }} · {{ session.channel === 'teleop' ? '遥操作巡游' : '沿线巡游' }}</span>
          <span v-if="nav && nav.waypoints">航点 {{ nav.wp_index }}/{{ nav.waypoints }}<template v-if="nav.laps"> · 圈 {{ nav.laps }}</template></span>
          <span v-if="lastState">t={{ lastState.t }}s</span>
          <span v-if="lastState?.result" class="chip chip-warn">终局: {{ lastState.result }}</span>
        </div>
        <!-- 常驻角标:诚实标注(仿真 3D 建图·非真 SLAM) -->
        <div class="hud-row">
          <span class="chip chip-badge">仿真 3D 建图（已知位姿）· 非真 SLAM</span>
          <span class="chip">pose_source = sim_truth</span>
        </div>
      </div>

      <!-- 右上:建图遥测 -->
      <div class="hud hud-tr" v-if="lastState">
        <div class="hud-mono">
          <div v-if="lastState.fsm" class="hud-row">
            <span class="chip" :class="lastState.fsm === 'walk' ? 'chip-ok' : lastState.fsm === 'e_stop' ? 'chip-warn' : ''">
              FSM {{ lastState.fsm }}
            </span>
            <button v-if="lastState.fsm !== 'e_stop'" class="btn" @click="sendFsm('estop')">急停</button>
            <button v-else class="btn btn-primary" @click="sendFsm('resume')">恢复</button>
          </div>
          <div>指令 vx {{ (lastState.cmd_vx ?? 0).toFixed(2) }} · wyaw {{ (lastState.cmd_wyaw ?? 0).toFixed(2) }}</div>
          <div>实际 vx {{ (lastState.vx ?? 0).toFixed(2) }} · wz {{ (lastState.wz ?? 0).toFixed(2) }}</div>
          <div>位置 x {{ (lastState.x ?? 0).toFixed(2) }} · y {{ (lastState.y ?? 0).toFixed(2) }}</div>
          <div>扫描 {{ accumStats.scans }} 帧 · 单帧均值 {{ accumStats.scanMs?.toFixed(1) ?? '—' }}ms</div>
        </div>
      </div>

      <!-- 左下:三态栅格小画布(虚拟射线·已知位姿建图) -->
      <div class="map-panel" @pointerdown.stop @click.stop @wheel.stop>
        <div class="panel-head">占据栅格 <span class="dim">已知位姿 · 非SLAM</span></div>
        <canvas ref="mapCanvas" width="220" height="220" class="map-cv"></canvas>
      </div>

      <!-- 右下:建图操作台(采集通道/区域出生点/档位/保存/先验地图版本) -->
      <div class="op-panel" @pointerdown.stop @click.stop @wheel.stop>
        <div class="op-row">
          <span class="dim">采集区域</span>
          <span class="op-note" style="flex:1; color:#d7e0eb;">{{ spawnLabel }}</span>
          <button class="btn-mini" :class="{ on: spawnPickMode }" :disabled="session.status === 'running'"
                  @click="spawnPickMode = !spawnPickMode">{{ spawnPickMode ? '点选中…' : '地图点选' }}</button>
          <button v-if="spawnPick || routePresetSel" class="btn-mini" :disabled="session.status === 'running'"
                  @click="resetSpawnPick">缺省</button>
        </div>
        <div class="op-row" v-if="spawnPresets.length" style="flex-wrap: wrap; gap: 4px;">
          <button v-for="pr in spawnPresets" :key="pr.id" class="btn-mini"
                  :class="{ on: routePresetSel === pr.id }"
                  :disabled="session.status === 'running'"
                  :title="`预置区域 ENU (${pr.spawn_enu[0]}, ${pr.spawn_enu[1]})`"
                  @click="selectSpawnPreset(pr.id)">{{ pr.label }}</button>
        </div>
        <div class="op-row">
          <span class="dim">采集通道</span>
          <button class="btn-mini" :class="{ on: channelSel === 'route' }" :disabled="session.status === 'running'"
                  title="dog_loop 航点沿线巡游自动采集(0.6m/s 带内低速)" @click="channelSel = 'route'">沿线巡游</button>
          <button class="btn-mini" :class="{ on: channelSel === 'teleop' }" :disabled="session.status === 'running'"
                  title="手柄/键盘自由巡游采集(跨截断连续步进)" @click="channelSel = 'teleop'">遥操作巡游</button>
        </div>
        <div class="op-row">
          <span class="dim">雷达档位</span>
          <select v-model="presetSel" class="sel" :disabled="session.status === 'running'">
            <option v-for="k in presetKeys" :key="k" :value="k">{{ k }}</option>
          </select>
        </div>
        <div class="op-row" v-if="curPreset">
          <span class="op-note">{{ curPreset.notice || `${curPreset.width}×${curPreset.height}×4 · ${curPreset.range_m}m · ${curPreset.rate_hz}Hz · 体素 ${curPreset.voxel}m` }}</span>
        </div>
        <div class="op-row" v-if="channelSel === 'teleop'">
          <span class="op-note">手柄(FPS 语义)或键盘 W/S·A/D·←/→ · 静默 0.5s 自动回零 · Esc 退出会话</span>
        </div>
        <div class="op-row accum" v-if="accumStats.n > 0">
          <span>累积 <b>{{ accumStats.n.toLocaleString() }}</b> 体素点
            <span v-if="accumStats.full" class="chip chip-warn">已达 250k 上限·请保存</span></span>
          <span class="dim">≈覆盖 {{ accumStats.coverageM2.toLocaleString() }} m² · {{ accumStats.durationS.toFixed(0) }}s · {{ accumStats.tier }}</span>
        </div>
        <div class="op-row">
          <button v-if="session.status !== 'running'" class="btn btn-primary" :disabled="starting" @click="startSession">
            {{ starting ? '开启中…(拉起网关+装载雷达)' : session.status === 'ended' ? '再开建图会话' : '开始建图' }}
          </button>
          <button v-else class="btn" :disabled="stopping" @click="stopSession">结束会话</button>
          <button class="btn" :disabled="saving || session.status !== 'running' || !accumStats.n"
                  title="保存当前累积点云为场景先验地图(手动,无自动判据)" @click="saveMap">
            {{ saving ? '保存中…' : '保存当前地图' }}
          </button>
          <span v-if="inputSource !== 'none' && channelSel === 'teleop'" class="chip chip-ok">
            {{ inputSource === 'gamepad' ? '手柄' : '键盘' }}
          </span>
        </div>
        <div v-if="errorMsg" class="op-err">{{ errorMsg }}</div>
        <div class="maps-list">
          <div class="panel-head">先验地图 <span class="dim">{{ sceneSel }} · {{ maps.length }} 版</span></div>
          <div v-if="lastSaved" class="map-item saved">
            ✓ {{ lastSaved.map_id }} · {{ lastSaved.n_points.toLocaleString() }} 点(刚保存)
          </div>
          <div v-for="m in maps" :key="m.map_id" class="map-item">
            <span class="map-id" :title="`扫描 ${m.n_scans ?? '—'} 帧 · ${m.created_at ?? ''} · ${m.pose_source ?? ''}`">
              {{ m.map_id }} · {{ (m.n_points ?? 0).toLocaleString() }} 点 · 体素 {{ m.voxel }}
            </span>
            <button class="btn-mini" @click="deleteMap(m)">删</button>
          </div>
          <div v-if="!maps.length && !lastSaved" class="dim op-note">暂无先验地图(建图后「保存当前地图」)</div>
        </div>
      </div>

      <!-- ego 取景浮窗(右上下方) -->
      <div class="cam-panel" v-show="camFrame">
        <div class="panel-head">狗视角 <span v-if="camFrame" class="dim">t={{ camFrame.t }}s</span></div>
        <img v-if="camFrame" class="cam-img" :src="'data:image/jpeg;base64,' + camFrame.b64" alt="狗视角取景" />
      </div>

      <!-- 未开会话时的引导 -->
      <div v-if="session.status === 'idle'" class="enter-overlay">
        <div class="enter-card">
          <h2>3D 建图采集</h2>
          <p>GPU 深度 4×90° 反投影 3D 雷达(标准档 4×96×64/20m 单帧 ~4ms)。开始前可在右下操作台选采集区域(预置北广场/正面广场各点或「地图点选」)与采集通道:沿线巡游(dog_loop 航点自动采集)或遥操作巡游(手柄/键盘自由巡游);缺省=北广场环线。</p>
          <p class="enter-tip">诚实标注:仿真 3D 建图(已知位姿)· 非真 SLAM · 保存的先验地图供自主巡检页叠加</p>
          <button class="btn btn-primary btn-lg" :disabled="starting" @click="startSession">
            {{ starting ? '开启中…' : '开始建图' }}
          </button>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.mapping-view {
  height: 100%;
  display: flex;
  flex-direction: column;
}
.mapping-stage {
  position: relative;
  flex: 1;
  overflow: hidden;
  touch-action: none;
}
.mapping-stage canvas {
  width: 100%;
  height: 100%;
  display: block;
}
.hud {
  position: absolute;
  z-index: 5;
  display: flex;
  flex-direction: column;
  gap: 6px;
  font-size: 12px;
  pointer-events: none;
}
.hud .btn,
.hud .sel,
.hud .btn-mini {
  pointer-events: auto;
}
/* .btn-mini 基础样式:此前本页未定义(scoped),按钮落浏览器默认白底;口径对齐巡检页,
   边框/文字用本页现役变量(--line-soft/--warn 全项目未定义),选中高亮沿用徽章金色 */
.btn-mini {
  background: transparent;
  border: 1px solid var(--border);
  color: var(--text-secondary);
  font-size: 11px;
  padding: 2px 8px;
  cursor: pointer;
  white-space: nowrap;
}
.btn-mini.on {
  color: #e8b74a;
  border-color: currentColor;
}
.btn-mini:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}
.hud-tl {
  top: 10px;
  left: 12px;
}
.hud-tr {
  top: 10px;
  right: 12px;
  align-items: flex-end;
}
.hud-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.hud-sub {
  color: var(--text-secondary);
}
.chip {
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 2px 10px;
  color: var(--text-secondary);
}
.chip-ok {
  color: var(--status-ok);
  border-color: var(--status-ok-border);
}
.chip-warn {
  color: var(--status-warn);
  border-color: var(--status-warn-border);
}
.chip-badge {
  color: #e8b74a;
  border-color: #e8b74a;
}
.hud-mono {
  font-family: var(--mono);
  font-variant-numeric: tabular-nums;
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 6px 10px;
  line-height: 1.7;
  text-align: right;
}
.dim {
  color: var(--text-secondary);
}
.map-panel {
  position: absolute;
  z-index: 5;
  bottom: 12px;
  left: 12px;
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 6px 8px;
  font-size: 12px;
}
.panel-head {
  margin-bottom: 4px;
  display: flex;
  gap: 6px;
  align-items: baseline;
}
.map-cv {
  width: 220px;
  height: 220px;
  image-rendering: pixelated;
  border: 1px solid var(--border);
}
.op-panel {
  position: absolute;
  z-index: 5;
  bottom: 12px;
  right: 12px;
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 8px 10px;
  font-size: 12px;
  display: flex;
  flex-direction: column;
  gap: 6px;
  max-width: 380px;
}
.op-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.op-row.accum {
  flex-direction: column;
  align-items: flex-start;
  gap: 2px;
}
.op-note {
  color: var(--text-secondary);
  line-height: 1.5;
}
.op-err {
  color: var(--status-warn);
}
.maps-list {
  border-top: 1px solid var(--border);
  padding-top: 6px;
  max-height: 150px;
  overflow-y: auto;
}
.map-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 2px 0;
}
.map-item.saved {
  color: var(--status-ok);
}
.map-id {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.cam-panel {
  position: absolute;
  z-index: 5;
  top: 120px;
  right: 12px;
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 6px 8px;
  font-size: 12px;
  width: 240px;
}
.cam-img {
  width: 100%;
  display: block;
}
.sel {
  background: var(--bg-panel);
  color: var(--text-primary);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 4px 8px;
  max-width: 240px;
}
.btn-ghost {
  background: transparent;
  border-color: var(--border);
  color: var(--text-secondary);
}
.btn-lg {
  font-size: 15px;
  padding: 8px 18px;
}
.enter-overlay {
  position: absolute;
  inset: 0;
  z-index: 3; /* 低于操作台/hud(z5):idle 引导不再挡采集区域选择(票 218 分台地面板) */
  display: flex;
  align-items: center;
  justify-content: center;
  background: rgba(8, 10, 13, 0.55);
  pointer-events: none; /* 遮罩不拦事件:idle 下「地图点选」舞台拾取与面板按钮均可点 */
}
.enter-card {
  background: var(--bg-inset);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 22px 28px;
  max-width: 480px;
  text-align: center;
  display: flex;
  flex-direction: column;
  gap: 10px;
  pointer-events: auto; /* 遮罩 none 后卡片自身保留点击(开始建图) */
}
.enter-card h2 {
  margin: 0;
  font-size: 18px;
}
.enter-card p {
  margin: 0;
  color: var(--text-secondary);
  font-size: 14px;
  line-height: 1.7;
}
.enter-tip {
  color: #e8b74a !important;
}
</style>

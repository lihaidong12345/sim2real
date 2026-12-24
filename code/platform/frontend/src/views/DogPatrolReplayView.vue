<script setup lang="ts">
/**
 * 票 206 件① · 巡检会话回放(dog-patrol 会话级,并列路由 /dog-patrol-replay)。
 * - 数据源=平台侧会话录制件(eval_out/patrol_sessions/,GET /api/patrol/sessions/*;
 *   录制器与 live 视图同源=网关 /api/v1/state、/api/v1/lidar/map 轮询读数,票 206
 *   执行记录「刀1」节;不新造协议);
 * - 回放 UI=时间轴运输条(播放/倍速/拖动/单帧步进——DogReplayView 先例形态复刻,
 *   既有页零触碰)+glb 场景内轨迹重演(狗 actor+航向四元数)+航点计划标注+
 *   航点到达事件 ticker;呈现位置=dog-patrol 并列页,不在训练回放页塞场景上下文;
 * - 件②图层(coverageLayer):coverage_walk.npz 可走栅格 + 176/177 管线点云,
 *   可开关/透明度可调,与场景 glb 同一 ENU 线性映射(对位口径见 coverageLayer)。
 * - 诚实口径:录制关节缺帧=归零站姿滑走(schema v1 如实注记);覆盖率=已知位姿
 *   建图口径(非 SLAM);点云产物=离线管线件(非本会话在线扫描,如实分列)。
 */
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type PatrolArriveEvent, type PatrolSessionReplay, type PatrolSessionSummary } from '@/api/client'
import { createDogActor, type DogActor } from '@/three/dogActor'
import { addOutdoorGround, loadApronGlb, setupOutdoorSky } from '@/three/outdoorStage'
import { buildCoverageLayer, buildScanCloudLayer, enuToThree, type CoverageLayer, type ScanCloudLayer } from '@/three/coverageLayer'
import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import Icon from '@/components/Icon.vue'

const router = useRouter()

/* —— 会话列表与详情 —— */
const sessions = ref<PatrolSessionSummary[]>([])
const selId = ref('')
const detail = ref<PatrolSessionReplay | null>(null)
const listLoading = ref(false)
const detailLoading = ref(false)
const loadErr = ref('')
const notesOpen = ref(true)

async function loadSessions(): Promise<void> {
  listLoading.value = true
  try {
    const r = await api.patrolSessions()
    sessions.value = r.sessions
    if (!selId.value && r.sessions.length) await selectSession(r.sessions[0].id)
  } catch (e: any) {
    loadErr.value = `会话列表加载失败: ${e?.message ?? e}`
  } finally {
    listLoading.value = false
  }
}

async function selectSession(id: string): Promise<void> {
  if (detailLoading.value) return
  detailLoading.value = true
  loadErr.value = ''
  try {
    const d = await api.patrolSession(id)
    selId.value = id
    detail.value = d
    resetTimeline()
    await rebuildSessionStage(d)
  } catch (e: any) {
    loadErr.value = `会话加载失败: ${e?.message ?? e}`
  } finally {
    detailLoading.value = false
  }
}

/* —— 时间轴/播放(DogReplayView 运输条先例形态:播放/倍速/拖动/单帧步进) —— */
const frame = ref(0)
const playing = ref(false)
const speed = ref(1)
const SPEEDS = [0.5, 1, 2, 4]
const samples = computed(() => detail.value?.samples ?? [])
const maxFrames = computed(() => Math.max(1, samples.value.length))
/** 帧时长=样本间隔中位数(录制 ~10Hz;不足两帧回退 0.1s)。 */
const dtFrame = computed(() => {
  const s = samples.value
  if (s.length < 3) return 0.1
  const ds: number[] = []
  for (let i = 1; i < s.length; i++) ds.push(s[i].t - s[i - 1].t)
  ds.sort((a, b) => a - b)
  const med = ds[Math.floor(ds.length / 2)]
  return med > 1e-3 ? med : 0.1
})
const curSample = computed(() => samples.value[Math.min(Math.floor(frame.value), samples.value.length - 1)] ?? null)
const tPlus = computed(() => `T+${(curSample.value?.t ?? 0).toFixed(1)}s`)
function seek(f: number): void {
  frame.value = Math.max(0, Math.min(maxFrames.value - 1, Math.round(f)))
}
function stepFrame(d: number): void {
  playing.value = false
  seek(frame.value + d)
}
function resetTimeline(): void {
  playing.value = false
  frame.value = 0
}

/* —— 航点到达事件(当前经过的事件指针;ticker 高亮) —— */
const events = computed<PatrolArriveEvent[]>(() => detail.value?.events ?? [])
const eventIdx = computed(() => {
  const t = curSample.value?.t ?? -1
  let n = 0
  for (const e of events.value) if (e.t <= t) n++
  return n
})
const nav = computed(() => {
  const s = curSample.value
  return s ? { wp: s.wp, laps: s.laps, wdist: s.wdist } : null
})

/* —— 覆盖率进度(coverage 快照时间线,取 ≤ 当前 t 最近样本) —— */
const covPct = computed(() => {
  const cov = detail.value?.coverage ?? []
  const t = curSample.value?.t ?? -1
  let v: number | null = null
  for (const c of cov) {
    if (c.t != null && c.t <= t && c.observed_frac != null) v = c.observed_frac
  }
  return v == null ? null : Math.round(v * 100)
})

/* —— 3D 舞台(场景 glb + 狗 + 轨迹/航点/事件层;ENU→three 与雷达页同帧) —— */
const stageEl = ref<HTMLElement | null>(null)
let renderer: THREE.WebGLRenderer | null = null
let scene3: THREE.Scene | null = null
let camera: THREE.PerspectiveCamera | null = null
let actor: DogActor | null = null
let raf = 0
let lastFrameT = 0
let sceneGlb: THREE.Object3D | null = null
let apronObj: THREE.Object3D | null = null
let followDog = true

const camOrbit = reactive({ az: Math.PI * 0.75, el: 0.5, dist: 24 })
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
  const dx = e.clientX - lastPx
  const dy = e.clientY - lastPy
  dragDist += Math.abs(dx) + Math.abs(dy)
  camOrbit.az -= dx * 0.006
  camOrbit.el = Math.max(0.05, Math.min(1.45, camOrbit.el + dy * 0.005))
  if (dragDist > 6) followDog = false // 拖拽视角=脱离跟随(与雷达页 free 语义同向)
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragEnd(): void {
  dragging = false
}
function onWheel(e: WheelEvent): void {
  camOrbit.dist = Math.max(2, Math.min(400, camOrbit.dist + e.deltaY * 0.05))
}
function focusDog(): void {
  followDog = true
}

function buildStage(): void {
  const el = stageEl.value
  const canvas = el?.querySelector('canvas')
  if (!el || !canvas || renderer) return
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
  actor.setTrailVisible(false) // 轨迹层自绘(seek 可逆;内置尾迹语义不适配回放拖动)
}

/* glb 装载(串行+最后意愿优先,DogPatrolView 同口径) */
let glbLoadedUrl: string | null = null
let glbWantedUrl: string | null = null
let glbChain: Promise<void> = Promise.resolve()
function loadSceneGlb(url: string): Promise<void> {
  glbWantedUrl = url
  glbChain = glbChain.then(async () => {
    if (!scene3) return
    const target = glbWantedUrl
    if (!target || target === glbLoadedUrl) return
    if (sceneGlb) {
      scene3.remove(sceneGlb)
      sceneGlb = null
      glbLoadedUrl = null
    }
    try {
      const gltf = await new GLTFLoader().loadAsync(target)
      if (glbWantedUrl !== target) return
      sceneGlb = gltf.scene
      sceneGlb.rotation.x = -Math.PI / 2 // ENU z-up 烘焙 → three Y-up(与雷达页同口径)
      scene3.add(sceneGlb)
      sceneGlb.updateMatrixWorld(true)
      glbLoadedUrl = target
      if (detail.value) {
        buildWaypointMarkers(detail.value)
        buildArrivalMarkers(detail.value)
      }
      applyLayers()
    } catch (e) {
      console.warn('[patrol-replay] 场景 glb 加载失败:', e)
      glbLoadedUrl = null
    }
  })
  return glbChain
}

async function loadSceneApron(sceneName: string): Promise<void> {
  if (!scene3) return
  const url = `/assets/replica/${sceneName}_ground.glb`
  if (apronObj) {
    scene3.remove(apronObj)
    apronObj = null
  }
  const obj = await loadApronGlb(scene3, url)
  apronObj = obj ?? null
  applyLayers()
}

/* —— 件②图层:coverage npz 栅格 + 管线点云(可开关/透明度可调) —— */
const gridLayer = ref<CoverageLayer | null>(null)
const cloudLayer = ref<ScanCloudLayer | null>(null)
const gridCells = ref(0)
const cloudPoints = ref(0)
const gridOpacity = ref(0.45)
const cloudOpacity = ref(0.9)
const gridNote = ref('')
const gridLoading = ref(false)
const cloudLoading = ref(false)

async function loadCoverageLayer(scene: string): Promise<void> {
  gridLoading.value = true
  gridNote.value = ''
  if (gridLayer.value && scene3) {
    scene3.remove(gridLayer.value.group)
    gridLayer.value.dispose()
    gridLayer.value = null
  }
  try {
    const g = await api.patrolCoverageGrid(scene)
    const layer = buildCoverageLayer(g)
    layer.setOpacity(gridOpacity.value)
    if (scene3) scene3.add(layer.group)
    gridLayer.value = layer
    gridCells.value = layer.cells
    gridNote.value = g.note ?? ''
  } catch {
    gridCells.value = 0 // 无 npz 场景:空层如实注记
    gridNote.value = '该场景无 coverage_walk.npz(可走栅格缺席)'
  } finally {
    gridLoading.value = false
    applyLayers()
  }
}

async function loadScanCloudLayer(scene: string): Promise<void> {
  cloudLoading.value = true
  if (cloudLayer.value && scene3) {
    scene3.remove(cloudLayer.value.group)
    cloudLayer.value.dispose()
    cloudLayer.value = null
  }
  cloudPoints.value = 0
  try {
    const layer = await buildScanCloudLayer(`/assets/replica/${scene}_cloud_voxel.ply`)
    layer.setOpacity(cloudOpacity.value)
    if (scene3) scene3.add(layer.group)
    cloudLayer.value = layer
    cloudPoints.value = layer.n
  } catch {
    cloudPoints.value = 0 // 无管线产物场景:空层如实注记
  } finally {
    cloudLoading.value = false
    applyLayers()
  }
}

/* —— 轨迹层:全轨弱线 + 已走强线(drawRange 到当前帧;seek 可逆) —— */
let trackAll: THREE.Line | null = null
let trackWalked: THREE.Line | null = null
const _v = new THREE.Vector3()

const _probeRay = new THREE.Raycaster()
function estimateGroundZ(x: number, y: number, s: PatrolSessionReplay): number {
  const targets = [sceneGlb, apronObj].filter((o): o is THREE.Object3D => !!o)
  if (targets.length) {
    _probeRay.set(new THREE.Vector3(x, 60, -y), new THREE.Vector3(0, -1, 0))
    const hits = _probeRay.intersectObjects(targets, true)
    if (hits.length) return hits[0].point.y
  }
  const pts = s.samples
  if (pts.length) {
    let bestD2 = Infinity
    let bestZ = 0
    for (const p of pts) {
      if (typeof p.z !== 'number') continue
      const dx = p.x - x
      const dy = p.y - y
      const d2 = dx * dx + dy * dy
      if (d2 < bestD2) {
        bestD2 = d2
        bestZ = p.z
      }
    }
    if (bestD2 < Infinity) return Math.max(0, bestZ - 0.38)
  }
  return 0
}

function rebuildTrackLines(s: PatrolSessionReplay): void {
  clearTrackLines()
  if (!scene3) return
  const pts = s.samples
  if (pts.length < 2) return
  const arr = new Float32Array(pts.length * 3)
  pts.forEach((p, i) => {
    const gz = typeof p.z === 'number' ? Math.max(0.05, p.z - 0.38) : 0.05
    enuToThree(p.x, p.y, gz, _v)
    arr[i * 3] = _v.x
    arr[i * 3 + 1] = _v.y
    arr[i * 3 + 2] = _v.z
  })
  const gAll = new THREE.BufferGeometry()
  gAll.setAttribute('position', new THREE.BufferAttribute(arr, 3))
  trackAll = new THREE.Line(gAll, new THREE.LineBasicMaterial({
    color: 0x9fe8ff, transparent: true, opacity: 0.28, depthWrite: false,
  }))
  trackAll.frustumCulled = false
  scene3.add(trackAll)
  const gWalked = new THREE.BufferGeometry()
  gWalked.setAttribute('position', new THREE.BufferAttribute(arr.slice(), 3))
  trackWalked = new THREE.Line(gWalked, new THREE.LineBasicMaterial({
    color: 0xe8b74a, transparent: true, opacity: 0.85, depthWrite: false,
  }))
  trackWalked.frustumCulled = false
  scene3.add(trackWalked)
  updateWalkedRange()
}

function clearTrackLines(): void {
  if (trackAll && scene3) {
    scene3.remove(trackAll)
    trackAll.geometry.dispose()
    trackAll = null
  }
  if (trackWalked && scene3) {
    scene3.remove(trackWalked)
    trackWalked.geometry.dispose()
    trackWalked = null
  }
}

function updateWalkedRange(): void {
  if (trackWalked) trackWalked.geometry.setDrawRange(0, Math.max(2, Math.floor(frame.value) + 1))
}

/* —— 航点计划层(计划航点环+序号标牌)与到达事件层(金环) —— */
let wpGroup: THREE.Group | null = null
let evGroup: THREE.Group | null = null

function makeLabelSprite(text: string, color: string): THREE.Sprite {
  const cv = document.createElement('canvas')
  cv.width = 64
  cv.height = 64
  const ctx = cv.getContext('2d')!
  ctx.fillStyle = color
  ctx.beginPath()
  ctx.arc(32, 32, 26, 0, Math.PI * 2)
  ctx.fill()
  ctx.fillStyle = '#0d0f12'
  ctx.font = 'bold 30px monospace'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(text, 32, 33)
  const tex = new THREE.CanvasTexture(cv)
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }))
  sp.scale.set(0.9, 0.9, 1)
  return sp
}

function buildWaypointMarkers(s: PatrolSessionReplay): void {
  if (wpGroup && scene3) {
    scene3.remove(wpGroup)
    wpGroup = null
  }
  if (!scene3) return
  wpGroup = new THREE.Group()
  wpGroup.name = 'waypoints-plan'
  const wps = s.meta.waypoints ?? []
  wps.forEach(([x, y], i) => {
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.45, 0.6, 32),
      new THREE.MeshBasicMaterial({ color: 0x5da9c9, side: THREE.DoubleSide, transparent: true, opacity: 0.8, depthWrite: false }),
    )
    ring.rotation.x = -Math.PI / 2
    const gz = estimateGroundZ(x, y, s)
    enuToThree(x, y, gz + 0.04, _v)
    ring.position.copy(_v)
    const pillar = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([_v.clone(), new THREE.Vector3(_v.x, _v.y + 1.4, _v.z)]),
      new THREE.LineBasicMaterial({ color: 0x5da9c9, transparent: true, opacity: 0.5 }),
    )
    const label = makeLabelSprite(String(i), '#5da9c9')
    label.position.set(_v.x, _v.y + 1.7, _v.z)
    wpGroup!.add(ring, pillar, label)
  })
  scene3.add(wpGroup)
}

function buildArrivalMarkers(s: PatrolSessionReplay): void {
  if (evGroup && scene3) {
    scene3.remove(evGroup)
    evGroup = null
  }
  if (!scene3) return
  evGroup = new THREE.Group()
  evGroup.name = 'arrivals'
  s.events.forEach((e) => {
    const ring = new THREE.Mesh(
      new THREE.RingGeometry(0.3, 0.5, 32),
      new THREE.MeshBasicMaterial({ color: 0xe8b74a, side: THREE.DoubleSide, transparent: true, opacity: 0.9, depthWrite: false }),
    )
    ring.rotation.x = -Math.PI / 2
    const gz = estimateGroundZ(e.x, e.y, s)
    enuToThree(e.x, e.y, gz + 0.06, _v)
    ring.position.copy(_v)
    const label = makeLabelSprite(String(e.wp), '#e8b74a')
    label.position.set(_v.x, _v.y + 0.8, _v.z)
    label.scale.set(0.6, 0.6, 1)
    evGroup!.add(ring, label)
  })
  scene3.add(evGroup)
}

/* —— 图层开关(缺省全开=零回退口径) —— */
type LayerKey = 'grid' | 'cloud' | 'trail' | 'waypoints' | 'arrivals' | 'glb' | 'apron'
const layers = reactive<Array<{ key: LayerKey; label: string; on: boolean }>>([
  { key: 'grid', label: '可走栅格', on: true },
  { key: 'cloud', label: '扫描点云(177)', on: true },
  { key: 'trail', label: '轨迹', on: true },
  { key: 'waypoints', label: '航点计划', on: true },
  { key: 'arrivals', label: '到达事件', on: true },
  { key: 'glb', label: '场景网格', on: true },
  { key: 'apron', label: '视觉地基', on: true },
])
function applyLayers(): void {
  const on = (k: LayerKey): boolean => layers.find((l) => l.key === k)?.on ?? true
  if (gridLayer.value) gridLayer.value.setVisible(on('grid'))
  if (cloudLayer.value) cloudLayer.value.setVisible(on('cloud'))
  if (trackAll) trackAll.visible = on('trail')
  if (trackWalked) trackWalked.visible = on('trail')
  if (wpGroup) wpGroup.visible = on('waypoints')
  if (evGroup) evGroup.visible = on('arrivals')
  if (sceneGlb) sceneGlb.visible = on('glb')
  if (apronObj) apronObj.visible = on('apron')
}
watch(layers, applyLayers, { deep: true })
watch(gridOpacity, (v) => gridLayer.value?.setOpacity(v))
watch(cloudOpacity, (v) => cloudLayer.value?.setOpacity(v))

/* —— 会话舞台重建(切会话=换 glb+轨迹+标注+图层) —— */
async function rebuildSessionStage(d: PatrolSessionReplay): Promise<void> {
  playing.value = false
  const scene = d.meta.scene
  rebuildTrackLines(d)
  buildWaypointMarkers(d)
  buildArrivalMarkers(d)
  void loadSceneGlb(`/assets/replica/${scene}.glb`)
  void loadSceneApron(scene)
  await Promise.all([loadCoverageLayer(scene), loadScanCloudLayer(scene)])
  applyLayers()
}

/* —— 渲染循环(狗位姿=当前帧样本;相机跟随) —— */
const _look = new THREE.Vector3()
const _want = new THREE.Vector3()
let fpsEma = 0
let fpsTickAt = 0
const fpsVal = ref(0)

function renderLoop(now: number): void {
  raf = requestAnimationFrame(renderLoop)
  if (!renderer || !scene3 || !camera || !actor) return
  const dt = Math.min(0.1, (now - lastFrameT) / 1000)
  lastFrameT = now
  if (dt > 0) fpsEma = fpsEma > 0 ? fpsEma * 0.92 + (1 / dt) * 0.08 : 1 / dt
  if (now - fpsTickAt > 500) {
    fpsTickAt = now
    fpsVal.value = Math.round(fpsEma)
  }
  if (playing.value) {
    const f = frame.value + (dt * speed.value) / dtFrame.value
    if (f >= maxFrames.value - 1) {
      frame.value = maxFrames.value - 1
      playing.value = false
    } else frame.value = f
  }
  updateWalkedRange()
  const s = curSample.value
  if (s) {
    actor.setBase(s.x, s.y, s.z > 0 ? s.z : 0.3, s.q && s.q.length >= 4 ? s.q : null)
    actor.setJoints(s.j ?? null)
  }
  actor.updateWorld()
  const p = actor.position()
  if (followDog) _look.set(p.x, Math.max(p.y, 0.4) + 0.3, p.z)
  _want.set(
    _look.x + camOrbit.dist * Math.cos(camOrbit.el) * Math.cos(camOrbit.az),
    _look.y + camOrbit.dist * Math.sin(camOrbit.el),
    _look.z + camOrbit.dist * Math.cos(camOrbit.el) * Math.sin(camOrbit.az),
  )
  camera.position.lerp(_want, 1 - Math.pow(0.001, dt))
  camera.lookAt(_look)
  renderer.render(scene3, camera)
}

/* —— 生命周期 —— */
onMounted(async () => {
  buildStage()
  lastFrameT = performance.now()
  raf = requestAnimationFrame(renderLoop)
  await loadSessions()
  ;(window as any).__p206 = {
    sessions: () => sessions.value.length,
    id: () => selId.value,
    frames: () => maxFrames.value,
    frame: () => Math.round(frame.value),
    playing: playing.value,
    speed: speed.value,
    seek,
    play: () => { playing.value = true },
    pause: () => { playing.value = false },
    setSpeed: (v: number) => { speed.value = v },
    glbLoaded: () => !!sceneGlb,
    grid: () => ({ cells: gridCells.value, visible: gridLayer.value?.group.visible ?? false,
                   opacity: gridOpacity.value, note: gridNote.value }),
    cloud: () => ({ n: cloudPoints.value, visible: cloudLayer.value?.group.visible ?? false,
                    opacity: cloudOpacity.value }),
    setLayer: (k: string, on: boolean) => {
      const l = layers.find((x) => x.key === k)
      if (l) l.on = on
      return layers.map((x) => ({ key: x.key, on: x.on }))
    },
    setOpacity: (k: string, v: number) => {
      if (k === 'grid') gridOpacity.value = v
      if (k === 'cloud') cloudOpacity.value = v
      return { grid: gridOpacity.value, cloud: cloudOpacity.value }
    },
    events: () => events.value.length,
    eventIdx: () => eventIdx.value,
    eventList: () => events.value.map((e) => ({ t: e.t, wp: e.wp, laps: e.laps, x: e.x, y: e.y })),
    covPct: () => covPct.value,
    /** 对位探针:当前帧样本 ENU → 狗 three 世界坐标(与栅格/gl 同一线性映射)。 */
    sampleEnu: () => (curSample.value ? { x: curSample.value.x, y: curSample.value.y, z: curSample.value.z } : null),
    dogWorld: () => (actor ? actor.position().toArray().map((v) => +v.toFixed(3)) : null),
    /** 件②对位交叉验证面:计划航点/spawn ENU(数据键交叉验证入口)。 */
    align: () => {
      if (!detail.value) return null
      const meta = detail.value.meta
      return {
        scene: meta.scene,
        spawnEnu: meta.spawn_enu,
        waypoints: meta.waypoints,
        dogWorldAtFrame: actor?.position().toArray().map((v) => +v.toFixed(3)) ?? null,
      }
    },
    fps: () => fpsVal.value,
    select: (id: string) => selectSession(id),
  }
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  clearTrackLines()
  if (wpGroup && scene3) scene3.remove(wpGroup)
  if (evGroup && scene3) scene3.remove(evGroup)
  wpGroup = null
  evGroup = null
  gridLayer.value?.dispose()
  cloudLayer.value?.dispose()
  actor?.dispose()
  actor = null
  renderer?.dispose()
})
</script>

<template>
  <div class="replay-view">
    <div
      ref="stageEl"
      class="replay-stage"
      @pointerdown="onDragStart"
      @pointermove="onDragMove"
      @pointerup="onDragEnd"
      @pointerleave="onDragEnd"
      @wheel.prevent="onWheel"
    >
      <canvas></canvas>

      <div class="hud hud-tl">
        <div class="hud-row">
          <button class="btn btn-ghost" @click="router.push('/dog-patrol')">← 返回巡检雷达</button>
          <button class="btn-mini" title="注视点回到狗位(拖拽视角后可一键回中)" @click="focusDog">回到狗</button>
          <strong>巡检会话回放</strong>
          <span v-if="detail" class="chip chip-ok">{{ detail.id }}</span>
          <span v-if="detail" class="chip">{{ detail.meta.scene }} · {{ detail.meta.mode }}</span>
          <span v-if="detail?.result" class="chip chip-warn">终局: {{ detail.result }}</span>
        </div>
        <div class="hud-row small">
          <span v-if="detail">策略 {{ detail.meta.policy ?? '—' }} · 计划航点 {{ detail.meta.waypoint_count }}
            · 时长 {{ (detail.duration_s ?? 0).toFixed(0) }}s · 样本 {{ samples.length }} · 事件 {{ events.length }}</span>
        </div>
      </div>

      <!-- 口径注记块(右上角可折叠;诚实口径集中呈现) -->
      <div class="notes-panel" :class="{ collapsed: !notesOpen }" @pointerdown.stop @click.stop @wheel.stop>
        <button class="notes-head" @click="notesOpen = !notesOpen">
          <span>口径注记</span>
          <span class="tag">如实</span>
          <span class="notes-fold">{{ notesOpen ? '▾' : '▸' }}</span>
        </button>
        <ul v-show="notesOpen" class="notes-body">
          <li>数据源=平台侧会话录制件(与实况 WS 同源轮询,票 206)</li>
          <li>轨迹=10Hz 位姿+航向四元数;关节缺帧=归零站姿(schema v1)</li>
          <li>可走栅格=coverage_walk.npz(177 契约);已知位姿建图口径</li>
          <li>扫描点云=176/177 离线管线产物(非本会话在线扫描)</li>
          <li>对位=ENU→three 同一线性映射(与 glb 烘焙同帧,零标定参数)</li>
        </ul>
      </div>

      <!-- 图层开关组(右下;缺省全开) -->
      <div class="layers-panel" @pointerdown.stop @click.stop @wheel.stop>
        <span class="layers-title">图层</span>
        <label v-for="l in layers" :key="l.key" class="layer-item">
          <input type="checkbox" v-model="l.on" />{{ l.label }}
        </label>
        <label class="layer-item op-item">
          栅格α<input type="range" min="0.05" max="1" step="0.05" v-model.number="gridOpacity" />
        </label>
        <label class="layer-item op-item">
          云α<input type="range" min="0.05" max="1" step="0.05" v-model.number="cloudOpacity" />
        </label>
      </div>

      <!-- 运输条(播放/倍速/拖动/单帧步进;DogReplayView 先例形态) -->
      <div class="transport" @pointerdown.stop @click.stop @wheel.stop>
        <button class="btn" title="单帧步进 -1" @click="stepFrame(-1)"><Icon name="step-back" /></button>
        <button class="btn btn-primary tp-play" :title="playing ? '暂停' : '播放'" @click="playing = !playing">
          <Icon :name="playing ? 'pause' : 'play'" />
        </button>
        <button class="btn" title="单帧步进 +1" @click="stepFrame(1)"><Icon name="step-forward" /></button>
        <div class="tp-speed">
          <button
            v-for="s in SPEEDS"
            :key="s"
            :class="{ active: speed === s }"
            @click="speed = s"
          >{{ s }}×</button>
        </div>
        <input class="tp-slider" type="range" min="0" :max="maxFrames - 1" step="1"
               :value="Math.round(frame)" @input="playing = false; seek(+($event.target as HTMLInputElement).value)" />
        <span class="tp-time">{{ tPlus }}</span>
        <span class="tp-meta">
          <template v-if="nav">航点 {{ nav.wp }}/{{ detail?.meta.waypoint_count ?? '—' }}<template v-if="nav.laps"> · 圈 {{ nav.laps }}</template></template>
          <template v-if="covPct != null"> · 覆盖 {{ covPct }}%</template>
          <template v-if="eventIdx > 0"> · 已到 {{ eventIdx }}/{{ events.length }}</template>
        </span>
      </div>
    </div>

    <aside class="replay-panel">
      <h2>会话列表</h2>
      <p v-if="loadErr" class="err">{{ loadErr }}</p>
      <p v-if="!sessions.length && !listLoading" class="hint">
        暂无会话录制件——在巡检雷达页发起一次巡检后回到本页回放(录制随会话自动落盘)。
      </p>
      <div class="session-list">
        <button
          v-for="s in sessions"
          :key="s.id"
          class="session-row"
          :class="{ on: s.id === selId }"
          @click="selectSession(s.id)"
        >
          <span class="s-id">{{ s.id }}</span>
          <span class="s-meta">{{ s.scene }} · {{ s.mode }} · {{ (s.duration_s ?? 0).toFixed(0) }}s</span>
          <span class="s-result" :class="{ warn: !!s.result && s.result !== 'nav_completed' }">
            {{ s.result ?? '录制中…' }} · {{ s.n_events }}事件
          </span>
        </button>
      </div>

      <template v-if="detail">
        <h3>航点到达事件</h3>
        <div class="event-ticker">
          <div
            v-for="(e, i) in events"
            :key="`${e.t}-${e.wp}-${i}`"
            class="event-row"
            :class="{ past: i < eventIdx, now: i === eventIdx - 1 }"
          >
            <span class="e-t">T+{{ e.t.toFixed(1) }}s</span>
            <span class="e-wp">航点 {{ e.wp }}</span>
            <span v-if="e.laps" class="e-laps">圈 {{ e.laps }}</span>
            <span class="e-pos">({{ e.x.toFixed(1) }}, {{ e.y.toFixed(1) }})</span>
          </div>
          <p v-if="!events.length" class="hint">无到达事件(会话未抵达任何航点)。</p>
        </div>

        <h3>覆盖率快照</h3>
        <dl class="tele">
          <dt>观测覆盖(当前)</dt>
          <dd>{{ covPct != null ? covPct + '%' : '—' }}</dd>
          <dt>终态覆盖</dt>
          <dd>{{ detail.final_map ? (detail.final_map.observed_frac * 100).toFixed(1) + '%' : '—' }}</dd>
          <dt>栅格(终图)</dt>
          <dd v-if="detail.final_map">{{ detail.final_map.free }} free / {{ detail.final_map.occupied }} occ</dd>
        </dl>

        <h3>件② 数据面</h3>
        <dl class="tele">
          <dt>可走栅格</dt>
          <dd>{{ gridCells }} 格</dd>
          <dt>管线点云</dt>
          <dd>{{ cloudPoints ? cloudPoints.toLocaleString() + ' 点' : '无产物' }}</dd>
        </dl>
        <p v-if="gridNote" class="hint">{{ gridNote }}</p>
        <p class="hint">栅格=场景 coverage_walk.npz(可走面);点云=t177 离线管线体素云(hautefort 域)。两层与场景 glb 同一 ENU 映射。</p>
      </template>
    </aside>
  </div>
</template>

<style scoped>
.replay-view {
  display: grid;
  grid-template-columns: 1fr 320px;
  height: 100%;
  min-height: 0;
}

.replay-stage {
  position: relative;
  min-width: 0;
  background: #0d0f12;
}

.replay-stage canvas {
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

.hud-row {
  display: flex;
  align-items: center;
  gap: 8px;
}

.hud-row.small {
  font-size: 12px;
  color: var(--text-secondary);
}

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

.layers-panel {
  position: absolute;
  right: 12px;
  bottom: 64px;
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

.layer-item input[type='checkbox'] {
  accent-color: var(--warn, #e8b74a);
}

.op-item input[type='range'] {
  width: 72px;
  accent-color: var(--warn, #e8b74a);
}

/* —— 运输条(底部整条;DogReplayView .transport 同形) —— */
.transport {
  position: absolute;
  left: 0;
  right: 0;
  bottom: 0;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 12px;
  background: rgba(13, 15, 18, 0.86);
  border-top: 1px solid var(--line-soft);
  pointer-events: auto;
  z-index: 30;
}

.tp-speed {
  display: flex;
  gap: 2px;
}

.tp-speed button {
  background: transparent;
  border: 1px solid var(--line-soft);
  color: var(--text-secondary);
  font-size: 11px;
  padding: 2px 8px;
  cursor: pointer;
  border-radius: 2px;
}

.tp-speed button.active {
  color: var(--warn, #e8b74a);
  border-color: var(--warn, #e8b74a);
}

.tp-slider {
  flex: 1;
  accent-color: var(--warn, #e8b74a);
}

.tp-time {
  font-family: var(--mono, monospace);
  font-size: 12px;
  color: var(--text-secondary);
  min-width: 72px;
}

.tp-meta {
  font-size: 11px;
  color: var(--text-muted);
  font-family: var(--mono, monospace);
}

/* —— 右栏 —— */
.replay-panel {
  overflow-y: auto;
  padding: 14px 16px;
  border-left: 1px solid var(--line-soft);
  min-height: 0;
}

.replay-panel h2 {
  font-size: 15px;
  margin: 0 0 8px;
}

.replay-panel h3 {
  font-size: 13px;
  margin: 14px 0 6px;
  color: var(--text-secondary);
}

.session-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 200px;
  overflow-y: auto;
}

.session-row {
  display: flex;
  flex-direction: column;
  align-items: flex-start;
  gap: 1px;
  text-align: left;
  background: transparent;
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  padding: 5px 8px;
  cursor: pointer;
  color: var(--text-primary);
}

.session-row.on {
  border-color: var(--warn, #e8b74a);
}

.s-id {
  font-size: 12px;
  font-family: var(--mono, monospace);
}

.s-meta {
  font-size: 11px;
  color: var(--text-secondary);
}

.s-result {
  font-size: 11px;
  color: var(--text-muted);
}

.s-result.warn {
  color: var(--warn, #e8b74a);
}

.event-ticker {
  display: flex;
  flex-direction: column;
  gap: 2px;
  max-height: 180px;
  overflow-y: auto;
}

.event-row {
  display: flex;
  gap: 8px;
  font-size: 11px;
  font-family: var(--mono, monospace);
  color: var(--text-muted);
  padding: 2px 6px;
  border-radius: 2px;
}

.event-row.past {
  color: var(--text-secondary);
}

.event-row.now {
  background: rgba(232, 183, 74, 0.14);
  color: var(--warn, #e8b74a);
}

.e-t {
  min-width: 70px;
}

.tele {
  display: grid;
  grid-template-columns: auto 1fr;
  gap: 2px 12px;
  font-size: 12px;
  margin: 0;
}

.tele dt {
  color: var(--text-muted);
}

.tele dd {
  margin: 0;
  font-family: var(--mono, monospace);
}

.err {
  color: var(--danger, #e05d5d);
  font-size: 12px;
}

.hint {
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.6;
}
</style>

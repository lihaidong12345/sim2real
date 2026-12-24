<script setup lang="ts">
/**
 * 票94 无人机手柄遥操作(全屏实况视图;82 react 定案全量折入):
 * - 真链路:Gamepad/键盘 → TeleopInput(platform=drone,死区/γ/低通) → WS /ws/control
 *   (20Hz keepalive,cmd 含 vz) → TeleopManager 机型分支 → DroneSession(TCP 14740)
 *   → mavsdk_io MANUAL 态(机体系 VelocityBodyYawspeed @20Hz 不断流);
 * - MANUAL 接管:仅 ENGAGED 空闲悬停可进(桥内钉住);退出=交还自动;
 * - 三相机(82 定案):追尾/FPV/环绕(拖拽+滚轮);拍照=机载云台语义 PNG(机体/围栏不入画);
 *   录制=内存轨迹(状态帧率)→导出 JSON;均浏览器本地(82 追加拍板);
 * - 安全兜底四件套:断连零速/超时回零(双层,外层复用 89)/软围栏(场景 meta)/一键退出;
 *   PX4 COM_OF_LOSS_T=1s→Position 第二道网(链路脚本钉扎)。
 * - SITL 冷起 1-2min:进入按钮显进度;一键复位不设(重起 SITL 代价大,退出重进即可)。
 */
import { computed, onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import Icon from '@/components/Icon.vue'
import { cssVar } from '@/lib/theme'
import { useRouter, useRoute } from 'vue-router'
import { api, type TeleopSession } from '@/api/client'
import { createRobotActor, type RobotActor } from '@/three/robotActor'
import { buildReplicaScene, type ReplicaScene } from '@/three/scenes/replica'
import { createDefectDecalLayer, type DefectDecalLayer } from '@/three/defectDecals'
import { createCollisionLayer, type CollisionLayer } from '@/three/collisionLayer'
import { viewpointFlyPose, viewpointsFromMeta, type SceneViewpoint } from '@/three/sceneViewpoints'
import {
  installOcclusionDirector,
  type DirectorStatus,
  type DirectorVariantKey,
  type OcclusionDirector,
} from '@/three/occlusionDirector'
import ProtoSwitcher from '@/components/ProtoSwitcher.vue'
import { sceneOptions } from '@/three/sceneOptions'
import { TeleopInput, type TeleopMapping } from '@/lib/gamepad'
import { isInputControl } from '@/lib/keyboard'
import { useUiStore } from '@/stores/ui'
import * as THREE from 'three'

const ui = useUiStore()
const router = useRouter()
const route = useRoute()

/* —— 会话状态 —— */
const session = reactive<TeleopSession>({ status: 'idle', robot: null, port: 14740, policy: null, started_at: null, pid: null })
const starting = ref(false)
const stopping = ref(false)
const mapping = ref<TeleopMapping>('fps')
const fsmMode = ref<string>('—') // 桥 FSM:HOLD/ENGAGE/ENGAGED/MANUAL/…(state 帧下发)
const manualBusy = ref(false)

/* —— 输入与 WS —— */
const input = new TeleopInput()
input.platform = 'drone'
let ws: WebSocket | null = null
let sendTimer = 0
const wsOpen = ref(false)
const lastState = ref<Record<string, any> | null>(null)
const fenceWarn = ref(false)
const zCeilWarn = ref(false)
// 票97:定向围栏提示——axes=[n_min南,n_max北,e_min西,e_max东]命中轴 → 「到X边界,向Y推杆可回」
const fenceHint = computed<string>(() => {
  const axes: boolean[] = (lastState.value?.fence_hit_axes as boolean[] | undefined) ?? []
  const names: Array<[string, boolean]> = [
    ['南边界,向北推杆可回', axes[0] === true],
    ['北边界,向南推杆可回', axes[1] === true],
    ['西边界,向东推杆可回', axes[2] === true],
    ['东边界,向西推杆可回', axes[3] === true],
  ]
  const hits = names.filter(([, hit]) => hit).map(([label]) => label)
  const detail = hits.length ? `已到${hits.join('、')} — ` : '已到场景边界(黄色方框),'
  return `软围栏:${detail}朝外指令被钳制`
})
const inputSource = ref<'gamepad' | 'keyboard' | 'none'>('none')
const gamepadId = ref('')
const mappingStandard = ref(true)
let frameCount = 0
let lastHudT = 0 // 票91 RC3:HUD 遥测 10Hz 节流(30Hz 新对象 ref 赋值=整组件 vdom diff 30 次/s 与 WebGL 抢帧预算)

function wsUrl(): string {
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws/control`
}

function connectWs(): void {
  ws = new WebSocket(wsUrl())
  ws.onopen = () => {
    wsOpen.value = true
    sendTimer = window.setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) {
        const c = input.currentCmd()
        ws.send(JSON.stringify({ type: 'cmd', vx: c.vx, vy: c.vy, vz: c.vz, wyaw: c.wyaw }))
      }
    }, 50)
  }
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data)
      if (msg.type === 'state') {
        // 票91 RC1:全量状态进 pendingState 供渲染循环消费+插值;HUD ref 节流 10Hz
        pendingState = msg.state
        frameCount++
        if (rec.value) pushRecSample(msg.state)
        const now = performance.now()
        if (now - lastHudT > 100) {
          lastHudT = now
          lastState.value = msg.state
          fsmMode.value = String(msg.state.fsm ?? '—')
          fenceWarn.value = !!msg.state.fence_hit
          zCeilWarn.value = !!msg.state.z_ceiling_hit
        }
      } else if (msg.type === 'mode') {
        fsmMode.value = msg.ok ? (msg as any).fsm ?? fsmMode.value : fsmMode.value
        if (!msg.ok) ui.push('err', `接管被拒: ${msg.reason ?? '未知'}`)
      } else if (msg.type === 'error') {
        ui.push('err', String(msg.detail))
      }
    } catch {
      /* 非 JSON 帧忽略 */
    }
  }
  ws.onclose = () => {
    wsOpen.value = false
    window.clearInterval(sendTimer)
  }
}

function disconnectWs(): void {
  if (ws && ws.readyState === WebSocket.OPEN) {
    try {
      ws.send(JSON.stringify({ type: 'exit' }))
    } catch {
      /* 已断 */
    }
  }
  ws?.close()
  ws = null
  wsOpen.value = false
  window.clearInterval(sendTimer)
}

/* —— 3D 舞台:replica 实景 + x500 真模型(层 1) —— */
const stageEl = ref<HTMLElement | null>(null)
let renderer: THREE.WebGLRenderer | null = null
let replica: ReplicaScene | null = null
let camera: THREE.PerspectiveCamera | null = null
const photoCam = new THREE.PerspectiveCamera(60, 1, 0.1, 2500)
let actor: RobotActor | null = null
let raf = 0
let lastFrameT = 0
let pendingState: Record<string, any> | null = null
let fenceBox: THREE.Line | null = null
let ro: ResizeObserver | null = null // 票91:窗口尺寸随动
const SCENE_NAME = String(route.query.scene ?? 'kannonzaki')
const sceneName = ref(SCENE_NAME)

/* 相机三态(82 定案)+环绕交互 */
type CamMode = 'chase' | 'fpv' | 'orbit' | 'tunnel'
const camMode = ref<CamMode>('chase')
const camPitch = ref(-8) // FPV 云台俯仰(度,负=微俯视)
const orb = reactive({ az: Math.PI, el: 0.35, dist: 14 })
let dragging = false
let lastPx = 0
let lastPy = 0
const fwdScene = new THREE.Vector3(0, 0, 1)
const dronePos = new THREE.Vector3()

/* —— 【原型·票97】遮蔽自动转场(调研17 拍板:刀3 导播 × 刀1 SpringArm 叠加;宿主=本页)。
 * 手柄飞进隧道后追尾相机被山体挡住=盲飞(用户实测)——
 *  刀1 spring:追尾态遮挡持续≥0.3s 相机沿视线拉近到碰撞面前(洞内近距跟机),通畅≥0.6s 回弹;
 *  刀3 导播:遮挡持续 0.7s 切「洞内软跟随」机位(机体后上方 4.5m/高 1.2m,lookAt 前方 8m=
 *  操作视野看得到前方道路;臂长射线钳制不穿洞壁),通畅 1s 切回原相机态;
 *  判定=10Hz 射线打碰撞凸包(CoACD kept 件,原型自载不入 UI)×理想机位虚拟射线(两个冒烟实锤坑
 *  见 occlusionDirector.ts 头注(票97 已转正默认 both))。C 键手动切相机即退出隧道态(director.reset)。
 *  (2026-10-05 用户实测改款:观察点「正对机体」TV 机位操作性差——看不到前方道路,改软跟随。) —— */
const PROTO_DIRECTOR_VARIANTS = [
  { key: 'both', label: '刀3×刀1 叠加(拍板)', note: '遮挡时追尾相机先拉近兜底;持续遮挡 0.7s 切隧道观察点机位,可见 1s 切回' },
  { key: 'spring', label: '仅刀1 SpringArm', note: '只拉近,无切镜' },
  { key: 'cut', label: '仅刀3 导播', note: '只切隧道观察点机位' },
]
/* 票97 拍板转正(2026-10-05 用户实测后):刀3×刀1 叠加为遥操作默认遮蔽转场,无需 URL 参数;
 * ?variant=spring|cut 仍可对照单刀。 */
const routeQueryVariant = computed<DirectorVariantKey>(() => {
  const v = route.query.variant
  return v === 'spring' || v === 'cut' ? v : 'both'
})
const protoVariant = routeQueryVariant
const directorStatus = ref<DirectorStatus>({ state: 'follow', occluded: false, hold: 0, armDist: null, tunnelVp: null })
const smoothTransition = ref(true)
let director: OcclusionDirector | null = null
let protoCollision: CollisionLayer | null = null
let tunnelViewpoints: SceneViewpoint[] = []
let prevCamMode: 'chase' | 'fpv' | 'orbit' = 'chase'
const protoFrameCbs: Array<(dt: number) => void> = []
// 洞内软跟随的臂长钳制射线(凸包在 layer 2,票50 口径;Raycaster 默认只测 layer 0)
const tunnelArmRay = new THREE.Raycaster()
tunnelArmRay.layers.enable(2)

function protoTunnelPoses(): Array<{ name: string; target: THREE.Vector3; position: THREE.Vector3 }> {
  if (!replica || !tunnelViewpoints.length || !camera) return []
  return tunnelViewpoints.map((v) => {
    const pose = viewpointFlyPose(v, replica!.modelMatrix, camera!.position, dronePos, 10)
    return { name: v.name, target: pose.target, position: pose.position }
  })
}

function protoColliders(): THREE.Object3D[] | null {
  const group = replica?.scene.getObjectByName('collisionLayer')
  return group ? group.children.filter((c) => (c as THREE.Mesh).userData?.kind !== 'airfiller') : null
}

function onDirectorTunnel(on: boolean): void {
  // 隧道机位由宿主 updateCam 的 tunnel 相机态自理(洞内软跟随),观察点位姿仅进状态 chip 展示
  if (on) {
    if (camMode.value !== 'tunnel') prevCamMode = camMode.value
    camMode.value = 'tunnel'
  } else if (camMode.value === 'tunnel') {
    camMode.value = prevCamMode
  }
}

function onDragStart(e: PointerEvent): void {
  if (camMode.value !== 'orbit') return
  dragging = true
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragMove(e: PointerEvent): void {
  if (!dragging) return
  orb.az -= (e.clientX - lastPx) * 0.008
  orb.el = Math.max(-0.1, Math.min(1.35, orb.el + (e.clientY - lastPy) * 0.006))
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragEnd(): void {
  dragging = false
}
function onWheel(e: WheelEvent): void {
  if (camMode.value !== 'orbit') return
  orb.dist = Math.max(3, Math.min(120, orb.dist * (e.deltaY > 0 ? 1.1 : 0.9)))
}

function setCam(m: CamMode): void {
  // 【原型·票97】用户手动切相机=退出隧道导播态(自动权交还用户)
  if (camMode.value === 'tunnel' && m !== 'tunnel') director?.reset()
  camMode.value = m
  if (m === 'orbit') orb.az = Math.PI // 从机尾方向起环绕(82 口径)
}

const fallbackScene = new THREE.Scene()
fallbackScene.background = new THREE.Color(cssVar('--bg-canvas', '#101418'))

async function buildStage(): Promise<void> {
  const el = stageEl.value
  const canvas = el?.querySelector('canvas')
  if (!el || !canvas) return
  // 票91 RC2:preserveDrawingBuffer 每帧付代价只为偶发拍照——拍照路径本就「同帧先 render 再
  // toBlob」(useThreeView captureStill 同款),关掉不伤功能;pixelRatio 钳 1.5(红线 2 的遥测档)
  renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
  renderer.setSize(el.clientWidth, el.clientHeight, false)
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 1.5))
  camera = new THREE.PerspectiveCamera(60, Math.max(el.clientWidth / el.clientHeight, 0.1), 0.1, 4000)
  camera.layers.enable(1) // 机体模型层(票34 惯例)
  // 场景:平台 catalog 取 glb(kannonzaki 缺省;?scene= 可换 ready 场景)
  let glb = ''
  let glbFallback = ''
  let groundZ: number | null = null
  try {
    const assets = await api.listSceneAssets()
    const opts = sceneOptions(assets)
    const opt = opts.find((o) => o.name === SCENE_NAME)
    if (opt?.glb) {
      glbFallback = opt.glb
      groundZ = opt.groundZ ?? null
      // 票91 RC2:遥测降载档——默认档名义 1k 实际装 4k 内容(64MB,票79 实锤);场景声明
      // 1k 档则切真 1k(公开资产 <名>_1k.glb);缺文件 load 失败自动回退默认档
      const meta = (assets.find((s) => s.name === SCENE_NAME)?.meta ?? {}) as Record<string, any>
      if (meta.texture_variants && typeof meta.texture_variants['1k'] === 'string') {
        glb = opt.glb.replace(/\.glb$/, '_1k.glb')
      } else {
        glb = opt.glb
      }
      // 【原型·票97】隧道观察点(刀3 导播机位源;meta.viewpoints 与监控页同源)
      tunnelViewpoints = viewpointsFromMeta(meta)
    }
  } catch {
    /* catalog 不可达:纯网格兜底 */
  }
  if (renderer && glb) {
    replica = buildReplicaScene(renderer, glb, undefined, undefined, groundZ)
    const bbox = await replica.load().catch(() => null)
    if (!bbox && glbFallback && glb !== glbFallback) {
      // 1k 公开资产缺失 → 回退默认档
      replica.dispose()
      replica = buildReplicaScene(renderer, glbFallback, undefined, undefined, groundZ)
      void replica.load()
    }
  } else {
    // catalog 不可达/场景缺 glb:纯网格兜底,视图不塌
    const grid = new THREE.GridHelper(200, 100, 0x39424c, 0x1c2126)
    fallbackScene.add(grid)
  }
  // 票95 刀1:贴花层挂 replica 场景(fallback 网格无缺陷实例数据源)
  if (replica) {
    decalLayer = createDefectDecalLayer(replica.scene, sceneName.value)
    if (decalsOn.value) void decalLayer.show().catch(() => { decalsOn.value = false })
  }
  actor = createRobotActor(stageScene(), 'x500')
  // 【原型·票97】碰撞凸包层:刀1/刀3 的射线靶(kept 件;装载后隐藏——不改变遥操作画面,
  //  需要看凸包时监控页碰撞体开关同款能力本页暂不暴露)。失败=无判定(視图不塌)。
  if (protoVariant.value && replica) {
    protoCollision = createCollisionLayer(replica.scene, sceneName.value, () => replica?.modelMatrix ?? null)
    try {
      await protoCollision.show('transparent')
      protoCollision.hide()
    } catch (e) {
      console.warn('[teleop] 原型碰撞层装载失败(无遮蔽判定):', e)
      protoCollision = null
    }
  }
  // 票91:窗口尺寸随动(原实现只在挂载时 setSize 一次,窗口缩放纵横比错)
  ro = new ResizeObserver(() => {
    if (!renderer || !camera || !stageEl.value) return
    renderer.setSize(stageEl.value.clientWidth, stageEl.value.clientHeight, false)
    camera.aspect = Math.max(stageEl.value.clientWidth / stageEl.value.clientHeight, 0.1)
    camera.updateProjectionMatrix()
  })
  ro.observe(el)
  lastFrameT = performance.now()
  raf = requestAnimationFrame(renderLoop)
}

function stageScene(): THREE.Scene {
  return replica ? replica.scene : fallbackScene
}

/** 围栏黄框:票91 矩形(fence_box spawn 相对 n/e min-max,ENU 绝对=spawn+box);缺省回退方形半宽。 */
function ensureFenceBox(s: Record<string, any>): void {
  if (fenceBox || !stageEl.value) return
  const sp = s.spawn_enu
  const fb = s.fence_box
  const f = Number(s.fence ?? 0)
  if (!Array.isArray(sp) || (!(fb && fb.n && fb.e) && !(f > 0))) return
  // spawn 相对 NED(north/east)→ ENU 绝对 → scene(x=e, z=−n)
  const e0 = fb ? sp[0] + Number(fb.e[0]) : sp[0] - f
  const e1 = fb ? sp[0] + Number(fb.e[1]) : sp[0] + f
  const n0 = fb ? sp[1] + Number(fb.n[0]) : sp[1] - f
  const n1 = fb ? sp[1] + Number(fb.n[1]) : sp[1] + f
  const a = enuToScene({ e: e0, n: n0, u: 0 })
  const b = enuToScene({ e: e1, n: n1, u: 0 })
  const pts = [
    new THREE.Vector3(a.x, 0.05, a.z), new THREE.Vector3(b.x, 0.05, a.z),
    new THREE.Vector3(b.x, 0.05, b.z), new THREE.Vector3(a.x, 0.05, b.z),
    new THREE.Vector3(a.x, 0.05, a.z),
  ]
  fenceBox = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
    new THREE.LineBasicMaterial({ color: 0xd9b03f, transparent: true, opacity: 0.5 }))
  stageScene().add(fenceBox)
}

function enuToScene(p: { e: number; n: number; u: number }): THREE.Vector3 {
  // 平台口径(票34/43):scene x=East,y=Up,z=−North
  return new THREE.Vector3(p.e, p.u, -p.n)
}

const _q = new THREE.Quaternion()
const _fwdE = new THREE.Vector3()
const _f = new THREE.Vector3()
// 票91 RC1:30Hz state 零插值直驱=机体一跳一跳+视线猛甩(用户报告「整个场景剧烈抖动」
// 主因)——原始状态写 target,rAF 内按帧率无关低通趋近(useDroneScene k=0.12 同族口径,
// τ=0.12s),actor/相机全吃平滑后位姿;首帧直接吸附防从原点飘入
const targetPos = new THREE.Vector3()
const targetFwd = new THREE.Vector3(0, 0, 1)
let havePose = false
const SMOOTH_TAU_S = 0.12
function applyState(s: Record<string, any>): void {
  targetPos.copy(enuToScene({ e: s.x ?? 0, n: s.y ?? 0, u: s.z ?? 0 }))
  const q = Array.isArray(s.quat) ? s.quat : [1, 0, 0, 0]
  _q.set(q[1], q[2], q[3], q[0]) // wxyz → THREE xyzw(显式倒序,教训⑤)
  _fwdE.set(1, 0, 0).applyQuaternion(_q) // ENU 机头向量
  _f.set(_fwdE.x, _fwdE.z, -_fwdE.y) // ENU→scene
  if (_f.lengthSq() > 1e-6) targetFwd.copy(_f).normalize()
  ensureFenceBox(s)
}

function smoothPose(dt: number): void {
  if (!actor) return
  if (!havePose) {
    if (!pendingState) return
    dronePos.copy(targetPos)
    fwdScene.copy(targetFwd)
    havePose = true
  }
  const k = 1 - Math.exp(-dt / SMOOTH_TAU_S)
  dronePos.lerp(targetPos, k)
  fwdScene.lerp(targetFwd, k)
  if (fwdScene.lengthSq() > 1e-9) fwdScene.normalize()
  const headingDeg = THREE.MathUtils.radToDeg(Math.atan2(fwdScene.x, -fwdScene.z))
  const pitchRad = Math.asin(THREE.MathUtils.clamp(fwdScene.y, -1, 1))
  actor.setPose(dronePos, headingDeg, pitchRad)
}

const camCur = new THREE.Vector3()
const _flat = new THREE.Vector3()
const _ideal = new THREE.Vector3()
const _tgt = new THREE.Vector3()
function updateCam(dt: number): void {
  if (!camera) return
  _flat.set(fwdScene.x, 0, fwdScene.z)
  if (_flat.lengthSq() < 1e-6) _flat.set(0, 0, 1)
  _flat.normalize()
  if (camMode.value === 'fpv') {
    camera.position.copy(dronePos).addScaledVector(_flat, 0.9).add(_tgt.set(0, 0.15, 0))
    _tgt.copy(dronePos).addScaledVector(_flat, 20)
    _tgt.y += Math.tan(THREE.MathUtils.degToRad(camPitch.value)) * 20
    camera.lookAt(_tgt)
    camCur.copy(camera.position)
  } else if (camMode.value === 'orbit') {
    const ce = Math.cos(orb.el)
    _ideal.set(
      dronePos.x + orb.dist * ce * Math.sin(orb.az),
      Math.max(0.5, dronePos.y + orb.dist * Math.sin(orb.el)),
      dronePos.z + orb.dist * ce * Math.cos(orb.az))
    camCur.lerp(_ideal, 1 - Math.exp(-10 * dt))
    camera.position.copy(camCur)
    camera.lookAt(dronePos)
  } else if (camMode.value === 'tunnel') {
    // 【原型·票97 用户实测改款】洞内软跟随:机体后上方 4.5m/高 1.2m(追尾是 10m/3.5m——
    // 隧道里理想位在洞顶岩石内),lookAt=机体前方 8m(操作视野看得到前方道路,不正对机体);
    // 臂长射线钳制:理想位打碰撞凸包则收到命中点前 0.4m(洞顶/洞壁挤压时收臂,不穿墙取景)。
    // 入场/出场无需专门混合:camCur 低通自然从当前机位滑到洞内机位再滑回。
    _ideal.copy(dronePos).addScaledVector(_flat, -4.5)
    _ideal.y += 1.2
    const objs = protoColliders()
    _tgt.copy(_ideal).sub(dronePos)
    const armFull = _tgt.length()
    if (objs?.length && armFull > 1e-3) {
      tunnelArmRay.set(dronePos, _tgt.divideScalar(armFull))
      tunnelArmRay.far = armFull
      const hit = tunnelArmRay.intersectObjects(objs, false)[0]
      if (hit) _ideal.copy(dronePos).addScaledVector(_tgt, Math.max(1.0, hit.distance - 0.4))
    }
    camCur.lerp(_ideal, 1 - Math.exp(-6 * dt))
    camera.position.copy(camCur)
    _tgt.copy(dronePos).addScaledVector(_flat, 8)
    _tgt.y += 0.5
    camera.lookAt(_tgt)
  } else {
    _ideal.copy(dronePos).addScaledVector(_flat, -10)
    _ideal.y += 3.5
    camCur.lerp(_ideal, 1 - Math.exp(-5 * dt))
    camera.position.copy(camCur)
    _tgt.set(dronePos.x, dronePos.y + 0.5, dronePos.z)
    camera.lookAt(_tgt)
  }
}

function renderLoop(now: number): void {
  raf = requestAnimationFrame(renderLoop)
  if (!renderer || !camera || !actor) return
  const dt = Math.min(0.1, (now - lastFrameT) / 1000)
  lastFrameT = now
  if (pendingState) applyState(pendingState)
  smoothPose(dt) // 票91 RC1:渲染吃平滑后位姿(30Hz 状态,60/120Hz 渲染)
  updateCam(dt)
  // 【原型·票97】导播帧步(spring 在追尾机位摆定后修正臂长;检测+状态机)
  for (const cb of protoFrameCbs) cb(dt)
  renderer.render(stageScene(), camera)
  const st = input.read()
  inputSource.value = st.source
  gamepadId.value = st.gamepadId
  mappingStandard.value = st.mappingStandard
  if (st.startEdge) {
    if (session.status === 'running') void exitSession()
    else void enterSession()
  }
}

/* —— 拍照/录制(82 定案,浏览器本地) —— */
const flash = ref(false)
const rec = ref(false)
const recCount = ref(0)
const photoCount = ref(0)
/* 票95 刀1:缺陷贴花开关(遥测视图=三视图之一;真实缺陷长相,与拍照回灌检出同源同口径) */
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
      decalsOn.value = false
      opLog.value = '该场景无合成缺陷实例'
    }
  } catch (e) {
    console.warn('[teleop] 贴花层加载失败:', e)
    decalsOn.value = false
  }
}
let recBuf: Array<Record<string, unknown>> = []
const opLog = ref<string>('—')

function doPhoto(): void {
  if (!renderer || !camera) return
  photoCam.aspect = camera.aspect
  const pitch = camMode.value === 'fpv' ? THREE.MathUtils.degToRad(camPitch.value) : 0
  photoCam.position.copy(dronePos).addScaledVector(fwdScene, 0.6).add(new THREE.Vector3(0, 0.15, 0))
  const target = dronePos.clone().addScaledVector(fwdScene, 20)
  target.y += Math.tan(pitch) * 20
  photoCam.lookAt(target)
  // 机体/围栏不入画(82 修正口径)
  const box = fenceBox
  actor?.dispose()
  fenceBox = null
  if (box) stageScene().remove(box)
  renderer.render(stageScene(), photoCam)
  if (box) {
    stageScene().add(box)
    fenceBox = box
  }
  actor = createRobotActor(stageScene(), 'x500')
  // 票91 刀8:实拍回灌——同帧取 dataURL(帧缓冲仅本任务可读,刀4 口径),与本地下载并存
  const dataUrl = renderer.domElement.toDataURL('image/png')
  renderer.domElement.toBlob((b) => {
    if (!b) {
      opLog.value = '拍照失败(帧缓冲不可用)'
      return
    }
    const a = document.createElement('a')
    a.href = URL.createObjectURL(b)
    a.download = `teleop94-photo-${String(++photoCount.value).padStart(2, '0')}.png`
    a.click()
    URL.revokeObjectURL(a.href)
  }, 'image/png')
  flash.value = true
  setTimeout(() => {
    flash.value = false
  }, 120)
  const s = lastState.value
  opLog.value = `已拍照 #${photoCount.value + 1} @ (${(s?.x ?? 0).toFixed(1)}, ${(s?.y ?? 0).toFixed(1)}, ${(s?.z ?? 0).toFixed(1)}) 俯仰 ${THREE.MathUtils.radToDeg(pitch).toFixed(0)}°`
  void ingestPhoto(dataUrl, pitch)
}

/** 票91 刀8:拍照 → /api/defects/ingest(YOLO 推理+像素反投影→匹配实例→检出缓存并入,
 * 报告页 live_* 来源=real)。位姿=拍照相机(云台)位姿:pos=机体+前0.6+上0.15,
 * dir=前向+云台俯仰;scene 系 (E,U,−N) → ENU。失败不伤拍照本体。 */
async function ingestPhoto(dataUrl: string, pitch: number): Promise<void> {
  const s = lastState.value
  if (!s) {
    opLog.value += ' · 未回灌(无遥测位姿)'
    return
  }
  const dirScene = fwdScene.clone().add(new THREE.Vector3(0, Math.tan(pitch), 0)).normalize()
  const posScene = dronePos.clone().addScaledVector(fwdScene, 0.6).add(new THREE.Vector3(0, 0.15, 0))
  try {
    const out = await api.defectIngest({
      scene: sceneName.value,
      image: dataUrl,
      pos_enu: [posScene.x, -posScene.z, posScene.y],
      dir_enu: [dirScene.x, -dirScene.z, dirScene.y],
      vfov_deg: photoCam.fov,
    })
    const brief = out.detections.length
      ? out.detections
          .slice(0, 3)
          .map((d) => `${d.class} ${Math.round(d.conf * 100)}%${d.instance_id ? `→${d.instance_id}` : ''}`)
          .join(' · ')
      : '无检出'
    opLog.value += ` · 已回灌 ${brief}（报告 real）`
  } catch (e: any) {
    opLog.value += ` · 回灌失败: ${e?.message ?? e}`
  }
}

function toggleRec(): void {
  rec.value = !rec.value
  if (rec.value) recBuf = []
  opLog.value = rec.value ? `录制中(状态帧率)…` : `录制结束 ${recBuf.length} 帧`
}

function pushRecSample(s: Record<string, any>): void {
  recCount.value = recBuf.length
  recBuf.push({
    t: Number((performance.now() / 1000).toFixed(3)),
    pos_enu: [s.x, s.y, s.z],
    vel_enu: [s.vx, s.vy, s.vz],
    quat_wxyz: s.quat,
    fsm: s.fsm,
    cmd: { vx: s.cmd_vx, vy: s.cmd_vy, vz: s.cmd_vz, wyaw: s.cmd_wyaw },
  })
}

function exportRec(): void {
  if (!recBuf.length) {
    opLog.value = '无可导出轨迹(先录制)'
    return
  }
  const blob = new Blob([JSON.stringify({ scene: sceneName.value, spawn_enu: lastState.value?.spawn_enu, frames: recBuf }, null, 1)], { type: 'application/json' })
  const a = document.createElement('a')
  a.href = URL.createObjectURL(blob)
  a.download = `teleop94-track-${recBuf.length}f.json`
  a.click()
  URL.revokeObjectURL(a.href)
  opLog.value = `已导出轨迹 ${recBuf.length} 帧`
}

/* —— MANUAL 接管/交还(桥内钉:仅 ENGAGED 空闲可进,退出交还自动) —— */
async function toggleManual(): Promise<void> {
  if (!ws || ws.readyState !== WebSocket.OPEN || manualBusy.value) return
  manualBusy.value = true
  const on = fsmMode.value !== 'MANUAL'
  try {
    ws.send(JSON.stringify({ type: 'mode', on }))
  } finally {
    setTimeout(() => {
      manualBusy.value = false
    }, 400)
  }
}

/* —— 会话进出 —— */
async function enterSession(): Promise<void> {
  if (starting.value || session.status === 'running') return
  starting.value = true
  try {
    const info = await api.teleopStart('x500')
    Object.assign(session, info)
    connectWs()
  } catch (e: any) {
    ui.push('err', `开启失败: ${e?.message ?? e}`)
  } finally {
    starting.value = false
  }
}

async function exitSession(): Promise<void> {
  if (stopping.value) return
  stopping.value = true
  disconnectWs()
  fsmMode.value = '—'
  try {
    const info = await api.teleopStop()
    Object.assign(session, info)
  } catch (e: any) {
    ui.push('err', `退出失败: ${e?.message ?? e}`)
  } finally {
    stopping.value = false
  }
}

function setMapping(m: TeleopMapping): void {
  mapping.value = m
  input.mapping = m
}

function onKey(e: KeyboardEvent): void {
  if (e.code === 'Escape' && session.status === 'running') void exitSession()
  if (session.status !== 'running') return
  if (isInputControl(e.target)) return // 在输入框(顶栏搜索/助手指令)里打字不触发快捷键,Esc 除外
  if (e.code === 'KeyC') setCam(camMode.value === 'chase' ? 'fpv' : camMode.value === 'fpv' ? 'orbit' : 'chase')
  if (e.code === 'KeyP') doPhoto()
  if (e.code === 'KeyX') toggleRec()
  if (e.code === 'KeyM') void toggleManual()
}

/* —— 票189 会话终局态自愈(row34/182 同族)：裸链崩溃/WSL 被杀后端 status 已自降 idle，
   但 WS 循环链死只空转不发帧、无终局帧可推——低频回读 status 兜底翻态（运行中才轮询） */
let statusTimer: number | undefined
async function pollSessionStatus(): Promise<void> {
  if (session.status !== 'running' || stopping.value) return
  try {
    const info = await api.teleopStatus()
    if (session.status === 'running' && info.status !== 'running') {
      disconnectWs()
      fsmMode.value = '—'
    }
    Object.assign(session, info)
  } catch {
    /* 后端不可达：保持现态 */
  }
}

onMounted(async () => {
  window.addEventListener('keydown', onKey)
  statusTimer = window.setInterval(() => void pollSessionStatus(), 3000)
  try {
    Object.assign(session, await api.teleopStatus())
    if (session.status === 'running') connectWs() // 页面重开会话仍在:直连恢复(票89 修复轮同款)
  } catch {
    /* 后端不可达:保持 idle */
  }
  await buildStage()
  input.mapping = mapping.value
  input.start()
  // 【原型·票97】导播安装(?variant=spring|cut|both 才挂载;生产行为零改动)
  if (protoVariant.value) {
    director = installOcclusionDirector({
      view: {
        camera: {
          get value() {
            return camera ?? undefined
          },
        },
        // 无 controls(本页自管相机):进/出隧道不 direct 摆 target,相机表现走 tunnel 相机态
        onFrame: (cb) => protoFrameCbs.push(cb),
      },
      variant: protoVariant.value,
      followOn: () => havePose && session.status === 'running',
      springOn: () => camMode.value === 'chase', // 刀1 只作用于追尾(FPV 本就在机上/环绕=用户主权)
      dronePos: () => (havePose ? dronePos : null),
      colliders: protoColliders,
      idealDist: () => 10, // 追尾名义距离(updateCam chase 同值)
      tunnelPoses: protoTunnelPoses,
      smooth: () => smoothTransition.value,
      onStatus: (s) => {
        directorStatus.value = s
      },
      onTunnel: onDirectorTunnel,
    })
  }
  ;(window as any).__p94 = {
    session: () => ({ ...session }),
    ws: () => wsOpen.value,
    frames: () => frameCount,
    lastState: () => lastState.value,
    source: () => inputSource.value,
    mapping: () => mapping.value,
    cam: () => camMode.value,
    fsm: () => fsmMode.value,
    setMapping,
    setCam,
    photo: doPhoto,
    rec: toggleRec,
    exportRec,
    manual: toggleManual,
    ops: () => ({ photo: photoCount.value, recFrames: recBuf.length, recOn: rec.value, log: opLog.value }),
    canvasCss: () => {
      const el = stageEl.value
      const c = el?.querySelector('canvas')
      return c && el ? { w: c.clientWidth, h: c.clientHeight, cw: el.clientWidth, ch: el.clientHeight } : null
    },
    // 票91:同帧取像句柄(probe 用;preserveDrawingBuffer 关闭后须同任务 render+读)
    gl: () => (renderer && camera ? { renderer, scene: stageScene(), camera } : null),
    enter: enterSession,
    exit: exitSession,
    // 【原型·票97】探针(冒烟/实勘用;正式实现时随原型退役)
    proto: () => ({
      variant: protoVariant.value,
      status: directorStatus.value,
      colliders: protoColliders()?.length ?? -1,
      viewpoints: tunnelViewpoints.map((v) => v.name),
      camMode: camMode.value,
    }),
  }
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  window.clearInterval(statusTimer)
  director?.dispose()
  director = null
  protoCollision?.dispose()
  protoCollision = null
  ro?.disconnect()
  ro = null
  window.removeEventListener('keydown', onKey)
  input.stop()
  disconnectWs()
  actor?.dispose()
  actor = null
  replica?.dispose()
  replica = null
  renderer?.dispose()
  void api.teleopStop().catch(() => {})
})
</script>

<template>
  <div class="teleop-view">
    <div
      ref="stageEl"
      class="teleop-stage"
      @pointerdown="onDragStart"
      @pointermove="onDragMove"
      @pointerup="onDragEnd"
      @pointerleave="onDragEnd"
      @wheel.prevent="onWheel"
    >
      <canvas></canvas>

      <!-- 左上:标题/返回/会话与连接状态 -->
      <div class="hud hud-tl">
        <div class="hud-row">
          <button class="btn btn-ghost" @click="router.push('/replay')">← 返回回放</button>
          <strong>无人机手柄遥操作</strong>
          <span class="chip" :class="session.status === 'running' ? 'chip-ok' : ''">
            会话 {{ session.status === 'running' ? '运行中' : '未开启' }}
          </span>
          <span class="chip" :class="wsOpen ? 'chip-ok' : 'chip-warn'">WS {{ wsOpen ? '已连' : '未连' }}</span>
        </div>
        <div class="hud-row">
          <span class="chip" :class="inputSource === 'gamepad' ? 'chip-ok' : ''">
            {{ inputSource === 'gamepad' ? `手柄已连接 ${gamepadId.slice(0, 28)}` : inputSource === 'keyboard' ? '键盘兜底中' : '无输入(摇杆回中=悬停)' }}
          </span>
          <span v-if="!mappingStandard" class="chip chip-warn">非标准映射手柄,按键可能错位</span>
          <span class="chip" :class="fsmMode === 'MANUAL' ? 'chip-warn' : ''">模式 {{ fsmMode === 'ENGAGED' ? '自动悬停' : fsmMode === 'MANUAL' ? '手动接管' : fsmMode }}</span>
          <span class="chip">场景 {{ session.scene ?? sceneName }}</span>
          <!-- 【原型·票97】遮蔽判定状态(?variant= 才出现) -->
          <span
            v-if="protoVariant"
            class="chip"
            :class="directorStatus.state === 'tunnel' ? 'chip-warn' : ''"
            data-test="proto-director-status"
            :title="'遮挡判定=理想追尾机位→机体射线打碰撞凸包;拉近 收0.3s/放0.6s 滞回,隧道态 进0.7s/出1.0s 滞回'"
          >
            遮蔽 {{ directorStatus.state === 'tunnel' ? '洞内跟随' : directorStatus.armDist != null ? `拉近 ${directorStatus.armDist.toFixed(1)}m` : '跟随' }} · {{ directorStatus.occluded ? '遮挡中' : '通畅' }}
          </span>
        </div>
      </div>

      <!-- 右上:遥测 -->
      <div class="hud hud-tr" v-if="lastState">
        <div class="hud-mono">
          <div>指令 vx {{ (lastState.cmd_vx ?? 0).toFixed(2) }} · vy {{ (lastState.cmd_vy ?? 0).toFixed(2) }} · vz {{ (lastState.cmd_vz ?? 0).toFixed(2) }} · wyaw {{ (lastState.cmd_wyaw ?? 0).toFixed(2) }}</div>
          <div>位置 x {{ (lastState.x ?? 0).toFixed(1) }} · y {{ (lastState.y ?? 0).toFixed(1) }} · z {{ (lastState.z ?? 0).toFixed(1) }}</div>
          <div>速度 v {{ (lastState.vx ?? 0).toFixed(1) }} · {{ (lastState.vy ?? 0).toFixed(1) }} · {{ (lastState.vz ?? 0).toFixed(1) }} m/s · 围栏 {{ (lastState.fence ?? 0).toFixed(0) }}m · {{ lastState.armed ? '已解锁' : '未解锁(指令无效)' }}</div>
          <div v-if="lastState.watchdog_zeroed" class="hud-warn">看门狗已回零(输入静默,桥继续零速流=悬停)</div>
        </div>
      </div>

      <!-- 左下:相机/拍照/录制/映射+图例 -->
      <div class="hud hud-bl">
        <div class="hud-row">
          <span class="seg">
            <button class="btn" :class="camMode === 'chase' ? 'btn-primary' : ''" @click="setCam('chase')">追尾</button>
            <button class="btn" :class="camMode === 'fpv' ? 'btn-primary' : ''" @click="setCam('fpv')">FPV</button>
            <button class="btn" :class="camMode === 'orbit' ? 'btn-primary' : ''" @click="setCam('orbit')">环绕</button>
          </span>
          <button class="btn" :class="decalsOn ? 'btn-primary' : ''" data-test="decals-toggle" @click="toggleDecals">缺陷贴花：{{ decalsOn ? '开' : '关' }}</button>
          <button class="btn" @click="doPhoto">拍照(P)</button>
          <button class="btn" :class="rec ? 'btn-warn' : ''" @click="toggleRec">{{ rec ? `停止录制(X)` : '录制(X)' }}</button>
          <button v-if="recBuf.length && !rec" class="btn" @click="exportRec">导出轨迹({{ recBuf.length }}帧)</button>
        </div>
        <div class="hud-row">
          <button class="btn" :class="mapping === 'fps' ? 'btn-primary' : ''" @click="setMapping('fps')">FPS 默认</button>
          <button class="btn" :class="mapping === 'mode2' ? 'btn-primary' : ''" @click="setMapping('mode2')">Mode2 专业</button>
        </div>
        <div class="hud-legend">
          FPS:左摇杆=移动 · 右摇杆=转向 · RT/LT=升降 | Mode2:左摇杆=油门+转向 · 右摇杆=姿态<br />
          键盘 WASD 移动 · Q/E 升降 · ←/→ 转向 · C 相机 · P 拍照 · X 录制 · M 接管 · Esc 退出<br />
          (机体系:前/右/上 ±2/±2/±1.5 m/s;进入即自动起飞至 2.5m 悬停;拍照=机载云台视角,机体不入画)
        </div>
      </div>

      <!-- 右下:安全兜底操作 -->
      <div class="hud hud-br">
        <button class="btn btn-primary" :disabled="starting || session.status === 'running'" @click="enterSession">
          {{ starting ? '开启中…(SITL 冷起 1-2min)' : '进入遥操作' }}
        </button>
        <button class="btn btn-primary" :disabled="!wsOpen || manualBusy || session.status !== 'running'" @click="toggleManual">
          {{ fsmMode === 'MANUAL' ? '交还自动' : '接管(MANUAL)' }}
        </button>
        <button class="btn" :disabled="stopping || session.status !== 'running'" @click="exitSession">退出</button>
      </div>

      <div v-if="fenceWarn" class="fence-banner"><Icon name="warn" class="inline" />{{ fenceHint }}</div>
      <div v-if="zCeilWarn" class="fence-banner"><Icon name="warn" class="inline" />高度已达作业域上限({{ lastState?.z_ceiling ?? '—' }}m),爬升被钳制——下降后可继续</div>
      <div v-if="flash" class="flash"></div>

      <!-- 未开会话时的引导 -->
      <div v-if="session.status !== 'running'" class="enter-overlay">
        <div class="enter-card">
          <h2>无人机手柄遥操作</h2>
          <p>场景 {{ sceneName }}(Kannonzaki 缺省,?scene= 可换)。进入后:后端拉起裸 SITL 链(Gazebo+PX4+桥,冷起 1-2min)并**自动起飞至 2.5m 悬停**待接管——按「接管(MANUAL)」即空中操控(下降降落=持续拉降杆)。</p>
          <p class="enter-tip">安全兜底:断连零速 · 500ms 超时回零(桥持续零速流=悬停) · 软围栏 · Esc 一键退出 · PX4 断流→定点悬停第二道网</p>
          <button class="btn btn-primary btn-lg" :disabled="starting" @click="enterSession">
            {{ starting ? '开启中…(SITL 冷起 1-2min)' : '进入遥操作' }}
          </button>
        </div>
      </div>
    </div>

    <!-- 【原型·票97】变体切换悬浮条(?variant= 才挂载;生产行为零影响) -->
    <ProtoSwitcher v-if="protoVariant" page="票97·遥操作遮蔽转场" :variants="PROTO_DIRECTOR_VARIANTS" :current="protoVariant">
      <button class="arr" title="隧道观察点进/出的转场样式" @click="smoothTransition = !smoothTransition">转场:{{ smoothTransition ? '缓动' : '硬切' }}</button>
    </ProtoSwitcher>
  </div>
</template>

<style scoped>
.teleop-view {
  height: 100%;
  display: flex;
  flex-direction: column;
}
.teleop-stage {
  position: relative;
  flex: 1;
  overflow: hidden;
  touch-action: none;
}
.teleop-stage canvas {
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
.hud .seg .btn {
  pointer-events: auto;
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
.hud-bl {
  bottom: 12px;
  left: 12px;
}
.hud-br {
  bottom: 12px;
  right: 12px;
  flex-direction: row;
  align-items: center;
  gap: 8px;
}
.hud-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.seg {
  display: inline-flex;
  gap: 4px;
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
.hud-warn {
  color: var(--status-warn);
}
.hud-legend {
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 6px 10px;
  color: var(--text-secondary);
  line-height: 1.7;
  max-width: 460px;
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
.fence-banner {
  position: absolute;
  z-index: 6;
  top: 64px;
  left: 50%;
  transform: translateX(-50%);
  background: var(--alert-bg);
  border: 1px solid var(--status-error);
  color: var(--alert-text);
  border-radius: 2px;
  padding: 6px 14px;
  font-size: 14px;
}
.flash {
  position: absolute;
  inset: 0;
  z-index: 7;
  background: var(--text-on-accent);
  opacity: 0.85;
  pointer-events: none;
}
.enter-overlay {
  position: absolute;
  inset: 0;
  z-index: 8;
  display: flex;
  align-items: center;
  justify-content: center;
  background: rgba(8, 10, 13, 0.55);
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
  color: var(--status-warn) !important;
}
.btn-lg {
  font-size: 15px;
  padding: 8px 18px;
}
.btn-warn {
  border-color: var(--status-warn);
  color: var(--status-warn);
}
.btn-ghost {
  background: transparent;
  border-color: var(--border);
  color: var(--text-secondary);
}
</style>

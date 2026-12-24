<script setup lang="ts">
/**
 * 票89 狗端手柄遥操作(全屏实况视图,票82 定案形态):
 * - 真链路:Gamepad/键盘 → TeleopInput(死区/γ/低通) → WS /ws/control(20Hz keepalive)
 *   → 后端限频转发 → gateway_velocity(velocity 策略,三维指令在分布内) → MuJoCo;
 * - 实况 3D:下行 state 帧(30Hz)驱动 dogActor 层级真关节(票92/88 复用);
 * - 安全兜底四件套(81 调研,独立于票60 FAILSAFE_ABORT):①断连零速(手柄断/页面失焦
 *   前端停发)②超时回零(后端 WS 500ms+网关 500ms 双层)③软围栏(网关 fence 4m,黄框)
 *   ④一键退出(Esc/Start/按钮→exit 帧+会话停止)。
 * - 适配域 vx[0,1] 无负向(票22):拉后退=回零停止,HUD 有注。
 */
import { onBeforeUnmount, onMounted, reactive, ref } from 'vue'
import { useRouter } from 'vue-router'
import { api, type TeleopSession } from '@/api/client'
import Icon from '@/components/Icon.vue'
import { createDogActor, type DogActor } from '@/three/dogActor'
import { buildGridStage } from '@/three/gridStage'
import { TeleopInput, type TeleopMapping } from '@/lib/gamepad'
import { useUiStore } from '@/stores/ui'
import * as THREE from 'three'

const ui = useUiStore()
const router = useRouter()

/* —— 会话状态 —— */
const session = reactive<TeleopSession>({ status: 'idle', robot: null, port: 8420, policy: null, started_at: null, pid: null })
const starting = ref(false)
const stopping = ref(false)
const robot = ref<'b2' | 'go2'>('b2')
const mapping = ref<TeleopMapping>('fps')

/* —— 输入与 WS —— */
const input = new TeleopInput()
let ws: WebSocket | null = null
let sendTimer = 0
const wsOpen = ref(false)
const lastState = ref<Record<string, any> | null>(null)
const fenceWarn = ref(false)
const inputSource = ref<'gamepad' | 'keyboard' | 'none'>('none')
const gamepadId = ref('')
const mappingStandard = ref(true)
let frameCount = 0

function wsUrl(): string {
  return `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}/ws/control`
}

function connectWs(): void {
  ws = new WebSocket(wsUrl())
  ws.onopen = () => {
    wsOpen.value = true
    // 20Hz keepalive:静默即看门狗喂帧(摇杆回中=零速帧照发)
    sendTimer = window.setInterval(() => {
      if (ws && ws.readyState === WebSocket.OPEN) {
        // currentCmd:不消费 Start/A 边沿(边沿只归渲染循环 read(),避免 keepalive 吞边沿)
        const c = input.currentCmd()
        ws.send(JSON.stringify({ type: 'cmd', vx: c.vx, vy: c.vy, wyaw: c.wyaw }))
      }
    }, 50)
  }
  ws.onmessage = (ev) => {
    try {
      const msg = JSON.parse(ev.data)
      if (msg.type === 'state') {
        lastState.value = msg.state
        fenceWarn.value = !!msg.state.fence_hit
        pendingState = msg.state
        frameCount++
      } else if (msg.type === 'fsm') {
        // 票124:estop/resume 应答(不支持时透出原因)
        if (msg.ok === false) ui.push('err', String(msg.reason ?? 'FSM 指令未生效'))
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

/** 票124 刀2:步态 FSM 急停/显式恢复(e_stop 输出恒零,恢复需显式 resume)。 */
function sendFsm(action: 'estop' | 'resume'): void {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ type: action }))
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

/* —— 3D 舞台(全屏单窗,票88 buildStage 口径)—— */
/* 软围栏半宽:与后端 services/teleop.py FENCE_M 同源(网关 --fence;票89 双源收敛,黄框按此画) */
const FENCE_M = 4
const stageEl = ref<HTMLElement | null>(null)
let renderer: THREE.WebGLRenderer | null = null
let scene: THREE.Scene | null = null
let camera: THREE.PerspectiveCamera | null = null
let actor: DogActor | null = null
let actorRobot: string | null = null
let raf = 0
let lastFrameT = 0
let pendingState: Record<string, any> | null = null

/* 相机:跟随机体+拖拽环绕(方位/仰角)+滚轮拉远(票82 环绕语义的跟随简化版) */
const camOrbit = reactive({ az: Math.PI / 4, el: 0.42, dist: 3.2 })
let dragging = false
let lastPx = 0
let lastPy = 0
function onDragStart(e: PointerEvent): void {
  dragging = true
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragMove(e: PointerEvent): void {
  if (!dragging) return
  camOrbit.az -= (e.clientX - lastPx) * 0.008
  camOrbit.el = Math.max(-0.15, Math.min(1.2, camOrbit.el + (e.clientY - lastPy) * 0.006))
  lastPx = e.clientX
  lastPy = e.clientY
}
function onDragEnd(): void {
  dragging = false
}
function onWheel(e: WheelEvent): void {
  camOrbit.dist = Math.max(1.2, Math.min(10, camOrbit.dist + e.deltaY * 0.004))
}

function buildStage(): void {
  const el = stageEl.value
  const canvas = el?.querySelector('canvas')
  if (!el || !canvas) return
  // 纯网格舞台(灯光/网格/相机)在 three/gridStage.ts(S5 自本视图与 DogReplayView 同形段提取)
  const st = buildGridStage(canvas, el.clientWidth, el.clientHeight, { grid: [16, 32] })
  renderer = st.renderer
  scene = st.scene
  camera = st.camera
  buildFenceBox()
  spawnActor()
}

/** 软围栏可视化:网关 fence=FENCE_M 半宽的地面方框。 */
function buildFenceBox(): void {
  if (!scene) return
  const S = FENCE_M
  const pts = [
    new THREE.Vector3(-S, 0.002, -S), new THREE.Vector3(S, 0.002, -S),
    new THREE.Vector3(S, 0.002, S), new THREE.Vector3(-S, 0.002, S),
    new THREE.Vector3(-S, 0.002, -S),
  ]
  scene.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts),
    new THREE.LineBasicMaterial({ color: 0xd9b03f, transparent: true, opacity: 0.5 })))
}

function spawnActor(): void {
  if (!scene) return
  actor?.dispose()
  actor = createDogActor(scene, robot.value)
  actor.setTier('L3')
  actorRobot = robot.value
}

const _want = new THREE.Vector3()
const _look = new THREE.Vector3()
function renderLoop(now: number): void {
  raf = requestAnimationFrame(renderLoop)
  if (!renderer || !scene || !camera || !actor) return
  const dt = Math.min(0.1, (now - lastFrameT) / 1000)
  lastFrameT = now
  if (pendingState) {
    const s = pendingState
    actor.setBase(s.x ?? 0, s.y ?? 0, s.base_z ?? 0.3, Array.isArray(s.quat) ? s.quat : null)
    actor.setJoints(Array.isArray(s.joint_pos) ? s.joint_pos : null)
    actor.setContacts(Array.isArray(s.foot_contacts) ? s.foot_contacts.map((v: any) => !!v) : null)
  }
  actor.updateWorld()
  const p = actor.position()
  _look.set(p.x, Math.max(p.y, 0) + 0.25, p.z)
  _want.set(
    _look.x + camOrbit.dist * Math.cos(camOrbit.el) * Math.cos(camOrbit.az),
    _look.y + camOrbit.dist * Math.sin(camOrbit.el),
    _look.z + camOrbit.dist * Math.cos(camOrbit.el) * Math.sin(camOrbit.az),
  )
  camera.position.lerp(_want, 1 - Math.pow(0.001, dt))
  camera.lookAt(_look)
  renderer.render(scene, camera)
  // 手柄 Start 边沿 = 进入/退出会话(演示免鼠标)
  const st = input.read()
  inputSource.value = st.source
  gamepadId.value = st.gamepadId
  mappingStandard.value = st.mappingStandard
  if (st.startEdge) {
    if (session.status === 'running') void exitSession()
    else void enterSession()
  }
}

/* —— 会话进出(安全兜底第④层)—— */
async function enterSession(): Promise<void> {
  if (starting.value || session.status === 'running') return
  starting.value = true
  try {
    const info = await api.teleopStart(robot.value)
    Object.assign(session, info)
    if (actorRobot !== robot.value) spawnActor()
    connectWs()
    // 不 push 成功 toast:HUD chips 已表达会话态,开场 toast 会压住右上遥测首行(视觉验收实锤)
  } catch (e: any) {
    ui.push('err', `开启失败: ${e?.message ?? e}`)
  } finally {
    starting.value = false
  }
}

async function exitSession(): Promise<void> {
  if (stopping.value) return
  stopping.value = true
  disconnectWs() // exit 帧→零速→断开(断连零速兜底)
  try {
    const info = await api.teleopStop()
    Object.assign(session, info)
  } catch (e: any) {
    ui.push('err', `退出失败: ${e?.message ?? e}`)
  } finally {
    stopping.value = false
  }
}

/** 一键复位 = 重建会话(环境 reset,摔倒兜底;网关进程级重启≈3-5s)。 */
async function resetSession(): Promise<void> {
  await exitSession()
  await enterSession()
}

function setMapping(m: TeleopMapping): void {
  mapping.value = m
  input.mapping = m
}

function onKey(e: KeyboardEvent): void {
  if (e.code === 'Escape' && session.status === 'running') void exitSession()
}

/* —— 调试钩子(probe89,对齐 __p88 惯例)—— */
onMounted(async () => {
  window.addEventListener('keydown', onKey)
  try {
    Object.assign(session, await api.teleopStatus())
    // 复位轮补缺:页面重开/硬刷新时会话仍在跑(后端会话与页面解耦)→ 直连接 WS 恢复实况,
    // 否则 enter() 幂等早退永不连 WS,HUD 卡「WS 未连」且进入键被 running 禁用
    if (session.status === 'running') connectWs()
  } catch {
    /* 后端不可达:保持 idle */
  }
  buildStage()
  input.mapping = mapping.value
  input.start()
  lastFrameT = performance.now()
  raf = requestAnimationFrame(renderLoop)
  ;(window as any).__p89 = {
    session: () => ({ ...session }),
    ws: () => wsOpen.value,
    frames: () => frameCount,
    lastState: () => lastState.value,
    source: () => inputSource.value,
    mapping: () => mapping.value,
    setMapping,
    upY: () => (actor ? actor.debugUpY() : -1),
    joint: () => (actor ? actor.debugJoint(4) : null),
    canvasCss: () => {
      const el = stageEl.value
      const c = el?.querySelector('canvas')
      return c && el ? { w: c.clientWidth, h: c.clientHeight, cw: el.clientWidth, ch: el.clientHeight } : null
    },
    enter: enterSession,
    exit: exitSession,
  }
})

onBeforeUnmount(() => {
  cancelAnimationFrame(raf)
  window.removeEventListener('keydown', onKey)
  input.stop()
  disconnectWs()
  actor?.dispose()
  actor = null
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
          <button class="btn btn-ghost" @click="router.push('/dog-replay')">← 返回回放</button>
          <strong>狗端手柄遥操作</strong>
          <span class="chip" :class="session.status === 'running' ? 'chip-ok' : ''">
            会话 {{ session.status === 'running' ? '运行中' : '未开启' }}
          </span>
          <span class="chip" :class="wsOpen ? 'chip-ok' : 'chip-warn'">WS {{ wsOpen ? '已连' : '未连' }}</span>
        </div>
        <div class="hud-row">
          <span class="chip" :class="inputSource === 'gamepad' ? 'chip-ok' : ''">
            {{ inputSource === 'gamepad' ? `手柄已连接 ${gamepadId.slice(0, 28)}` : inputSource === 'keyboard' ? '键盘兜底中' : '无输入(摇杆回中=停)' }}
          </span>
          <span v-if="!mappingStandard" class="chip chip-warn">非标准映射手柄,按键可能错位</span>
          <span class="chip">策略 {{ session.policy ?? '—' }}</span>
        </div>
      </div>

      <!-- 右上:遥测(训练级挂点=指令行显真实指令,票82 定案) -->
      <div class="hud hud-tr" v-if="lastState">
        <div class="hud-mono">
          <div class="hud-row">
            <span class="chip" :class="lastState.fsm === 'walk' ? 'chip-ok' : lastState.fsm === 'e_stop' ? 'chip-warn' : ''">
              FSM {{ lastState.fsm ?? 'stand' }}
            </span>
            <button v-if="lastState.fsm !== 'e_stop'" class="btn" @click="sendFsm('estop')">急停</button>
            <button v-else class="btn btn-primary" @click="sendFsm('resume')">恢复</button>
          </div>
          <div>指令 vx {{ (lastState.cmd_vx ?? 0).toFixed(2) }} · vy {{ (lastState.cmd_vy ?? 0).toFixed(2) }} · wyaw {{ (lastState.cmd_wyaw ?? 0).toFixed(2) }}</div>
          <div>实际 vx {{ (lastState.vx ?? 0).toFixed(2) }} · vy {{ (lastState.vy ?? 0).toFixed(2) }} · wz {{ (lastState.wz ?? 0).toFixed(2) }}</div>
          <div>位置 x {{ (lastState.x ?? 0).toFixed(2) }} · y {{ (lastState.y ?? 0).toFixed(2) }} · t {{ (lastState.t ?? 0).toFixed(1) }}s</div>
          <div v-if="(lastState.renewals ?? 0) > 0" class="hud-dim">任务已自动续期 {{ lastState.renewals }} 次(单条约 10s,位姿回原点)</div>
          <div v-if="lastState.watchdog_zeroed" class="hud-warn">看门狗已回零(输入静默)</div>
          <div v-if="lastState.fsm === 'e_stop'" class="hud-warn">e_stop:输出已清零,恢复需显式「恢复」</div>
        </div>
      </div>

      <!-- 左下:映射切换+图例(票82 定案 FPS 默认/Mode2 专业) -->
      <div class="hud hud-bl">
        <div class="hud-row">
          <button class="btn" :class="mapping === 'fps' ? 'btn-primary' : ''" @click="setMapping('fps')">FPS 默认</button>
          <button class="btn" :class="mapping === 'mode2' ? 'btn-primary' : ''" @click="setMapping('mode2')">Mode2 专业</button>
        </div>
        <div class="hud-legend">
          <template v-if="mapping === 'fps'">
            左摇杆=移动(前/侧) · 右摇杆=转向<br />
          </template>
          <template v-else>
            左摇杆=前进+转向(美标) · 右摇杆=侧移<br />
          </template>
          键盘兜底 W/S 前进/停 · A/D 侧移 · ←/→ 转向 · Esc 退出<br />
          (vx 域 0~1 m/s,无后退=停止;拖拽环绕视角,滚轮缩放)<br />
          策略为演示级:纯侧移≈原地踏步,前进+侧移斜向才明显;行进慢属预期
        </div>
      </div>

      <!-- 右下:安全兜底四件套操作 -->
      <div class="hud hud-br">
        <button class="btn btn-primary" :disabled="starting || session.status === 'running'" @click="enterSession">
          {{ starting ? '开启中…' : '进入遥操作' }}
        </button>
        <button class="btn" :disabled="stopping || session.status !== 'running'" @click="exitSession">退出</button>
        <button class="btn" :disabled="starting || stopping || session.status !== 'running'" @click="resetSession">一键复位</button>
        <select v-model="robot" class="sel" :disabled="session.status === 'running'" title="机型(会话运行中不可切)">
          <option value="b2">B2</option>
          <option value="go2">Go2</option>
        </select>
      </div>

      <!-- 软围栏告警(粘滞至脱离边界) -->
      <div v-if="fenceWarn" class="fence-banner"><Icon name="warn" class="inline" />软围栏:已到场地边界,朝外指令被钳制(黄色方框)</div>

      <!-- 未开会话时的引导 -->
      <div v-if="session.status !== 'running'" class="enter-overlay">
        <div class="enter-card">
          <h2>狗端手柄遥操作</h2>
          <p>手柄(FPS 语义默认)或键盘 WASD+方向键。进入后:后端拉起 velocity 网关+部署三维指令策略(MuJoCo 实况)。</p>
          <p class="enter-tip">安全兜底:断连零速 · 500ms 超时回零 · 软围栏 4m · Esc 一键退出</p>
          <button class="btn btn-primary btn-lg" :disabled="starting" @click="enterSession">
            {{ starting ? '开启中…(拉起网关+部署策略)' : '进入遥操作' }}
          </button>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.teleop-view {
  /* .content(flex 链定高+24px padding)内 fitting:100vh 会把底部 HUD 压出视口(视觉验收实锤) */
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
.hud .sel {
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
.hud-dim {
  color: var(--text-secondary);
}
.hud-legend {
  background: var(--bg-hud);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 6px 10px;
  color: var(--text-secondary);
  line-height: 1.7;
  max-width: 420px;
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
  max-width: 460px;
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
.sel {
  background: var(--bg-panel);
  color: var(--text-primary);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 4px 8px;
}
.btn-ghost {
  background: transparent;
  border-color: var(--border);
  color: var(--text-secondary);
}
</style>

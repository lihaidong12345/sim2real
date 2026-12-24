/**
 * 票89 手柄采集库:浏览器 Gamepad API(rAF 轮询,81 调研口径)+ 键盘统一兜底
 * → 归一化速度指令 {vx, vy, vz, wyaw}。
 *
 * - 适配域钳幅(票22 cmds.py 适配域,前后端双钳:前端管手感,后端权威):
 *   vx [0,1](无负向,拉后退=回零)、vy ±0.4、wyaw ±0.6 rad/s;
 *   票94 无人机:vz ±1.5 m/s(机体系升降,狗端恒 0)。
 * - 径向死区 0.12(圆形,非逐轴)+ 外死区 0.95 + γ1.6 响应曲线 + 漂移偏置扣除;
 * - 指令低通(时间常数 0.2s,81 报告:消 cmd 台阶,策略训练时 cmd 逐回合恒定);
 * - 映射(票82 react 定案):FPS=默认(左摇杆移动 vx/vy,右摇杆视角 wyaw);
 *   Mode2=专业档(真实遥控器美标布局换算到地面:左摇杆 上下=vx 左右=wyaw,右摇杆 左右=vy);
 *   票94 无人机:FPS=左摇杆 vx/vy+右摇杆 wyaw+RT/LT 升降;Mode2=左摇杆 vz(油门)+wyaw、
 *   右摇杆 vx/vy(美标姿态杆);
 * - 键盘兜底:双平台同款 WASD 移动+←→ 转向;狗 S=停止(域无负向);机 Q/E 升降(82 原型)。
 */
import { isInputControl } from '@/lib/keyboard'

export type TeleopMapping = 'fps' | 'mode2'
export type TeleopPlatform = 'dog' | 'drone'

/** 速度指令适配域(票22 cmds.py CMD_LOW/HIGH;票94 机 vz 演示包络;后端权威钳幅)。 */
export const CMD_DOMAIN = {
  vx: [0.0, 1.0],
  vy: [-0.4, 0.4],
  vz: [-1.5, 1.5],
  wyaw: [-0.6, 0.6],
} as const

/** 无人机端包络(mavsdk_io.py 票94 MAN_VEL_MAX/MAN_YAWRATE_MAX 同源,桥内权威再钳)。 */
export const DRONE_DOMAIN = {
  vx: [-2.0, 2.0],
  vy: [-2.0, 2.0],
  vz: [-1.5, 1.5],
  wyaw: [-1.0, 1.0],
} as const

export interface TeleopCmd {
  vx: number
  vy: number
  vz: number
  wyaw: number
}

/** 零速指令(票89 收编:4 处字面量归一)。使用处均随后 mutate 字段,必须展开为新对象,不得共享引用。 */
const ZERO_CMD: TeleopCmd = { vx: 0, vy: 0, vz: 0, wyaw: 0 }

export interface TeleopInputState {
  gamepadConnected: boolean
  gamepadId: string
  /** W3C standard mapping 才可信(81 调研);false=按键/轴可能错位,UI 提示降级 */
  mappingStandard: boolean
  /** 本拍指令实际来源(gamepad 优先;无手柄时键盘兜底) */
  source: 'gamepad' | 'keyboard' | 'none'
  /** 低通后的输出指令(发送/显示用) */
  cmd: TeleopCmd
  /** 边沿事件(消费后自动清除):Start=会话进出,A=启停预留(81:狗 A=启停,后续接) */
  startEdge: boolean
  aEdge: boolean
}

const DEADZONE_INNER = 0.12
const DEADZONE_OUTER = 0.95
const GAMMA = 1.6
const LOWPASS_TAU_S = 0.2

/** 径向死区+重映射:m=(m−dz)/(1−dz) 消台阶;外死区钳满(磨损摇杆)。返回双轴数组。 */
export function radialDeadzone(x: number, y: number): [number, number] {
  const mag = Math.hypot(x, y)
  if (mag <= DEADZONE_INNER) return [0, 0]
  const clamped = Math.min(mag, DEADZONE_OUTER)
  const scaled = (clamped - DEADZONE_INNER) / (DEADZONE_OUTER - DEADZONE_INNER)
  const k = scaled / mag
  return [x * k, y * k]
}

/** γ 响应曲线:中心精细、边缘全速。入参须已死区映射到 [0,1](幅值)。 */
export function applyGamma(v: number): number {
  return Math.sign(v) * Math.pow(Math.abs(v), GAMMA)
}

/** 适配域钳幅(与后端一致:狗=票22 域,机=票94 包络)。platform 缺省 dog=旧口径不变。 */
export function clampCmd(cmd: TeleopCmd, platform: TeleopPlatform = 'dog'): TeleopCmd {
  const dom = platform === 'drone' ? DRONE_DOMAIN : CMD_DOMAIN
  return {
    vx: Math.min(dom.vx[1], Math.max(dom.vx[0], cmd.vx)),
    vy: Math.min(dom.vy[1], Math.max(dom.vy[0], cmd.vy)),
    vz: Math.min(dom.vz[1], Math.max(dom.vz[0], cmd.vz)),
    wyaw: Math.min(dom.wyaw[1], Math.max(dom.wyaw[0], cmd.wyaw)),
  }
}

/** 一阶低通(时间常数 τ):α=dt/(τ+dt)。 */
export function lowpassCmd(cur: TeleopCmd, target: TeleopCmd, dt: number): TeleopCmd {
  const a = dt / (LOWPASS_TAU_S + dt)
  return {
    vx: cur.vx + (target.vx - cur.vx) * a,
    vy: cur.vy + (target.vy - cur.vy) * a,
    vz: cur.vz + (target.vz - cur.vz) * a,
    wyaw: cur.wyaw + (target.wyaw - cur.wyaw) * a,
  }
}

/** 摇杆双轴 → 单位轴值 [−1,1](径向死区+重映射+γ,含方向:上推=−1)。 */
function axisUnit(x: number, y: number): [number, number] {
  const [dx, dy] = radialDeadzone(x, y)
  return [applyGamma(dx), applyGamma(dy)]
}

/** 摇杆 x → 单位轴值(单轴也走径向死区,同口径)。 */
function axisUnitX(x: number): number {
  return axisUnit(x, 0)[0]
}

/** 扳机模拟量(0..1)→ ±轴值:小死区+线性(RT=升,LT=降;票82 RT/LT 升降定案)。 */
function triggerAxis(rt: number, lt: number): number {
  const dz = 0.08
  const up = rt > dz ? (rt - dz) / (1 - dz) : 0
  const dn = lt > dz ? (lt - dz) / (1 - dz) : 0
  return up - dn
}

/** 游戏手柄原始读数 → 目标指令(按映射档+平台;单位轴值×域幅)。 */
export function gamepadToCmd(gp: Gamepad, mapping: TeleopMapping, bias: number[],
                             platform: TeleopPlatform = 'dog'): TeleopCmd {
  const ax = (i: number) => (gp.axes[i] ?? 0) - (bias[i] ?? 0)
  if (platform === 'drone') {
    const trig = triggerAxis(gp.buttons[7]?.value ?? 0, gp.buttons[6]?.value ?? 0)
    if (mapping === 'mode2') {
      // 专业档(真遥控器美标):左摇杆 上下=vz(油门,上推=升) 左右=wyaw;右摇杆 前/侧=vx/vy(姿态杆,域对称可后退)
      // 票94 修复轮三:左摇杆横轴此前漏读(axisUnit(0, ax(1)) 只取纵轴,lx 恒 0=wyaw 恒 0
      // 转向死)——横轴单独走 axisUnitX(与右摇杆 wyaw 同口径),狗 Mode2 同雷同修
      const [, ly] = axisUnit(0, ax(1))
      const [rx, ry] = axisUnit(ax(2), ax(3))
      return clampCmd({
        vx: -ry * DRONE_DOMAIN.vx[1],
        vy: rx * DRONE_DOMAIN.vy[1],
        vz: -ly * DRONE_DOMAIN.vz[1],
        wyaw: axisUnitX(ax(0)) * DRONE_DOMAIN.wyaw[1],
      }, 'drone')
    }
    // FPS(默认):左摇杆=移动(vx/vy),右摇杆 X=wyaw,RT/LT=升降
    const [dx, dy] = axisUnit(ax(0), ax(1))
    return clampCmd({
      vx: Math.max(0, -dy) * DRONE_DOMAIN.vx[1],
      vy: dx * DRONE_DOMAIN.vy[1],
      vz: trig * DRONE_DOMAIN.vz[1],
      wyaw: axisUnitX(ax(2)) * DRONE_DOMAIN.wyaw[1],
    }, 'drone')
  }
  if (mapping === 'mode2') {
    // 专业档(遥控器美标换算到地面):左摇杆 上下=vx(油门→前进) 左右=wyaw(偏航);右摇杆 左右=vy(横滚→侧移)
    // 票94 修复轮三:左摇杆横轴此前漏读=wyaw 恒 0(转向死),与机 Mode2 同修——狗 FPS(默认)
    // 路径不动,Mode2 恢复票89 文档语义
    const [, ly] = axisUnit(0, ax(1))
    return clampCmd({
      vx: Math.max(0, -ly) * CMD_DOMAIN.vx[1],
      vy: axisUnitX(ax(2)) * CMD_DOMAIN.vy[1],
      vz: 0,
      wyaw: axisUnitX(ax(0)) * CMD_DOMAIN.wyaw[1],
    })
  }
  // FPS(默认):左摇杆=移动(上=前进,左右=侧移),右摇杆 X=视角(wyaw)
  const [dx, dy] = axisUnit(ax(0), ax(1))
  return clampCmd({
    vx: Math.max(0, -dy) * CMD_DOMAIN.vx[1],
    vy: dx * CMD_DOMAIN.vy[1],
    vz: 0,
    wyaw: axisUnitX(ax(2)) * CMD_DOMAIN.wyaw[1],
  })
}

/** 键盘状态 → 目标指令(狗=票89 口径不变;机=82 原型 Q/E 升降,域对称可后退)。 */
export function keyboardToCmd(keys: Set<string>, platform: TeleopPlatform = 'dog'): TeleopCmd {
  const cmd: TeleopCmd = { ...ZERO_CMD }
  if (keys.has('KeyW')) cmd.vx = 1.0
  if (keys.has('KeyS')) cmd.vx = platform === 'drone' ? -1.0 : CMD_DOMAIN.vx[0] // 狗:域无负向=停止(票22)
  if (keys.has('KeyA')) cmd.vy = platform === 'drone' ? -1.0 : CMD_DOMAIN.vy[0]
  if (keys.has('KeyD')) cmd.vy = platform === 'drone' ? 1.0 : CMD_DOMAIN.vy[1]
  if (platform === 'drone') {
    if (keys.has('KeyQ')) cmd.vz = 1.0  // 单位值经 clampCmd 放大到域幅
    if (keys.has('KeyE')) cmd.vz = -1.0
  }
  if (keys.has('ArrowLeft')) cmd.wyaw = -CMD_DOMAIN.wyaw[1]
  if (keys.has('ArrowRight')) cmd.wyaw = CMD_DOMAIN.wyaw[1]
  return clampCmd(cmd, platform)
}

export class TeleopInput {
  mapping: TeleopMapping = 'fps'
  /** 票94:指令平台(狗=域钳票22/机=包络钳+vz 轴);狗端恒 vz=0 零回归。 */
  platform: TeleopPlatform = 'dog'
  private keys = new Set<string>()
  private raf = 0
  private lastT = 0
  private cur: TeleopCmd = { ...ZERO_CMD }
  private state: TeleopInputState = {
    gamepadConnected: false,
    gamepadId: '',
    mappingStandard: true,
    source: 'none',
    cmd: { ...ZERO_CMD },
    startEdge: false,
    aEdge: false,
  }
  /** 漂移偏置:连接后首次采样(静息轴值)。 */
  private bias: number[] = []
  private biasCaptured = false
  private prevStart = false
  private prevA = false
  private prevHadGamepad = false
  private listening = false

  start(): void {
    if (!this.listening) {
      window.addEventListener('keydown', this.onKeyDown)
      window.addEventListener('keyup', this.onKeyUp)
      window.addEventListener('blur', this.onBlur)
      this.listening = true
    }
    this.lastT = performance.now()
    const step = (now: number) => {
      const dt = Math.min(0.1, (now - this.lastT) / 1000)
      this.lastT = now
      this.poll(dt)
      this.raf = requestAnimationFrame(step)
    }
    this.raf = requestAnimationFrame(step)
  }

  stop(): void {
    cancelAnimationFrame(this.raf)
    if (this.listening) {
      window.removeEventListener('keydown', this.onKeyDown)
      window.removeEventListener('keyup', this.onKeyUp)
      window.removeEventListener('blur', this.onBlur)
      this.listening = false
    }
  }

  private onKeyDown = (e: KeyboardEvent) => {
    if (isInputControl(e.target)) return // 在输入框里打字:按键留给输入框,不进指令流
    if (e.code.startsWith('Arrow')) e.preventDefault()
    this.keys.add(e.code)
  }
  // keyup 不过滤:按下后焦点才移进输入框的键,松开时必须能清掉,否则指令卡住
  private onKeyUp = (e: KeyboardEvent) => this.keys.delete(e.code)
  private onBlur = () => {
    this.keys.clear() // 页面失焦:键盘态清零(rAF 后台暂停由后端看门狗兜底,81 调研)
  }

  private poll(dt: number): void {
    const pads = navigator.getGamepads ? navigator.getGamepads() : []
    let gp: Gamepad | null = null
    for (const p of pads) {
      if (p && p.connected) {
        gp = p
        break
      }
    }
    if (gp && !this.biasCaptured) {
      // 静息偏置:连接后首拍采样(漂移扣除,81 惯例)
      this.bias = [...gp.axes].map((v) => (Math.abs(v) < DEADZONE_INNER ? v : 0))
      this.biasCaptured = true
    }
    if (!gp) this.biasCaptured = false

    let target: TeleopCmd
    if (gp) {
      // 断连即时零速(81:前端层兜底要「立即」——不等 0.2s 低通衰减):上一拍还连着、这一拍没了
      if (!this.state.gamepadConnected && this.prevHadGamepad) this.cur = { ...ZERO_CMD }
      this.prevHadGamepad = true
      target = gamepadToCmd(gp, this.mapping, this.bias, this.platform)
      this.state.source = 'gamepad'
      this.state.gamepadConnected = true
      this.state.gamepadId = gp.id
      this.state.mappingStandard = gp.mapping === 'standard'
      const start = !!gp.buttons[9]?.pressed
      const a = !!gp.buttons[0]?.pressed
      this.state.startEdge = start && !this.prevStart
      this.state.aEdge = a && !this.prevA
      this.prevStart = start
      this.prevA = a
    } else {
      this.prevHadGamepad = false
      target = keyboardToCmd(this.keys, this.platform)
      this.state.source = this.keys.size ? 'keyboard' : 'none'
      this.state.gamepadConnected = false
      this.state.gamepadId = ''
      this.state.mappingStandard = true
      this.state.startEdge = false
      this.state.aEdge = false
    }
    this.cur = lowpassCmd(this.cur, target, dt)
    this.state.cmd = clampCmd(this.cur, this.platform)
  }

  /** 当前低通指令(不消费边沿)——WS keepalive 发送路径用;read() 留给渲染循环消费边沿。 */
  currentCmd(): TeleopCmd {
    return { ...this.state.cmd }
  }

  /** 当前帧状态(边沿读后即清)。 */
  read(): TeleopInputState {
    const s = { ...this.state, cmd: { ...this.state.cmd }, startEdge: this.state.startEdge, aEdge: this.state.aEdge }
    this.state.startEdge = false
    this.state.aEdge = false
    return s
  }
}

/** 遥测数据接口（票据 07 协议）：后端 GPS→ENU 后的米制局部坐标。 */
export interface Enu {
  e: number
  n: number
  u: number
}

export interface TelemetrySample {
  t: number
  kind: 'drone'
  pos: Enu
  phase: string
  raw: { lat: number; lon: number; alt: number }
  /** 票67：本地系 trace（m2b/m3，原点=出生点）的出生点世界系 ENU——场景绘制前
   * 须加此平移；缺省/null（走廊、世界系 trace）零补偿不回退。 */
  spawn_enu?: [number, number, number] | null
  /** 票68：新轨迹实例（接力段）首样本——前端轨迹断线+机体 snap，不与上一实例直连。 */
  seg_break?: boolean
}

export interface ReplayData {
  origin: { lat: number; lon: number; alt: number }
  count: number
  stride: number
  /** 票67：同 TelemetrySample.spawn_enu（回放整轨一个出生点=拼接帧原点段）。 */
  spawn_enu?: [number, number, number] | null
  samples: Array<{ t: number; pos: Enu; phase: string; seg_break?: boolean }>
}

/** 票67：本地系轨迹出生平移（m2b/m3 trace 原点=出生点=拼接帧原点段）。
 * 后端随实时样本/回放载荷下发 spawn_enu（出生点**世界系** ENU），场景绘制前加此
 * 平移后 enuToScene 纯换轴即落位；null/缺省（走廊、世界系 trace）零补偿不回退。
 * Monitor/Replay 两视图共用本模块实现，ENU→场景契约单源。 */
export type SpawnOffset = { e: number; n: number; u: number } | null

export function spawnOffsetFrom(v: [number, number, number] | null | undefined): SpawnOffset {
  return v ? { e: v[0], n: v[1], u: v[2] } : null
}

export function withSpawnOffset(p: Enu, off: SpawnOffset): Enu {
  return off ? { e: p.e + off.e, n: p.n + off.n, u: p.u + off.u } : p
}

/** 订阅运行中任务的实时遥测（最新值节流）；返回关闭函数。 */
export function subscribeTelemetry(
  taskId: string,
  onSample: (s: TelemetrySample) => void,
  onStatus?: (connected: boolean) => void,
): () => void {
  let ws: WebSocket | null = null
  let closed = false
  let retry = 0

  function connect() {
    if (closed) return
    ws = new WebSocket(`/ws/tasks/${taskId}/telemetry`)
    ws.onopen = () => {
      retry = 0
      onStatus?.(true)
    }
    ws.onmessage = (ev) => {
      const data = JSON.parse(ev.data as string)
      if (data.type === 'telemetry') onSample(data.sample as TelemetrySample)
    }
    ws.onclose = () => {
      onStatus?.(false)
      if (!closed) {
        const delay = Math.min(1000 * 2 ** retry, 8000)
        retry += 1
        setTimeout(connect, delay)
      }
    }
  }

  connect()
  return () => {
    closed = true
    ws?.close()
  }
}

/** 线性插值器：RAF 每帧向最新目标位姿靠拢（低通平滑）。 */
export function createLerper(alpha = 0.12) {
  const current: Enu = { e: 0, n: 0, u: 0 }
  let has = false
  return {
    target(s: TelemetrySample) {
      if (!has) {
        current.e = s.pos.e
        current.n = s.pos.n
        current.u = s.pos.u
        has = true
      }
    },
    step(): Enu {
      return current
    },
    advance(target: Enu) {
      current.e += (target.e - current.e) * alpha
      current.n += (target.n - current.n) * alpha
      current.u += (target.u - current.u) * alpha
      return current
    },
    reset(p: Enu) {
      current.e = p.e
      current.n = p.n
      current.u = p.u
      has = true
    },
  }
}

/**
 * 位置野值护栏（票34，票据 32 SPD 同口径）：>60m/s 的样本间位置跳变按野值丢弃，
 * 机体原地保持——历史 trace 存在计程仪野值段（t24 hotel climb 段 345m 跳变），
 * 未加护栏时回放/监控机体被拖出场景。实时链路真实飞行远低于该阈值，不受影响。
 */
export class PosGuard {
  private prev: Enu | null = null
  private prevT = 0

  /** 返回 false = 该样本为野值，调用方应跳过（不推进位置/轨迹）。 */
  accept(t: number, pos: Enu): boolean {
    if (!this.prev) {
      this.prev = { ...pos }
      this.prevT = t
      return true
    }
    const dt = t - this.prevT
    if (dt > 0.02) {
      const v = Math.hypot(pos.e - this.prev.e, pos.n - this.prev.n, pos.u - this.prev.u) / dt
      if (v > 60) return false
    }
    this.prev = { ...pos }
    this.prevT = t
    return true
  }

  reset() {
    this.prev = null
    this.prevT = 0
  }
}

/** 票95 刀2:订阅任务事件流(/ws/tasks/{id}/stream,状态/日志/进度/自定义事件全透传)。
 *  返回关闭函数;断线不自动重连(监控页场景:拍摄触发随任务生命周期,断线重开页即可)。 */
export function subscribeTaskStream(
  taskId: string,
  onEvent: (ev: { seq: number; type: string; payload?: Record<string, unknown> }) => void,
): () => void {
  const ws = new WebSocket(`/ws/tasks/${taskId}/stream`)
  ws.onmessage = (ev) => {
    try {
      const data = JSON.parse(ev.data as string)
      if (data && typeof data.type === 'string' && data.type !== 'task.snapshot' && data.type !== 'replay.done')
        onEvent(data)
    } catch { /* 非 JSON 心跳忽略 */ }
  }
  return () => ws.close()
}

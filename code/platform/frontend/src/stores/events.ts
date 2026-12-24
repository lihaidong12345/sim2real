import { defineStore } from 'pinia'
import { api, type EventDTO } from '@/api/client'
import { useTaskStore } from '@/stores/tasks'

/* 票 192：连接句柄入模块级（store 单一所有权；不入 pinia state——WS 对象免响应式代理）。
 * start() 幂等守卫 + 重连环唯一化都以此为准。 */
let socket: WebSocket | null = null
let reconnectTimer: number | undefined
let starting = false

/**
 * 全局事件流（票据 11）：/ws/events?last_event_id=N
 * 连接即回放历史（重建日志/状态），随后实时事件；seq 单调去重；断线指数退避重连。
 * 票 192 方向 B：全局单连接正源——唯一 start 调用方收敛为 App 外壳（挂载一次），
 * 视图零 start；页间导航不再累积连接。守卫兜未来新增调用方。
 */
export const useEventStore = defineStore('events', {
  state: () => ({
    lastEventId: 0,
    connected: false,
    retry: 0,
    /* 票 106 P2-4 通知铃铛数据源：全局事件流真实事件环形缓冲（cap 30，新在前）。
     * 文本从 payload 启发式提取（message/path），未匹配则空——铃铛面板兜底显示事件类型。 */
    recent: [] as Array<{ seq: number; type: string; taskId: string | null; text: string; at: string }>,
    unread: 0,
  }),
  getters: {
    /** 铃铛标题用：连接态只读别名。 */
    connectedOk: (state) => state.connected,
  },
  actions: {
    /** 铃铛面板打开时调用：清零未读。 */
    markRead() {
      this.unread = 0
    },
    _pushRecent(data: { seq: number; type: string; task_id: string | null; payload?: Record<string, unknown>; created_at?: string | null }) {
      const p = data.payload ?? {}
      const text = typeof p.message === 'string' ? p.message : typeof p.path === 'string' ? p.path : ''
      this.recent.unshift({
        seq: data.seq,
        type: data.type,
        taskId: data.task_id,
        text,
        at: data.created_at ?? new Date().toISOString(),
      })
      if (this.recent.length > 30) this.recent.length = 30
      this.unread += 1
    },
    async start() {
      // 票 192：幂等守卫——已有连接/重连在途/订阅在途直接 return（旧 start 无条件
      // 新开 WS 不关旧连接=页间导航累积病灶）。
      if (socket || reconnectTimer !== undefined || starting) return
      starting = true
      // 票据 41：冷启动先取当前最大 seq，从「现在」订阅——不再全量回放 9 万条历史事件
      // （重连回放语义保留：断线后仍从已收到的 lastEventId 续传）。历史日志改由任务详情按需拉取。
      try {
        this.lastEventId = (await api.getLatestEventSeq()).seq
      } catch {
        this.lastEventId = 0
      } finally {
        starting = false
      }
      this._connect()
    },
    _connect() {
      const tasks = useTaskStore()
      const ws = new WebSocket(`/ws/events?last_event_id=${this.lastEventId}`)
      socket = ws
      ws.onopen = () => {
        this.connected = true
        this.retry = 0
      }
      ws.onmessage = (ev) => {
        const data = JSON.parse(ev.data as string) as EventDTO & { type: string }
        if (data.type === 'replay.done') return
        if (typeof data.seq !== 'number') return
        if (data.seq <= this.lastEventId) return // 按 seq 单调去重（重连回放会重叠）
        this.lastEventId = data.seq
        this._pushRecent(data)
        tasks.applyEvent(data)
      }
      ws.onclose = () => {
        if (socket === ws) socket = null
        this.connected = false
        const delay = Math.min(1000 * 2 ** this.retry, 15_000)
        this.retry += 1
        // 票 192：重连环唯一化——单 timer 句柄，与 start() 守卫同源（旧实现每连接各挂
        // 一套退避重连环，多连接时连环翻倍）。
        reconnectTimer = window.setTimeout(() => {
          reconnectTimer = undefined
          this._connect()
        }, delay)
      }
    },
  },
})

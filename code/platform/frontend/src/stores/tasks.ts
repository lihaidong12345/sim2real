import { defineStore } from 'pinia'
import { api, type TaskDTO, type EventDTO, type ArtifactDTO } from '@/api/client'

export interface LogLine {
  seq: number
  level: string
  message: string
  ts: string
}

export interface ArtifactLine {
  path: string
  size: number
}

interface TaskEntry {
  task: TaskDTO
  logs: LogLine[]
  artifacts: ArtifactLine[]
}

const LOG_CAP = 500

function formatTs(iso: string | null | undefined): string {
  if (!iso) return ''
  const d = new Date(iso)
  if (Number.isNaN(d.getTime())) return ''
  const pad = (n: number) => String(n).padStart(2, '0')
  return `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}`
}

export const useTaskStore = defineStore('tasks', {
  state: () => ({
    entries: {} as Record<string, TaskEntry>,
    order: [] as string[], // created_at 倒序由后端保证；WS 增量插入时保持近似
    selectedId: null as string | null,
    loaded: false,
    loadedLimit: 0, // 票 192：已拉取的列表窗口量级（grow-only 升格判据）
    pendingEvents: {} as Record<string, EventDTO[]>, // 条目未建时缓冲事件（WS 回放先于 REST 列表到达的场景）
    fetchingTask: {} as Record<string, boolean>, // 在途 getTask 去重（票据 41：避免回放窗口每事件一发请求）
    loadedLogs: {} as Record<string, boolean>, // 详情日志按需拉取标记（票据 41）
  }),
  getters: {
    list(state): TaskDTO[] {
      // 展示序 = created_at 倒序。order 数组只是成员索引：/ws/events 全量回放会无序注入
      // 历史任务（putTask 一律置顶），不可作展示序（票据 30 冒烟实锤：最新任务被历史任务压到底部）
      return state.order
        .map((id) => state.entries[id]?.task)
        .filter((t): t is TaskDTO => Boolean(t))
        .sort((a, b) => (b.created_at ?? '').localeCompare(a.created_at ?? ''))
    },
    selected(state): TaskEntry | null {
      return state.selectedId ? (state.entries[state.selectedId] ?? null) : null
    },
  },
  actions: {
    async initialLoad(limit?: number) {
      // 票 192 方向 B 顺手面：正源式收敛——REST 全量只作冷启动底座，页间导航零重复
      // 拉取；窗口量级 grow-only（监控页 200 升格，已拉满档的调用直接跳过），增量
      // 状态推进全走 /ws/events 单连接。拉取失败 loaded 不置位=下页挂载可重试。
      const want = limit ?? 50
      if (this.loaded && this.loadedLimit >= want) return
      const tasks = await api.listTasks(want)
      for (const task of tasks) this.putTask(task)
      // 票据 41：历史日志不再靠 /ws/events 全量回放重建（9 万条事件洪泛致首开卡死），
      // 改为任务详情 select() 时按需拉取（loadLogs）
      this.loaded = true
      this.loadedLimit = want
    },
    putTask(task: TaskDTO) {
      const existing = this.entries[task.id]
      if (!existing) {
        this.entries[task.id] = { task, logs: [], artifacts: [] }
        this.order.unshift(task.id)
        const pending = this.pendingEvents[task.id]
        if (pending) {
          delete this.pendingEvents[task.id]
          delete this.fetchingTask[task.id]
          for (const e of pending) this.applyEvent(e)
        }
        return
      }
      // 状态不回退：POST 响应/REST 快照可能与 WS 事件竞速
      //（后到的 queued 快照不得覆盖 running/done 等已推进状态，见票据 12 冒烟记录）
      const TERMINAL = ["done", "failed", "cancelled"]
      const stale =
        (TERMINAL.includes(existing.task.status) && !TERMINAL.includes(task.status)) ||
        (task.status === "queued" && existing.task.status !== "queued")
      if (stale) {
        task = { ...task, status: existing.task.status, progress: Math.max(task.progress, existing.task.progress) }
      }
      existing.task = task
    },
    applyEvent(event: EventDTO) {
      if (!event.task_id) return
      const entry = this.entries[event.task_id]
      if (!entry) {
        // 条目未建：缓冲事件并补拉任务详情（在途去重——回放/洪泛窗口不再每事件一发请求）
        const taskId = event.task_id
        this.pendingEvents[taskId] = [...(this.pendingEvents[taskId] ?? []), event]
        if (this.fetchingTask[taskId]) return
        this.fetchingTask[taskId] = true
        void api
          .getTask(taskId)
          .then((t) => this.putTask(t))
          .catch(() => {
            delete this.pendingEvents[taskId]
          })
          .finally(() => {
            delete this.fetchingTask[taskId]
          })
        return
      }
      const task = entry.task
      switch (event.type) {
        case 'task.state': {
          task.status = (event.payload as { to: TaskDTO['status'] }).to
          if (task.status === 'done') task.progress = 100
          const error = (event.payload as { error?: string }).error
          if (error) task.error = error
          break
        }
        case 'task.progress': {
          task.progress = (event.payload as { progress: number }).progress
          break
        }
        case 'task.log': {
          const p = event.payload as { level: string; message: string }
          // seq 单调去重：详情按需拉取与实时流/缓冲回放竞速时不得重复入栈（票据 41）
          if (entry.logs.length && event.seq <= entry.logs[entry.logs.length - 1].seq) break
          entry.logs.push({ seq: event.seq, level: p.level, message: p.message, ts: formatTs(event.created_at) })
          if (entry.logs.length > LOG_CAP) entry.logs.splice(0, entry.logs.length - LOG_CAP)
          break
        }
        case 'task.artifact': {
          const p = event.payload as { path: string; size: number }
          if (!entry.artifacts.some((a) => a.path === p.path)) {
            entry.artifacts.push({ path: p.path, size: p.size })
          }
          break
        }
      }
    },
    select(id: string | null) {
      this.selectedId = id
      if (id) {
        void this.loadArtifacts(id)
        void this.loadLogs(id) // 票据 41：历史日志按需拉取（冷启动不再全量回放）
      }
    },
    async loadLogs(id: string) {
      const entry = this.entries[id]
      if (!entry || this.loadedLogs[id]) return
      this.loadedLogs[id] = true
      try {
        const afterSeq = entry.logs.length ? entry.logs[entry.logs.length - 1].seq : 0
        const rows: EventDTO[] = await api.getTaskEvents(id, afterSeq)
        const cur = this.entries[id]
        if (!cur) return
        for (const e of rows) this.applyEvent(e)
      } catch {
        this.loadedLogs[id] = false // 拉取失败允许重试
      }
    },
    async loadArtifacts(id: string) {
      // REST 兜底对齐（WS 实时之外的重连/刷新场景）
      try {
        const rows: ArtifactDTO[] = await api.getArtifacts(id)
        const entry = this.entries[id]
        if (!entry) return
        entry.artifacts = rows.map((r) => ({ path: r.path, size: r.meta?.size ?? 0 }))
      } catch {
        /* 列表失败不打断界面（WS 事件流仍在） */
      }
    },
  },
})

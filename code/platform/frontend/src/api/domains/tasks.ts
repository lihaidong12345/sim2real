/** 任务域：/api/tasks*（列表/详情/创建/取消/产物/遥测回放/事件）。契约见票据 08。 */
import { request } from '../http'

export interface TaskDTO {
  id: string
  kind: string
  name: string
  status: 'queued' | 'running' | 'paused' | 'done' | 'failed' | 'cancelled'
  progress: number
  params: Record<string, unknown>
  resource_tokens: string[]
  error: string | null
  device_id: string | null
  device_name: string | null
  created_at: string | null
  started_at: string | null
  finished_at: string | null
}

export interface EventDTO {
  seq: number
  task_id: string | null
  type: string
  payload: Record<string, unknown>
  created_at?: string | null
}

export interface ArtifactDTO {
  id: number
  kind: string
  path: string
  meta: { size?: number } & Record<string, unknown>
  created_at: string | null
}

export interface TelemetryReplay {
  origin: { lat: number; lon: number; alt: number }
  count: number
  stride: number
  /** 票67：本地系 trace（m2b/m3）的出生点世界系 ENU；null=走廊/世界系零补偿。 */
  spawn_enu: [number, number, number] | null
  samples: Array<{ t: number; pos: { e: number; n: number; u: number }; phase: string; seg_break?: boolean }>
}

export const tasksApi = {
  listTasks(limit = 50): Promise<TaskDTO[]> {
    return request(`/api/tasks?limit=${limit}`)
  },
  getTask(id: string): Promise<TaskDTO> {
    return request(`/api/tasks/${id}`)
  },
  createTask(body: {
    kind: string
    name: string
    params: Record<string, unknown>
    tokens: string[]
    device_id?: string | null
  }): Promise<TaskDTO> {
    return request('/api/tasks', { method: 'POST', body: JSON.stringify(body) })
  },
  cancelTask(id: string): Promise<TaskDTO> {
    return request(`/api/tasks/${id}/cancel`, { method: 'POST' })
  },
  getArtifacts(id: string): Promise<ArtifactDTO[]> {
    return request(`/api/tasks/${id}/artifacts`)
  },
  getTelemetry(id: string): Promise<TelemetryReplay> {
    return request(`/api/tasks/${id}/telemetry`)
  },
  getTaskEvents(id: string, afterSeq = 0): Promise<EventDTO[]> {
    return request(`/api/tasks/${id}/events?after_seq=${afterSeq}`)
  },
  getLatestEventSeq(): Promise<{ seq: number }> {
    return request('/api/events/latest')
  },
}

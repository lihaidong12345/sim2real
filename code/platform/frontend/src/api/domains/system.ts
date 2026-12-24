/** 系统域：/api/system/*（健康/资源采样/算力队列）。 */
import { request } from '../http'

export interface ResourceSampleDTO {
  cpu_pct: number
  cores: number
  ram: { used_gb: number; total_gb: number; pct: number }
  disk: { drive: string; used_gb: number; total_gb: number; pct: number }
  gpu: { name: string; util_pct: number; mem_used_mb: number; mem_total_mb: number; temp_c: number } | null
  tokens: Array<{ token: string; held: boolean; task_id: string | null }>
  queued: number
}

export interface QueueDTO {
  tokens: Array<{ token: string; held: boolean; task_id: string | null }>
  tasks: Array<{
    id: string
    kind: string
    name: string
    status: string
    tokens: string[]
    progress: number
    created_at: string | null
  }>
}

export const systemApi = {
  health(): Promise<{ status: string; pg: string }> {
    return request('/api/system/health')
  },
  getResources(): Promise<ResourceSampleDTO> {
    return request('/api/system/resources')
  },
  getQueue(): Promise<QueueDTO> {
    return request('/api/system/queue')
  },
}

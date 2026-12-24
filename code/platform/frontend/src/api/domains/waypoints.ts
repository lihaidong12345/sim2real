/** 航线域：/api/waypoints*（文件 CRUD/校验/自动绕障；票33/62）。 */
import { request } from '../http'

/** 票123：模拟真机验证段结论（真预检全过=pass，任一失败=failed；mode 恒 simulated 明示模拟标）。 */
export interface HilVerify {
  stage: 'hil_verify'
  result: 'pass' | 'failed'
  mode: 'simulated'
  checked: Array<{ check: string; ok: boolean; detail?: string }>
  at: string
}

/** 票120：无人机侧下发记录（票100 §2.2 契约六字段；与狗端 Policy.meta.deploys 语义对称）。 */
export interface DroneDeployRecord {
  artifact_type: 'waypoints' | 'flight_plan'
  name: string
  scene: string | null
  sha256: string
  target: string
  at: string
  note?: string
  /* 票123 真下发：Mock 伴飞机网关(:8422) upload+sha256 对账回执 + 模拟真机验证；下发失败登记照常（ok:false） */
  gateway?: string
  ok?: boolean
  error?: string
  ack?: Record<string, unknown> & { reconciled?: boolean; items?: number; sha256?: string }
  hil_verify?: HilVerify
}

export interface WaypointFileDTO {
  name: string
  size: number
  mtime: number
  scene?: string | null
  /* 票120：additive 下发登记（sidecar deploys.json） */
  deploys?: DroneDeployRecord[]
}

export interface WaypointDetailDTO {
  name: string
  text: string
  stats: {
    n_wp: number
    total_length_m: number
    est_time_s: number
    alt_min_m: number | null
    alt_max_m: number | null
    bounds: { x: [number, number] | null; y: [number, number] | null }
  }
}

/** 票62：自动绕障预览（只算不落盘,编辑器「自动绕障」按钮数据源）。 */
export interface AutoDetourDTO {
  ok: boolean
  applied: boolean
  note: string
  text: string
  wps: Array<[number, number, number]>
  inserted: Array<{ index: number; kind: 'detour' | 'over' | 'entry'; seg: number }>
  problems_before: string[]
  problems_after: string[]
  solutions: Array<{ seg: number; kind: string; added_m: number; chosen: boolean }>
  chosen: { seg: number; kind: string; added_m: number } | null
  capacity: { ok: boolean; error: string | null }
}

export const waypointsApi = {
  listWaypointFiles(): Promise<WaypointFileDTO[]> {
    return request('/api/waypoints')
  },
  getWaypointFile(name: string): Promise<WaypointDetailDTO> {
    return request(`/api/waypoints/${encodeURIComponent(name)}`)
  },
  deleteWaypointFile(name: string): Promise<{ deleted: string }> {
    return request(`/api/waypoints/${encodeURIComponent(name)}`, { method: 'DELETE' })
  },
  autoDetourRoute(text: string, prefer: 'short' | 'detour' | 'over' = 'short'): Promise<AutoDetourDTO> {
    return request('/api/waypoints/auto-detour', { method: 'POST', body: JSON.stringify({ text, prefer }) })
  },
  /** 票123：航线下发 = 登记台账 + 真字节 upload Mock 伴飞机网关(:8422) + sha256 对账 + 模拟真机验证。默认 px4-sitl = mission 上传链路。 */
  deployWaypointFile(name: string, target = 'px4-sitl'): Promise<DroneDeployRecord> {
    return request(`/api/waypoints/${encodeURIComponent(name)}/deploy`, { method: 'POST', body: JSON.stringify({ target }) })
  },
}

/** 3D 建图采集域：/api/mapping/*（票 216「3D 建图采集」模式——与巡检双模式拆分）。 */
import { request } from '../http'
import type { PatrolSceneInfo } from './patrol'

export interface MappingSession {
  /** 三态——running(任务运行)/ended(任务终局、进程存活)/idle(无会话);票 182 同口径。 */
  status: 'running' | 'ended' | 'idle'
  scene: string | null
  /** 采集通道:route=沿线巡游(dog_loop 航点任务)/teleop=遥操作自由巡游(free_roam)。 */
  channel: 'teleop' | 'route' | null
  port: number
  policy: string | null
  lidar3d: Record<string, unknown> | null
  task_id: string | null
  started_at: number | null
  pid: number | null
  state: Record<string, any> | null
}

/** 票 215 定案 5:先验地图保存回执(网关落盘 assets/maps/<scene>/<map_id>/)。 */
export interface SavedMap {
  ok: boolean
  map_id: string
  path: string
  n_points: number
  voxel: number
  md5: string
}

export const mappingApi = {
  mappingScenes(): Promise<{ scenes: PatrolSceneInfo[]; lidar3d_presets: Record<string, Record<string, unknown>> }> {
    return request('/api/mapping/scenes')
  },
  mappingProfiles(): Promise<{ profiles: Array<{ name: string; backend: string; robot: string | null; title: string | null; license: string | null }>; default: string }> {
    return request('/api/mapping/profiles')
  },
  mappingStart(body: {
    scene?: string
    channel?: 'teleop' | 'route'
    lidar3d?: Record<string, unknown> | null
    budget_s?: number | null
    profile?: string | null
    robot?: string
    spawn_enu?: [number, number, number] | null
    route_preset?: string | null
    waypoints?: [number, number][] | null
  }): Promise<MappingSession & { waypoints?: number }> {
    return request('/api/mapping/start', { method: 'POST', body: JSON.stringify(body) })
  },
  mappingStop(): Promise<MappingSession> {
    return request('/api/mapping/stop', { method: 'POST' })
  },
  mappingStatus(): Promise<MappingSession> {
    return request('/api/mapping/status')
  },
  mappingSaveMap(body: { map_id?: string | null; voxel?: number | null } = {}): Promise<SavedMap> {
    return request('/api/mapping/maps/save', { method: 'POST', body: JSON.stringify(body) })
  },
}

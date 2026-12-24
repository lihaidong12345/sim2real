/** 场景先验地图资产域：/api/maps/*（票 215 定案 5 版本化契约;票 216 落地）。 */
import { request } from '../http'

export interface PriorMapSummary {
  scene: string
  map_id: string
  n_points: number | null
  voxel: number | null
  /** 票 215 定案 7:诚实标注强制字段(sim_truth=仿真 3D 建图·非真 SLAM)。 */
  pose_source: string | null
  created_at: string | null
  lidar3d: Record<string, unknown> | null
  n_scans: number | null
  coverage_m2_est: number | null
}

export interface PriorMapPayload {
  scene: string
  map_id: string
  n: number
  unit: 'cm_int16'
  voxel: number
  /** 读取时 ?res= 降采样档(巡检先验层 0.20m);null=原始档。 */
  downsample_res: number | null
  points_b64: string
  pose_source: string
  meta: Record<string, any>
}

export interface TraversabilityComponent {
  id: number
  cells: number
  area_m2: number
  z_median: number
  safe_point: [number, number, number] | null
}

/** 票 218（票 217 定案 1）：2.5D 可通行性代价图（traversability.npz 边车载荷）。 */
export interface TraversabilityPayload {
  scene: string
  map_id: string
  cache_hit: boolean
  nx: number
  ny: number
  res: number
  origin: [number, number]
  layers: number
  unknown_cells: number
  free_cells: number
  lethal_cells: number
  free_area_m2: number
  z_min: number | null
  z_max: number | null
  z_median: number | null
  n_components: number
  recommended_spawn: [number, number, number] | null
  params_hash: string
  components: TraversabilityComponent[]
  layout: string
  state_b64: string
  cost_u8_b64: string
  z_ground_cm_b64: string
}

export const mapsApi = {
  listMaps(scene?: string): Promise<{ maps: PriorMapSummary[] }> {
    const q = scene ? `?scene=${encodeURIComponent(scene)}` : ''
    return request(`/api/maps${q}`)
  },
  getMap(scene: string, mapId: string, res?: number): Promise<PriorMapPayload> {
    const q = res ? `?res=${res}` : ''
    return request(`/api/maps/${encodeURIComponent(scene)}/${encodeURIComponent(mapId)}${q}`)
  },
  getMapTraversability(scene: string, mapId: string, rebuild = false): Promise<TraversabilityPayload> {
    const q = rebuild ? '?rebuild=true' : ''
    return request(`/api/maps/${encodeURIComponent(scene)}/${encodeURIComponent(mapId)}/traversability${q}`)
  },
  deleteMap(scene: string, mapId: string): Promise<{ ok: boolean; deleted: string }> {
    return request(`/api/maps/${encodeURIComponent(scene)}/${encodeURIComponent(mapId)}`, {
      method: 'DELETE',
    })
  },
}

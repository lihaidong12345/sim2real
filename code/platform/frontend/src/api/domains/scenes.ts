/** 场景域：场景资产 / 碰撞清单 / 出生点 / 重建工作区（票50/97/21）。 */
import { request } from '../http'
import type { DroneDeployRecord } from './waypoints'

export interface SceneAssetDTO {
  id: string
  name: string
  source: 'local' | 'upload' | 'procedural' | 'reconstructed'
  path: string | null
  status: string
  meta: {
    renderer?: 'corridor' | 'replica' | 'external'
    glb?: string | null
    mesh_ply?: string
    mesh_bytes?: number
    category?: string
    length_m?: number
    /* 票120：flight_plan.json 在盘标志（扫描注入）+ 下发登记（人工写入，同步保留） */
    flight_plan?: boolean
    deploys?: DroneDeployRecord[]
  } & Record<string, unknown>
  created_at: string | null
}

export interface ReconstructWorkspaceDTO {
  workspace: string
  dataset: string
  ready: boolean
  mesh_faces: number | null
  collision_chunks: number
  imported_scene: string | null
}

/** 票50 碰撞体叠加图层:CoACD 凸包块(保留=part_* 与 shell_*,停用=airfiller_*)。 */
export interface CollisionChunkDTO {
  name: string
  kind: 'kept' | 'airfiller'
  url: string
  size: number
}

export interface CollisionManifestDTO {
  scene: string
  chunks: CollisionChunkDTO[]
  counts: { kept: number; airfiller: number; total: number }
  /** 票52:collision 目录侧车 coacd_report.json 摘要;场景无报告(如 courtyard)为 null。 */
  report: {
    parts: number | null
    kept: number | null
    dropped: number | null
    dropped_volume_m3: number | null
    shell_hulls: number | null
  } | null
}


/** 票189:onboarding 四段门预检结果(catalog.py /api/scenes/{id}/onboard 直连 onboard())。 */
export interface OnboardGateDTO {
  id: string
  name: string
  ok: boolean
  detail: string
}
export interface OnboardReportDTO {
  scene?: string
  pkg?: string
  at?: string
  registered?: boolean
  pass: boolean
  gates: OnboardGateDTO[]
  calibration?: Record<string, unknown>
  recipe?: {
    l0_ground?: { recommended?: string; in_registry?: unknown; agree?: boolean; note?: string }
    cull_ground_hulls?: { recommended?: boolean; in_registry?: unknown; note?: string }
    patrol_plan?: { mode?: string; fallback?: string | null }
    lidar_preset?: Record<string, string>
    policy_note?: string
  } & Record<string, unknown>
  pre_registered?: Record<string, unknown>
}

export const scenesApi = {
  listSceneAssets(): Promise<SceneAssetDTO[]> {
    return request('/api/scene-assets')
  },
  sceneCollisionManifest(scene: string): Promise<CollisionManifestDTO> {
    return request(`/api/scenes/${encodeURIComponent(scene)}/collision-manifest`)
  },
  /** 票97:编辑器拖拽出生点 → 写回 flight_plan+meta 共用源(作业域自动扩界)。 */
  setSceneSpawn(scene: string, e: number, n: number): Promise<{ scene: string; spawn_enu: number[]; operation_domain_enu: { e: number[]; n: number[] } | null }> {
    return request(`/api/scenes/${encodeURIComponent(scene)}/spawn`, { method: 'PUT', body: JSON.stringify({ e, n }) })
  },
  /** 票120：场景 flight_plan 下发登记（纯元数据；m2b/m3 走 OFFBOARD 链，默认 offboard-sitl）。 */
  deployFlightPlan(scene: string, target = 'offboard-sitl'): Promise<DroneDeployRecord> {
    return request(`/api/scenes/${encodeURIComponent(scene)}/flight-plan/deploy`, { method: 'POST', body: JSON.stringify({ target }) })
  },
  listReconstructWorkspaces(): Promise<{ items: ReconstructWorkspaceDTO[] }> {
    return request('/api/reconstruct-workspaces')
  },
  /** 票189:onboarding 四段门预检(缺省只读不落包;write=true 同 CLI --in-place 落包)。 */
  onboardScene(scene: string, write = false): Promise<{ pass: boolean; written: string[]; report: OnboardReportDTO }> {
    return request(`/api/scenes/${encodeURIComponent(scene)}/onboard`, { method: 'POST', body: JSON.stringify({ write }) })
  },
}

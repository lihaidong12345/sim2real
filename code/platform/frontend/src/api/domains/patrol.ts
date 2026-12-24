/** 巡检雷达域：/api/patrol/*（票 118 狗巡检雷达扫描+建图会话）。 */
import { request } from '../http'

export interface SceneSpawnPreset {
  id: string
  label: string
  spawn_enu: [number, number, number]
  route_file?: string
}

export interface StaticObstacleSpec {
  type: 'box' | 'cylinder'
  pos: [number, number] | [number, number, number]
  size: [number, number, number]
  yaw_deg?: number
  label?: string
  ground_z?: number
  center_z?: number
  /** 通道语义（2026-12-02 拆分）：scene=场景固有障碍 proxy（世界真值，工业惯例不作实体
   * 呈现，仅贴地足迹 debug 层）；user=巡检期注入路障（票 217，橙箱语义）。缺省 user。 */
  source?: 'scene' | 'user'
  /** scene 件贴地足迹矩形 [cx, cy, w, h]（世界系轴对齐，与规划致死区同口径的真实障碍单元）。 */
  footprint_rects?: [number, number, number, number][]
}

export interface PatrolNavPlan {
  ok: boolean
  scene: string
  map_id: string
  params_hash?: string
  /** 场景低障碍 proxy overlay 已叠加（旧先验图盲区兜底，2026-12-02 实测修复）。 */
  proxy_overlay?: boolean
  start_enu?: [number, number]
  goals_enu?: [number, number][]
  loop?: boolean
  waypoints_enu?: [number, number][]
  path_enu?: [number, number][]
  n_waypoints?: number
  length_m?: number
  legs?: Array<{ leg: number; goal_index: number; from: [number, number]; to: [number, number]; length_m: number; n_waypoints: number }>
  elapsed_ms?: number
  recommended_spawn?: [number, number, number] | null
  reason_code?: string
  reason?: string
  suggested_spawn?: [number, number, number] | null
  goal_index?: number | null
}

export interface PatrolSession {
  /** 票 182:三态——running(任务运行)/ended(任务终局、进程存活)/idle(无会话)。 */
  status: 'running' | 'ended' | 'idle'
  scene: string | null
  mode: 'loop' | 'coverage' | 'custom' | 'navigate' | null // 票 175:custom; 票 218:navigate
  port: number
  policy: string | null
  lidar: Record<string, unknown> | null
  use_lidar3d?: boolean
  lidar3d?: Record<string, unknown> | null
  map_id?: string | null
  obstacles?: StaticObstacleSpec[]
  task_id: string | null
  started_at: number | null
  pid: number | null
  state: Record<string, any> | null
}

/** 票 175:自定义范围覆盖计划(POST /api/patrol/plan_custom 返回)。 */
export interface PatrolCustomPlan {
  mode: 'serpentine' | 'perimeter'
  /** 票 209:'lawnmower'=D1 形状约束档;null=legacy arc 档(UI 显式选择时后端返回 null)。 */
  shape_mode?: 'v4_traversability' | 'v4_walk' | 'lawnmower' | null
  map_id?: string | null
  /** 场景低障碍 proxy overlay 已叠加（旧先验图盲区兜底，2026-12-02 实测修复）。 */
  proxy_overlay?: boolean
  fallback_reason: string
  waypoints_enu: [number, number][]
  loop: boolean
  polygon_enu: [number, number][]
  polygon_area_m2: number
  walkable_area_m2: number
  range_walkable_cells: number
  /** 范围∩可走位图(行序 y 增;'1'=可走)——覆盖核算分母同源(票 175)。 */
  range_mask: { x0: number; y0: number; res: number; nx: number; ny: number; rows: string[] }
  grid_res_m: number
  lane_spacing_m: number
  n_lanes: number
  path_len_m: number
  n_waypoints: number
  note: string
}

export interface PatrolSceneInfo {
  scene: string
  has_coverage: boolean
  glb: string
  /** 票 172:缺省出生点(dog_loop.json spawn_enu,场景系 ENU);缺键为 null。 */
  spawn_enu?: [number, number, number] | null
  /** 票 218:预置出生点/台地区域(北广场/正面广场等)。 */
  spawn_presets?: SceneSpawnPreset[]
}

export const patrolApi = {
  patrolScenes(): Promise<{ scenes: PatrolSceneInfo[]; lidar_presets: Record<string, Record<string, unknown>> }> {
    return request('/api/patrol/scenes')
  },
  patrolPlanCustom(body: {
    scene: string
    polygon: [number, number][]
    spacing?: number
    turn_r?: number
    shape?: 'v4' | 'lawnmower' | 'arc'
    map_id?: string | null
    start_enu?: [number, number] | null
  }): Promise<PatrolCustomPlan> {
    return request('/api/patrol/plan_custom', { method: 'POST', body: JSON.stringify(body) })
  },
  /** 票 218（票 217 定案 1/2/5）：先验 3D 地图可通行性图上的多目标全局路径规划。 */
  patrolPlanNav(body: {
    scene: string
    map_id: string
    start_enu?: [number, number] | [number, number, number] | null
    goals_enu: [number, number][]
    loop?: boolean
  }): Promise<PatrolNavPlan> {
    return request('/api/patrol/plan_nav', { method: 'POST', body: JSON.stringify(body) })
  },
  patrolStart(body: {
    scene?: string
    mode?: 'loop' | 'coverage' | 'navigate'
    lidar?: Record<string, unknown> | null
    lidar3d?: Record<string, unknown> | null
    budget_s?: number
    rt_factor?: number
    policy_run?: string | null
    /** 票 213 定案③:策略档案(policy_run 缺省时生效;不传 = 后端缺省 b2_rl_sar;
     * 前端不加策略选择 UI,此字段仅类型面透传供 API 级切换/测试)。 */
    profile?: string | null
    spawn_enu?: [number, number, number] | null // 票 172:自选出生点(可走性后端校验)
    custom_plan?: { waypoints: [number, number][]; loop: boolean } | null // 票 175:自定义计划优先于 mode
    map_id?: string | null
    goals_enu?: [number, number][] | null
    obstacles?: StaticObstacleSpec[] | null
    local_avoidance?: boolean | null
    loop?: boolean | null
  }): Promise<PatrolSession & { waypoints?: number }> {
    return request('/api/patrol/start', { method: 'POST', body: JSON.stringify(body) })
  },
  patrolStop(): Promise<PatrolSession> {
    return request('/api/patrol/stop', { method: 'POST' })
  },
  patrolStatus(): Promise<PatrolSession> {
    return request('/api/patrol/status')
  },
  /* —— 票 206:巡检会话回放(录制件=live 同源落盘)+ 件② coverage npz 读数面 —— */
  patrolSessions(): Promise<{ sessions: PatrolSessionSummary[] }> {
    return request('/api/patrol/sessions')
  },
  patrolSession(id: string): Promise<PatrolSessionReplay> {
    return request(`/api/patrol/sessions/${encodeURIComponent(id)}`)
  },
  patrolCoverageGrid(scene: string): Promise<PatrolCoverageGrid> {
    return request(`/api/patrol/coverage_grid/${encodeURIComponent(scene)}`)
  },
  /** 票 216:场景狗眼缺陷实例(先验 3D 锚定层数据源;预注册实例·非实时检测,170B 同源)。 */
  patrolDefects(scene: string): Promise<{ scene: string; instances: Array<Record<string, any>> }> {
    return request(`/api/patrol/defects/${encodeURIComponent(scene)}`)
  },
}

/* —— 票 206:会话录制件 schema(平台侧 patrol_session_v1,与录制器单源) —— */
/** 轨迹样本(10Hz;STATE t=sim 时钟;wp/laps=nav 进度,缺 nav 为 null)。 */
export interface PatrolReplaySample {
  t: number
  x: number
  y: number
  z: number
  /** 机体四元数 [w,x,y,z](MuJoCo qpos 序);缺帧 null。 */
  q: number[] | null
  tilt: number
  vx: number
  vy: number
  /** 关节角 12(缺省缺键);wp/laps/wdist=航点进度。 */
  j?: number[]
  wp: number | null
  laps: number | null
  wdist: number | null
}

export interface PatrolArriveEvent {
  t: number
  kind: 'waypoint_arrive'
  wp: number
  laps: number
  x: number
  y: number
}

export interface PatrolCoverageSample {
  t: number | null
  observed_frac: number | null
  free: number | null
  occupied: number | null
}

export interface PatrolFinalMap {
  res: number
  x0: number
  y0: number
  nx: number
  ny: number
  unknown: number
  free: number
  occupied: number
  observed_frac: number
  layout: string
  cells_b64: string
}

export interface PatrolSessionSummary {
  id: string
  schema: string
  scene: string | null
  mode: string | null
  policy: string | null
  started_at: number | null
  ended_at: number | null
  duration_s: number | null
  result: string | null
  waypoint_count: number | null
  n_samples: number
  n_events: number
  cov_final: number | null
}

export interface PatrolSessionReplay {
  id: string
  schema: string
  meta: {
    scene: string
    mode: string
    policy: string | null
    robot: string | null
    lidar: Record<string, unknown> | null
    task_id: string | null
    budget_s: number | null
    rt_factor: number | null
    spawn_enu: number[] | null
    waypoints: [number, number][] | null
    loop: boolean
    waypoint_count: number
    waypoint_meta?: Record<string, unknown> | null
  }
  result: string | null
  started_at: number | null
  ended_at: number | null
  duration_s: number | null
  samples: PatrolReplaySample[]
  events: PatrolArriveEvent[]
  coverage: PatrolCoverageSample[]
  final_map: PatrolFinalMap | null
}

/** 票 206 件②:coverage_walk.npz 读数(177 资产包契约;walk_rows 行=y 增列=x 增)。 */
export interface PatrolCoverageGrid {
  scene: string
  source: string
  res: number
  x0: number
  y0: number
  nx: number
  ny: number
  n_walk: number
  walk_rows: string[]
  note: string | null
  walk_z_max: number | null
  schema_note: string
}

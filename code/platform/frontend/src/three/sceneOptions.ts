import type { SceneAssetDTO } from '@/api/client'
import { roofRefFromMeta, type RoofRef } from '@/three/roofReference'
import { viewpointsFromMeta, type SceneViewpoint } from '@/three/sceneViewpoints'

/**
 * 场景选项助手（票据 29）：训练配置/监控/回放三视图共用的「ready 场景 → 可渲染选项」。
 * 渲染器口径与 scene_registry 一致：corridor=程序化（无需 glb），replica=glb 实景；
 * external/raw 不进选项。 resolved 走 selectReplica(url) 换 glb 即换景。
 */
/** 票49：splat 呈现信息（scene meta.splat，scene_registry 已注入最终 url）。 */
export interface SplatInfo {
  url: string
  align?: { matrix: number[]; note?: string }
  center?: [number, number, number]
  /** 相机配方：训练相机平均水平方向（splat 系），对齐旋转后指向拍摄最多的正立面。 */
  view_dir_splat?: [number, number, number]
  sh_degree?: number
  /** 票51 纯 splat 场景：平台系（y-up 米制，已含 align）包围盒，meshless stage/取景/手感派生源。 */
  bbox?: { min: [number, number, number]; max: [number, number, number] }
}

/** 票58：mesh 呈现信息（scene meta.mesh，mill19_mesh_build.py 产物；仅 glb 场景下发）。 */
export interface MeshInfo {
  present?: { default?: 'mesh' | 'splat'; recenter?: boolean }
  variants?: string[]
  mesh_default?: string
  wire_color?: string
}

export interface SceneOption {
  name: string
  source: SceneAssetDTO['source']
  renderer: 'corridor' | 'replica'
  glb?: string
  splat?: SplatInfo
  mesh?: MeshInfo
  /** 票64:屋顶参照(meta.physics.obb,roof_m+足印);仅声明 obb 的场景(mill19)非空。 */
  roof?: RoofRef
  /** 票76续:地面基准场景 z(meta.ground_z_m);后端显式声明,缺省=旧场景按 bbox min 落地。 */
  groundZ?: number
  /** 票131:视觉地基网格 url(meta.ground,apron 外推面);仅生成过地基资产的重建场景非空。 */
  ground?: string
  /** 票84:场景观察点(meta.viewpoints,场景局部 ENU);自产场景缺省不填=空列表。 */
  viewpoints: SceneViewpoint[]
}

export function sceneOptions(scenes: SceneAssetDTO[]): SceneOption[] {
  return scenes
    .filter((s) => s.status === 'ready')
    .map((s): SceneOption | null => {
    if (s.meta.renderer === 'corridor') return { name: s.name, source: s.source, renderer: 'corridor', viewpoints: [] }
    // 票51：replica 接受 glb 或纯 splat（meshless）场景；glb 为 null 时前端走 meta.splat.bbox 路径
    if (s.meta.renderer === 'replica' && (s.meta.glb || s.meta.splat))
      return {
        name: s.name,
        source: s.source,
        renderer: 'replica',
        glb: s.meta.glb ?? undefined,
        // 票49：仅 reconstructed 重建场景带 splat 呈现（URL 由后端注入，前端不再校验）
        splat: s.source === 'reconstructed' ? ((s.meta.splat ?? undefined) as SplatInfo | undefined) : undefined,
        // 票58：mesh 呈现信息（glb 场景才有意义）
        mesh: s.meta.glb && s.meta.mesh && typeof s.meta.mesh === 'object' ? (s.meta.mesh as MeshInfo) : undefined,
        // 票64：屋顶参照（mill19 高度参照面/轨迹染色/HUD 读数数据源）
        roof: roofRefFromMeta(s.meta) ?? undefined,
        // 票76续：地面基准声明（后端已保证地面在场景 z=ground_z_m;缺省=旧场景 bbox min）
        groundZ: typeof s.meta.ground_z_m === 'number' ? s.meta.ground_z_m : undefined,
        // 票131：视觉地基（apron 网格；后端只在 public 副本可达时注入）
        ground: typeof s.meta.ground === 'string' ? s.meta.ground : undefined,
        // 票84：场景观察点（场景包 meta 手工/半自动标注;自产场景缺省空）
        viewpoints: viewpointsFromMeta(s.meta),
      }
    return null
    })
    .filter((o): o is SceneOption => o !== null)
}

/** 有 ENU 飞行遥测的链路 kind（票据 40：监控/回放任务列表口径；m4/scene_import 无飞行遥测不参与）。 */
export const FLIGHT_TASK_KINDS = ['m2a', 'm2b', 'm3', 'm4f'] as const

/** M3 无 params.scene 时的默认实景：平台重建的 office（与 runner 的 v1 office_0 世界同源）。 */
export function defaultReplicaOption(opts: SceneOption[]): SceneOption | null {
  return (
    opts.find((o) => o.renderer === 'replica' && o.source === 'reconstructed' && o.name.includes('office')) ??
    opts.find((o) => o.renderer === 'replica') ??
    null
  )
}

/** 任务 → 场景选项：params.scene 精确匹配；M3 无 scene 回退默认实景；其余链路 = 走廊。 */
export function taskSceneOption(task: { kind: string; params: Record<string, unknown> } | null, opts: SceneOption[]): SceneOption | null {
  if (!task) return opts.find((o) => o.renderer === 'corridor') ?? null
  const named = typeof task.params.scene === 'string' ? opts.find((o) => o.name === task.params.scene) : undefined
  if (named) return named
  if (task.kind === 'm3') return defaultReplicaOption(opts)
  return opts.find((o) => o.renderer === 'corridor') ?? null
}

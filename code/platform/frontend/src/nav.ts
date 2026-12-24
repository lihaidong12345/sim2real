/**
 * 导航单一来源（票 106 P2-4）：侧栏（App.vue）与全局搜索（GlobalSearch.vue）
 * 共用同一份导航清单——全局搜索的检索域=本文件，两处不再各自维护列表。
 * 九视图导航：与原型同名；badge 标注开通里程碑，M0′ 仅「任务中心」可点。
 */
import type { Category } from '@/stores/ui'

export interface NavItem {
  label: string
  icon: string
  path: string
  badge?: string
  /** 限定品类；缺省=双品类共用。机器狗品类下纯无人机页置灰。 */
  cats?: Category[]
}
export interface NavGroup {
  title: string
  items: NavItem[]
}

export const NAV_GROUPS: NavGroup[] = [
  {
    title: '工作台',
    items: [{ label: '任务中心', icon: 'task', path: '/' }],
  },
  {
    title: '核心流程',
    items: [
      { label: '场景管理', icon: 'scene', path: '/scenes' },
      { label: '作业仿真配置', icon: 'config', path: '/training' },
      { label: '仿真监控', icon: 'monitor', path: '/monitor' },
      { label: '机器狗训练回放', icon: 'replay', path: '/dog-replay' },
      { label: '狗巡检雷达', icon: 'target', path: '/dog-patrol' }, // 票118
      { label: '3D 建图采集', icon: 'target', path: '/dog-mapping' }, // 票216 双模式拆分
      { label: '巡检会话回放', icon: 'replay', path: '/dog-patrol-replay' }, // 票206
      { label: '缺陷分割评估', icon: 'config', path: '/yolo-effect', cats: ['drone'] },
      { label: '策略中心', icon: 'policy', path: '/strategy' },
      { label: '设备管理', icon: 'device', path: '/devices' },
      { label: '仿真回放', icon: 'replay', path: '/replay' },
      { label: '证据中心', icon: 'evidence', path: '/evidence' },
      { label: '数据回流', icon: 'evidence', path: '/data-return' },
      { label: '航线编辑器', icon: 'route', path: '/route-editor', cats: ['drone'] },
      { label: '缺陷报告', icon: 'evidence', path: '/defects-report', cats: ['drone'] },
    ],
  },
  {
    title: '智能与资源',
    items: [
      { label: 'AI 任务中心', icon: 'agent', path: '/ai-tasks' },
      { label: '行业中心', icon: 'industry', path: '/industry' },
      { label: '算力中心', icon: 'compute', path: '/compute' },
    ],
  },
]

/** 扁平导航项（全局搜索检索域，含分组归属）。 */
export const NAV_FLAT: Array<NavItem & { group: string }> = NAV_GROUPS.flatMap((g) =>
  g.items.map((it) => ({ ...it, group: g.title })),
)

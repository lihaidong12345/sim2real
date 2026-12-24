import { defineStore } from 'pinia'

export type Category = 'dog' | 'drone'

const CATEGORY_KEY = 'sim2real.category'
const PROJECT_KEY = 'sim2real.project'
const SIDEBAR_KEY = 'sim2real.sidebar' // 'auto' | 'open' | 'collapsed'（票 107）

function initialCategory(): Category {
  const v = sessionStorage.getItem(CATEGORY_KEY)
  return v === 'drone' || v === 'dog' ? v : 'dog'
}

/* —— 票 106 P2-3 项目选择器：UI 外壳形态（102-Q3 拍板：可切换的静态项目列表，
 * 不做后端隔离/鉴权，真隔离留商业化分支[票 116 关闭留档]）。
 * 持久化口径与品类一致：sessionStorage（刷新保持、关标签页重置）。 —— */
export interface ProjectInfo {
  id: string
  name: string
  /** 场景数/设备数等外壳统计（静态演示值，标注见侧栏上下文面板）。 */
  scenes: number
  devices: number
}

export const PROJECTS: ProjectInfo[] = [
  { id: 'default', name: '默认项目', scenes: 6, devices: 4 },
  { id: 'patrol-demo', name: '巡检示范项目', scenes: 3, devices: 2 },
  { id: 'training-bench', name: '训练基准项目', scenes: 2, devices: 3 },
]

function initialProject(): string {
  const v = sessionStorage.getItem(PROJECT_KEY)
  return PROJECTS.some((p) => p.id === v) ? (v as string) : 'default'
}

/**
 * 全局 UI 态（票35）：顶栏品类切换器入 store——训练配置/设备/策略/AI 任务中心联动 + 双向同步；
 * sessionStorage 持久化（刷新保持、关标签页重置，2026-09-13 切票拍板）。
 */
export type SidebarPref = 'auto' | 'open' | 'collapsed'

function initialSidebarPref(): SidebarPref {
  const v = sessionStorage.getItem(SIDEBAR_KEY)
  return v === 'open' || v === 'collapsed' ? v : 'auto'
}

/** 票 107 断点（与 main.css --bp-* 同源字面值；窄于等于该宽度时侧栏自动收窄为图标列）。 */
export const SIDEBAR_AUTO_COLLAPSE_PX = 1366

export const useUiStore = defineStore('ui', {
  state: () => ({
    toasts: [] as { id: number; kind: 'ok' | 'err'; text: string; showing: boolean }[],
    category: initialCategory() as Category,
    projectId: initialProject(),
    /** 侧栏偏好（票 107）：auto=跟随 1366 断点自动收窄；open/collapsed=本次会话手动钉住。 */
    sidebarPref: initialSidebarPref(),
    /** 窄屏匹配态（App.vue 的 matchMedia 监听写入；auto 偏好下驱动折叠）。 */
    sidebarNarrow: false,
  }),
  getters: {
    project(state): ProjectInfo {
      return PROJECTS.find((p) => p.id === state.projectId) ?? PROJECTS[0]
    },
    sidebarCollapsed(state): boolean {
      return state.sidebarPref === 'collapsed' || (state.sidebarPref === 'auto' && state.sidebarNarrow)
    },
  },
  actions: {
    setSidebarNarrow(narrow: boolean) {
      this.sidebarNarrow = narrow
    },
    toggleSidebar() {
      // 手动切换即钉住（脱离 auto 跟随）；再切回 auto 只能由「展开并清除钉住」入口——
      // 简化口径：手动开= 'open'，手动关= 'collapsed'，各自持久化到 sessionStorage。
      this.setSidebarPref(this.sidebarCollapsed ? 'open' : 'collapsed')
    },
    setSidebarPref(pref: SidebarPref) {
      this.sidebarPref = pref
      sessionStorage.setItem(SIDEBAR_KEY, pref)
    },
    setCategory(c: Category) {
      this.category = c
      sessionStorage.setItem(CATEGORY_KEY, c)
    },
    setProject(id: string) {
      this.projectId = id
      sessionStorage.setItem(PROJECT_KEY, id)
    },
    push(kind: 'ok' | 'err', text: string) {
      const id = Date.now() + Math.random()
      this.toasts.push({ id, kind, text, showing: false })
      requestAnimationFrame(() => {
        const t = this.toasts.find((x) => x.id === id)
        if (t) t.showing = true
      })
      window.setTimeout(() => this.dismiss(id), 3200)
    },
    dismiss(id: number) {
      const t = this.toasts.find((x) => x.id === id)
      if (!t) return
      t.showing = false
      window.setTimeout(() => {
        this.toasts = this.toasts.filter((x) => x.id !== id)
      }, 300)
    },
  },
})

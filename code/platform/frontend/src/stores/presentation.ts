import { defineStore } from 'pinia'

/**
 * 【票122】Palantir 外壳 / 任务简报 / 演示模式状态（121 原型折入默认路径）。
 *
 * - 外壳：**默认开启**（原色场景 + 四角框线/刻度/HUD 标注）；`?proto=off` 为开发逃生口，
 *   `?proto=chrome` 保留为兼容别名。
 * - 简报：只在任务发起边界（任务中心/训练配置）带 `brief=1` 进入时出现；直接 URL 不弹。
 * - 演示：默认关闭，顶栏按钮或 `?present=1` 进入（应用内 focus，不用浏览器 Fullscreen 当状态源）。
 *
 * 注意：本文件**不**调用 105 的 `palantirDarken` / `palantirExposure` / CSS filter。
 */

export const BRIEFING_SKIP_KEY = 'sim2real.briefing.skip'

function query(): URLSearchParams {
  if (typeof window === 'undefined') return new URLSearchParams()
  return new URLSearchParams(window.location.search)
}

function readSkipped(): boolean {
  try {
    return localStorage.getItem(BRIEFING_SKIP_KEY) === '1'
  } catch {
    return false
  }
}

/** 改写当前 URL，不触发路由重载（简报/演示的进入语义是揭层，不是导航）。 */
function replaceParam(key: string, value: string | null): void {
  if (typeof window === 'undefined') return
  const url = new URL(window.location.href)
  if (value === null) url.searchParams.delete(key)
  else url.searchParams.set(key, value)
  window.history.replaceState(
    window.history.state,
    '',
    `${url.pathname}${url.search}${url.hash}`,
  )
}

export interface PresentBarState {
  task: string
  scene: string
  playing: boolean
  hasPlayback: boolean
  follow: boolean
  hasFollow: boolean
}

/**
 * 简报入口的 query：目标页保留外壳并带上 `brief=1` 与要直达的任务 id。
 * 外壳已是默认，`chrome=false` 时显式写 `proto=off` 保留逃生口的意图。
 */
export function missionBriefingQuery(taskId: string, chrome = true): Record<string, string> {
  return {
    task: taskId,
    brief: '1',
    ...(chrome ? {} : { proto: 'off' }),
  }
}

export const usePresentationStore = defineStore('presentation', {
  state: () => {
    const q = query()
    return {
      /** 默认开启；`?proto=off` 是唯一关闭方式（`proto=chrome` 为兼容别名）。 */
      chrome: q.get('proto') !== 'off',
      briefingRequested: q.get('brief') === '1',
      presenting: q.get('present') === '1',
      briefOpen: false,
      /** 本次 SPA 会话内是否已展示过简报（防止跨页重复弹）。 */
      briefSeen: false,
      briefSkipped: readSkipped(),
      present: {
        task: '',
        scene: '',
        playing: false,
        hasPlayback: false,
        follow: false,
        hasFollow: false,
      } as PresentBarState,
    }
  },
  actions: {
    /**
     * 客户端路由切换后重新读取 query。SPA 内导航不会重建 store，
     * 任务中心的「监控/回放」链接正是这种情况，必须由目标页再同步一次。
     */
    syncFromQuery(): void {
      const q = query()
      this.chrome = q.get('proto') !== 'off'
      this.briefingRequested = q.get('brief') === '1'
      this.presenting = q.get('present') === '1'
    },
    /**
     * 尝试展示简报：只在目标页数据就绪后调用。
     * 已跳过 / 本会话已展示 → 直接清掉 `brief` 参数，不弹第二遍。
     */
    requestBriefing(): boolean {
      if (!this.briefingRequested) return false
      if (this.briefSkipped || this.briefSeen) {
        this.briefingRequested = false
        replaceParam('brief', null)
        return false
      }
      this.briefOpen = true
      this.briefSeen = true
      return true
    },
    /** 进入目标页：只揭层，不重建状态；去掉 `brief` 以免刷新再弹。 */
    closeBriefing(): void {
      this.briefOpen = false
      this.briefingRequested = false
      replaceParam('brief', null)
    },
    /** 跳过简报：写 localStorage，后续任务不再弹；可在任务中心恢复。 */
    skipBriefing(): void {
      this.briefSkipped = true
      this.briefOpen = false
      this.briefingRequested = false
      try {
        localStorage.setItem(BRIEFING_SKIP_KEY, '1')
      } catch {
        /* 隐私模式：仅本次会话生效 */
      }
      replaceParam('brief', null)
    },
    resetBriefingSkip(): void {
      this.briefSkipped = false
      this.briefSeen = false
      try {
        localStorage.removeItem(BRIEFING_SKIP_KEY)
      } catch {
        /* ignore */
      }
    },
    enterPresentation(): void {
      this.presenting = true
      replaceParam('present', '1')
    },
    exitPresentation(): void {
      this.presenting = false
      replaceParam('present', null)
    },
    togglePresentation(): void {
      if (this.presenting) this.exitPresentation()
      else this.enterPresentation()
    },
    setPresentBar(patch: Partial<PresentBarState>): void {
      this.present = { ...this.present, ...patch }
    },
    resetPresentBar(): void {
      this.present = {
        task: '',
        scene: '',
        playing: false,
        hasPlayback: false,
        follow: false,
        hasFollow: false,
      }
    },
  },
})

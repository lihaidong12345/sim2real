import { onBeforeUnmount, ref, type Ref } from 'vue'

/**
 * 【票97 追加·2026-10-05 用户要求】3D 舞台全屏(场景管理/仿真监控/仿真回放/航线编辑器四页通用)。
 * 原生 Fullscreen API:目标元素 requestFullscreen,画布尺寸由 useThreeView 的 ResizeObserver
 * 随动(全屏尺寸变化即触发,无需额外处理);Esc/再点=退出。宿主自配 :fullscreen CSS 撑满视口。
 *
 * 【票105 修】进入全屏时 Chromium 会把目标元素「滚入视野」(逐级滚动祖先滚动容器),退出后
 * 不一定还原——用户实测退出后页面停在滚动中段、顶部内容被顶栏裁掉。故进入前保存祖先滚动
 * 位置,退出时还原。
 */
interface SavedScroll {
  el: HTMLElement
  top: number
  left: number
}

export function useStageFullscreen(el: Ref<HTMLElement | null>) {
  const fsActive = ref(false)
  let savedScrolls: SavedScroll[] = []

  function collectScrolls(): SavedScroll[] {
    const out: SavedScroll[] = []
    let n: HTMLElement | null = el.value?.parentElement ?? null
    while (n) {
      if (n.scrollTop !== 0 || n.scrollLeft !== 0 || n.scrollHeight > n.clientHeight || n.scrollWidth > n.clientWidth) {
        out.push({ el: n, top: n.scrollTop, left: n.scrollLeft })
      }
      n = n.parentElement
    }
    return out
  }

  function sync() {
    // 单舞台页语义:有全屏即视为本页舞台全屏(个别内核 fullscreenElement 指到祖先时兜底)
    const active = document.fullscreenElement != null
    fsActive.value = active
    if (!active && savedScrolls.length) {
      for (const s of savedScrolls) {
        s.el.scrollTop = s.top
        s.el.scrollLeft = s.left
      }
      savedScrolls = []
    }
  }

  function toggleFs() {
    if (document.fullscreenElement) {
      void document.exitFullscreen().catch(() => {})
    } else {
      savedScrolls = collectScrolls()
      void el.value?.requestFullscreen?.().catch(() => {})
    }
  }

  document.addEventListener('fullscreenchange', sync)
  onBeforeUnmount(() => document.removeEventListener('fullscreenchange', sync))

  return { fsActive, toggleFs }
}

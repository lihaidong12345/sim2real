<script setup lang="ts">
import { computed, ref, onMounted, onUnmounted, watch } from 'vue'
import { useRouter } from 'vue-router'
import AgentPanel from '@/components/AgentPanel.vue'
import Icon from '@/components/Icon.vue'
import SidebarContext from '@/components/SidebarContext.vue'
import TopbarGpuBar from '@/components/TopbarGpuBar.vue'
import NotificationBell from '@/components/NotificationBell.vue'
import UserMenu from '@/components/UserMenu.vue'
import GlobalSearch from '@/components/GlobalSearch.vue'
import { useUiStore, PROJECTS, SIDEBAR_AUTO_COLLAPSE_PX } from '@/stores/ui'
import { usePresentationStore } from '@/stores/presentation'
import { useEventStore } from '@/stores/events'
import { NAV_GROUPS, type NavItem } from '@/nav'
import { useClickOutside } from '@/composables/useClickOutside'

const router = useRouter()
const ui = useUiStore()
const presentation = usePresentationStore()
const backendOk = ref<boolean | null>(null)
/* 票 107：侧栏 ≤1366 自动收窄（auto 偏好下生效；手动开合=钉住脱离跟随） */
let sidebarMq: MediaQueryList | null = null
function onSidebarMq(ev: MediaQueryList | MediaQueryListEvent) {
  ui.setSidebarNarrow(ev.matches)
}
// 票35：品类入 pinia store（顶栏=唯一写入入口之一，视图手选链路反向同步）
const category = computed(() => ui.category)
function setCategory(c: 'dog' | 'drone') {
  ui.setCategory(c)
}
let timer: number | undefined
/* 首帧路由解析（'/' → 当前路径）不算用户导航，不能在此时把 ?present=1 清掉 */
let routeInitialized = false

async function checkHealth() {
  try {
    const res = await fetch('/api/system/health')
    backendOk.value = res.ok
  } catch {
    backendOk.value = false
  }
}

/* —— 票 106 P2-3 项目选择器（UI 外壳静态列表，102-Q3 口径）—— */
const projOpen = ref(false)
const projRoot = ref<HTMLElement | null>(null)
useClickOutside(projRoot, () => (projOpen.value = false))
function selectProject(id: string) {
  ui.setProject(id)
  projOpen.value = false
}

onMounted(() => {
  checkHealth()
  // 票 192 方向 B：全局事件流单连接正源——App 外壳挂载一次性 start（视图零 start 调用，
  // 页间导航不再累积 socket；store 内幂等守卫兜未来新增调用方）。
  void useEventStore().start()
  timer = window.setInterval(checkHealth, 30_000)
  window.addEventListener('keydown', onProtoKeydown)
  // 票 107：1366 断点监听（SIDEBAR_AUTO_COLLAPSE_PX 与 --bp-desktop-compact 同源）
  sidebarMq = window.matchMedia(`(max-width: ${SIDEBAR_AUTO_COLLAPSE_PX}px)`)
  onSidebarMq(sidebarMq)
  sidebarMq.addEventListener('change', onSidebarMq)
  void router.isReady().then(() => {
    routeInitialized = true
  })
})
onUnmounted(() => {
  window.clearInterval(timer)
  window.removeEventListener('keydown', onProtoKeydown)
  sidebarMq?.removeEventListener('change', onSidebarMq)
})

/* —— 【原型·票121】演示模式：Esc 退出；退出时同时离开 3D 舞台的浏览器全屏。
 * 路由切换也退出，避免 focus 状态滞留在别的页面；页面状态本身不因开关重建。 —— */
function onProtoKeydown(e: KeyboardEvent) {
  if (e.key !== 'Escape') return
  if (presentation.briefOpen) {
    presentation.closeBriefing()
    e.preventDefault()
    return
  }
  if (presentation.presenting) {
    presentation.exitPresentation()
    e.preventDefault()
  }
}
watch(
  () => presentation.presenting,
  (on) => {
    if (!on && document.fullscreenElement) void document.exitFullscreen().catch(() => {})
  },
)
watch(
  () => router.currentRoute.value.fullPath,
  () => {
    if (!routeInitialized) return
    // SPA 内导航不重建 store：三层开关以当前 URL 为准（目标页 onMounted 还会再同步一次）
    presentation.syncFromQuery()
  },
)

// 导航清单=nav.ts 单一来源（票 106：侧栏与全局搜索共用同一份）
function navAllowed(item: NavItem): boolean {
  return !item.cats || item.cats.includes(ui.category)
}
function navDisabled(item: NavItem): boolean {
  return !item.path || !navAllowed(item)
}
function navTitle(item: NavItem): string | undefined {
  if (!item.path) return undefined
  return navAllowed(item) ? undefined : '仅无人机'
}

function onNav(item: NavItem) {
  if (navDisabled(item)) return
  // 外壳默认开启；只有显式关闭（?proto=off）时把逃生口带到下一页
  const query: Record<string, string> = {}
  if (!presentation.chrome) query.proto = 'off'
  void router.push({ path: item.path, query })
}
</script>

<template>
  <div class="app-shell" :class="{ chrome: presentation.chrome, present: presentation.presenting }">
    <aside class="sidebar" :class="{ collapsed: ui.sidebarCollapsed }">
      <div class="sidebar-brand">
        <span class="brand-name">实境训练平台 <span class="brand-accent">SIM2REAL</span></span>
        <button
          class="sidebar-collapse-btn"
          data-test="sidebar-collapse"
          :title="ui.sidebarCollapsed ? '展开侧栏' : '收起侧栏'"
          :aria-label="ui.sidebarCollapsed ? '展开侧栏' : '收起侧栏'"
          @click="ui.toggleSidebar()"
        >{{ ui.sidebarCollapsed ? '»' : '«' }}</button>
      </div>
      <template v-for="group in NAV_GROUPS" :key="group.title">
        <div class="sidebar-section">
          <div class="sidebar-section-title">{{ group.title }}</div>
          <div
            v-for="item in group.items"
            :key="item.label"
            class="nav-item"
            :class="{ active: !!item.path && router.currentRoute.value.path === item.path, disabled: navDisabled(item) }"
            :title="navTitle(item) ?? item.label"
            role="link"
            :aria-disabled="navDisabled(item) || undefined"
            :aria-current="!!item.path && router.currentRoute.value.path === item.path ? 'page' : undefined"
            tabindex="0"
            @click="onNav(item)"
            @keydown.enter.prevent="onNav(item)"
            @keydown.space.prevent="onNav(item)"
          >
            <svg viewBox="0 0 16 16" aria-hidden="true">
              <use :href="`#icon-${item.icon}`" />
            </svg>
            <span>{{ item.label }}</span>
            <span v-if="item.badge" class="nav-badge">{{ item.badge }}</span>
          </div>
        </div>
      </template>
      <!-- 票 106 P1-3：侧栏上下文（当前项目场景/快捷设备，chip+状态点） -->
      <SidebarContext />
      <div class="sidebar-foot">v0.4.0 · M4' Agent GLM</div>
    </aside>

    <div class="main-area">
      <header class="topbar">
        <!-- 票 106 P2-3：项目选择器（UI 外壳静态列表，可切换） -->
        <div ref="projRoot" class="topbar-project-root">
          <button class="topbar-project" :class="{ on: projOpen }" data-test="project-selector" @click="projOpen = !projOpen">
            {{ ui.project.name }} <Icon name="chevron-down" :size="10" />
          </button>
          <div v-if="projOpen" class="proj-menu">
            <button
              v-for="p in PROJECTS"
              :key="p.id"
              class="proj-item"
              :class="{ active: p.id === ui.projectId }"
              @click="selectProject(p.id)"
            >
              <span class="proj-item-name">{{ p.name }}</span>
              <span class="proj-item-sub mono">场景 {{ p.scenes }} · 设备 {{ p.devices }}</span>
            </button>
            <div class="proj-foot mono">UI 外壳静态列表 · 真隔离留商业化分支</div>
          </div>
        </div>
        <span v-if="presentation.chrome" class="chrome-ops">SIM2REAL // OPS</span>
        <div class="category-switch">
          <button class="cat-btn" :class="{ active: category === 'dog' }" @click="setCategory('dog')">机器狗</button>
          <button class="cat-btn" :class="{ active: category === 'drone' }" @click="setCategory('drone')">无人机</button>
        </div>
        <div class="topbar-spacer"></div>
        <span v-if="presentation.chrome" class="chrome-watermark">SCENE · ORIGINAL COLOR</span>
        <button
          class="btn present-toggle"
          data-test="present-toggle"
          :class="{ 'btn-primary': presentation.presenting }"
          :title="presentation.presenting ? '退出演示模式(Esc)' : '应用内演示模式：隐藏侧栏/页头，保留浮层控制条'"
          @click="presentation.togglePresentation()"
        >{{ presentation.presenting ? '退出演示' : '演示模式' }}</button>
        <!-- 票 106 P1-4：GPU 算力切换栏（三档展示态+本机真实读数） -->
        <TopbarGpuBar />
        <!-- 票 106 P2-4：全局组件（通知铃铛=事件流真数据 / 全局搜索=Ctrl+K 导航跳转） -->
        <NotificationBell />
        <GlobalSearch />
        <!-- 票 106 P1-4：后端状态降级为二级状态点（原「后端 API :8421 在线」文本位撤出 C 位） -->
        <span
          class="topbar-api-dot"
          :class="backendOk === null ? '' : backendOk ? 'live' : 'off'"
          :title="`后端 API :8421 ${backendOk === null ? '检测中' : backendOk ? '在线' : '离线'}`"
        ></span>
        <!-- 票 106 P1-4/P2-4：用户菜单（OPS-CHEN / v0.4.0；主题切换=入口占位） -->
        <UserMenu />
      </header>
      <main class="content">
        <router-view />
      </main>
    </div>

    <!-- 全局 Agent 面板（M4′ Agent GLM；所有视图可唤起） -->
    <AgentPanel />

    <div class="toast-container">
      <div
        v-for="t in ui.toasts"
        :key="t.id"
        class="toast"
        :class="[t.kind, { show: t.showing }]"
      >
        {{ t.text }}
      </div>
    </div>
  </div>

  <!-- 线性 SVG 图标（原型规范：stroke 1.5 / currentColor / 16px，禁 emoji） -->
  <svg width="0" height="0" style="position:absolute" aria-hidden="true">
    <defs>
      <g id="icon-task"><rect x="2.5" y="2.5" width="11" height="11" /><path d="M5.5 8l2 2 3.5-4" /></g>
      <g id="icon-scene"><path d="M8 1.8l5.5 3v6.4l-5.5 3-5.5-3V4.8z" /><path d="M2.5 4.8L8 7.8l5.5-3M8 7.8v6.4" /></g>
      <g id="icon-config"><path d="M2.5 5h11M2.5 11h11" /><circle cx="6" cy="5" r="1.6" /><circle cx="10.5" cy="11" r="1.6" /></g>
      <g id="icon-monitor"><rect x="2" y="3" width="12" height="8.5" /><path d="M6 14h4M8 11.5V14" /></g>
      <g id="icon-policy"><rect x="4.5" y="4.5" width="7" height="7" /><path d="M8 1.5v3M8 11.5v3M1.5 8h3M11.5 8h3" /></g>
      <g id="icon-device"><path d="M3 10.5V6a2 2 0 012-2h6a2 2 0 012 2v4.5" /><path d="M2 10.5h12v2H2zM5 8h.01M11 8h.01" /></g>
      <g id="icon-replay"><circle cx="8" cy="8" r="5.8" /><path d="M6.8 5.8v4.4L10.4 8z" /></g>
      <g id="icon-evidence"><path d="M2 4.5a1 1 0 011-1h3l1.4 1.6H13a1 1 0 011 1v6.4a1 1 0 01-1 1H3a1 1 0 01-1-1z" /></g>
      <g id="icon-agent"><path d="M2.5 3.5h11v7h-6l-3 2.6v-2.6h-2z" /><path d="M5.5 6.5h5M5.5 8.5h3" /></g>
      <g id="icon-industry"><path d="M2.5 13.5v-8l4 2.5v-2.5l4 2.5V4h3v9.5z" /></g>
      <g id="icon-compute"><rect x="3" y="3" width="10" height="10" /><rect x="6" y="6" width="4" height="4" /><path d="M8 1v2M8 13v2M1 8h2M13 8h2" /></g>
      <g id="icon-route"><circle cx="4" cy="12" r="1.6" /><circle cx="12" cy="4" r="1.6" /><path d="M5.2 10.8C7.5 8.5 8.5 7.5 10.8 5.2" /></g>
      <!-- 票104 P0-6：语义图标（替代 emoji，统一 16 网格 / 线性 stroke） -->
      <g id="icon-check"><path d="M3 8.6l3.1 3.1L13 5.2" /></g>
      <g id="icon-warn"><path d="M8 2.2l6.4 11.3H1.6z" /><path d="M8 6.2v4M8 11.7v.3" /></g>
      <g id="icon-download"><path d="M8 2.5v7.8M4.9 7.4L8 10.5l3.1-3.1M2.5 13.5h11" /></g>
      <g id="icon-camera"><path d="M2 5.6a1 1 0 011-1h2l1-1.6h4l1 1.6h2a1 1 0 011 1v6.5a1 1 0 01-1 1H3a1 1 0 01-1-1z" /><circle cx="8" cy="8.9" r="2.4" /></g>
      <g id="icon-target"><circle cx="8" cy="8" r="4.6" /><circle cx="8" cy="8" r="1" /><path d="M8 1.2v2M8 12.8v2M1.2 8h2M12.8 8h2" /></g>
      <g id="icon-play"><path d="M5.5 3.6L12.4 8l-6.9 4.4z" /></g>
      <g id="icon-pause"><path d="M5.6 3.5v9M10.4 3.5v9" /></g>
      <g id="icon-step-back"><path d="M4 3.5v9M12 3.8L5.6 8 12 12.2z" /></g>
      <g id="icon-step-forward"><path d="M12 3.5v9M4 3.8L10.4 8 4 12.2z" /></g>
      <g id="icon-chevron-left"><path d="M9.8 3.5L5.3 8l4.5 4.5" /></g>
      <g id="icon-chevron-right"><path d="M6.2 3.5L10.7 8l-4.5 4.5" /></g>
      <g id="icon-chevron-down"><path d="M3.5 6.2L8 10.7l4.5-4.5" /></g>
      <g id="icon-swap"><path d="M3 5.5h8.5M9.2 3.2l2.3 2.3-2.3 2.3M13 10.5H4.5M6.8 8.2l-2.3 2.3 2.3 2.3" /></g>
      <g id="icon-folder"><path d="M2 4.5a1 1 0 011-1h3l1.4 1.6H13a1 1 0 011 1v6.4a1 1 0 01-1 1H3a1 1 0 01-1-1z" /></g>
      <!-- 票106 P2-4/P1-4：顶栏全局组件图标（铃铛/搜索/用户，同 16 网格线性 stroke） -->
      <g id="icon-bell"><path d="M4.2 11.5V7.2a3.8 3.8 0 017.6 0v4.3l1.4 1.6H2.8z" /><path d="M6.8 13.1a1.3 1.3 0 002.4 0" /></g>
      <g id="icon-search"><circle cx="7.2" cy="7.2" r="4.4" /><path d="M10.5 10.5l3 3" /></g>
      <g id="icon-user"><circle cx="8" cy="5.4" r="2.6" /><path d="M3.2 13.5a4.8 4.8 0 019.6 0" /></g>
      <g id="icon-theme"><circle cx="8" cy="8" r="5.6" /><path d="M8 2.4a5.6 5.6 0 000 11.2z" fill="currentColor" stroke="none" /></g>
    </defs>
  </svg>
</template>

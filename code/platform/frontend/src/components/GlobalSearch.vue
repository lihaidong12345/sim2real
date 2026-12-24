<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import { NAV_FLAT, type NavItem } from '@/nav'
import { useUiStore, type Category } from '@/stores/ui'
import { usePresentationStore } from '@/stores/presentation'

/* —— 票 106 P2-4 全局搜索（真数据优先包拍板）：Ctrl+K 导航快速跳转，纯前端真功能。
 * 检索域=nav.ts（侧栏/搜索单一来源）；品类限定与侧栏同规则（drone-only 页在狗品类下
 * 置灰可搜不可跳）；跳转保留演示模式逃生口（?proto=off 与侧栏 onNav 同语义）。 —— */
const router = useRouter()
const ui = useUiStore()
const presentation = usePresentationStore()

const open = ref(false)
const query = ref('')
const active = ref(0)
const input = ref<HTMLInputElement | null>(null)

function navAllowed(item: NavItem): boolean {
  return !item.cats || item.cats.includes(ui.category as Category)
}

const results = computed(() => {
  const q = query.value.trim().toLowerCase()
  return NAV_FLAT.filter((it) => {
    if (q && !`${it.group} ${it.label} ${it.path}`.toLowerCase().includes(q)) return false
    return true
  })
})

function toggle() {
  open.value ? close() : show()
}
function show() {
  open.value = true
  query.value = ''
  active.value = 0
  requestAnimationFrame(() => input.value?.focus())
}
function close() {
  open.value = false
}

function go(item: NavItem) {
  if (!navAllowed(item)) return
  close()
  // 外壳默认开启；只有显式关闭（?proto=off）时把逃生口带到下一页（与侧栏 onNav 同语义）
  const queryObj: Record<string, string> = {}
  if (!presentation.chrome) queryObj.proto = 'off'
  void router.push({ path: item.path, query: queryObj })
}

function onKeydown(e: KeyboardEvent) {
  if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'k') {
    e.preventDefault()
    toggle()
    return
  }
  if (!open.value) return
  if (e.key === 'Escape') {
    e.preventDefault()
    close()
  } else if (e.key === 'ArrowDown') {
    e.preventDefault()
    active.value = Math.min(active.value + 1, results.value.length - 1)
  } else if (e.key === 'ArrowUp') {
    e.preventDefault()
    active.value = Math.max(active.value - 1, 0)
  } else if (e.key === 'Enter') {
    const item = results.value[active.value]
    if (item) go(item)
  }
}

onMounted(() => window.addEventListener('keydown', onKeydown))
onUnmounted(() => window.removeEventListener('keydown', onKeydown))
</script>

<template>
  <button class="search-btn" data-test="global-search" aria-label="全局搜索" title="全局搜索（Ctrl+K）" @click="toggle">
    <svg viewBox="0 0 16 16" aria-hidden="true"><use href="#icon-search" /></svg>
    <span class="search-label">搜索</span>
    <span class="search-kbd mono">Ctrl K</span>
  </button>

  <Teleport to="body">
    <div v-if="open" class="search-overlay" @mousedown.self="close">
      <div class="search-box">
        <div class="search-input-row">
          <svg viewBox="0 0 16 16" aria-hidden="true"><use href="#icon-search" /></svg>
          <input
            ref="input"
            v-model="query"
            class="search-input"
            aria-label="全局搜索"
            placeholder="搜索页面 / 功能…（导航全域）"
            @keydown.down.prevent="active = Math.min(active + 1, results.length - 1)"
            @keydown.up.prevent="active = Math.max(active - 1, 0)"
            @keydown.enter.prevent="results[active] && go(results[active])"
          />
          <span class="search-esc mono">Esc</span>
        </div>
        <div class="search-results">
          <div
            v-for="(it, i) in results"
            :key="it.path"
            class="search-item"
            :class="{ active: i === active, disabled: !navAllowed(it) }"
            :title="navAllowed(it) ? it.path : '仅无人机品类可用'"
            @mouseenter="active = i"
            @click="go(it)"
          >
            <span class="search-item-group mono">{{ it.group }}</span>
            <span class="search-item-label">{{ it.label }}</span>
            <span class="search-item-path mono">{{ it.path }}</span>
            <span v-if="!navAllowed(it)" class="tag roadmap">仅无人机</span>
          </div>
          <div v-if="!results.length" class="search-empty">无匹配页面</div>
        </div>
        <div class="search-foot mono">↑↓ 选择 · Enter 跳转 · Esc 关闭</div>
      </div>
    </div>
  </Teleport>
</template>

<style scoped>
.search-btn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 10px;
  font-size: 12px;
  cursor: pointer;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  transition: background .12s, color .12s;
}
.search-btn:hover { background: var(--bg-hover); color: var(--text-primary); }
.search-btn svg { width: 14px; height: 14px; stroke: currentColor; fill: none; stroke-width: 1.5; }
.search-kbd {
  font-size: 10px;
  color: var(--text-muted);
  border: 1px solid var(--border);
  padding: 0 4px;
}
.search-overlay {
  position: fixed;
  inset: 0;
  background: rgba(0, 0, 0, .55);
  z-index: 950;
  display: flex;
  align-items: flex-start;
  justify-content: center;
  padding-top: 12vh;
}
.search-box {
  width: 520px;
  max-width: calc(100vw - 48px);
  background: var(--bg-panel);
  border: 1px solid var(--border-strong);
  box-shadow: 0 10px 40px rgba(0, 0, 0, .6);
}
.search-input-row {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 10px 14px;
  border-bottom: 1px solid var(--border);
  color: var(--text-secondary);
}
.search-input-row svg { width: 15px; height: 15px; stroke: currentColor; fill: none; stroke-width: 1.5; flex: none; }
.search-input {
  flex: 1;
  border: none;
  outline: none;
  background: transparent;
  color: var(--text-primary);
  font-size: 14px;
  font-family: inherit;
}
.search-input::placeholder { color: var(--text-muted); }
.search-esc { font-size: 10px; color: var(--text-muted); border: 1px solid var(--border); padding: 0 4px; }
.search-results { max-height: 340px; overflow-y: auto; padding: 4px 0; }
.search-item {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 7px 14px;
  font-size: 13px;
  color: var(--text-secondary);
  cursor: pointer;
}
.search-item.active { background: var(--bg-elevated); color: var(--text-primary); }
.search-item.disabled { cursor: default; opacity: .55; }
.search-item-group { font-size: 10px; color: var(--text-muted); letter-spacing: .5px; flex: none; }
.search-item-label { flex: none; }
.search-item-path {
  margin-left: auto;
  font-size: 11px;
  color: var(--text-muted);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.search-empty { padding: 18px 14px; font-size: 12px; color: var(--text-secondary); }
.search-foot {
  padding: 7px 14px;
  border-top: 1px solid var(--border-subtle);
  font-size: 11px;
  color: var(--text-muted);
}
@media (max-width: 1120px) {
  .search-label, .search-kbd { display: none; }
}
</style>

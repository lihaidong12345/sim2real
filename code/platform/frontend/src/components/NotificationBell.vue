<script setup lang="ts">
import { computed, ref } from 'vue'
import { useEventStore } from '@/stores/events'
import { useClickOutside } from '@/composables/useClickOutside'

/* —— 票 106 P2-4 全局通知铃铛（真数据优先包拍板）：数据源=票 192 全局事件流
 * 真实事件（events store recent 环形缓冲），非静态占位。 —— */
const events = useEventStore()
const open = ref(false)
const root = ref<HTMLElement | null>(null)
useClickOutside(root, () => (open.value = false))

const TYPE_LABEL: Record<string, string> = {
  'task.state': '任务状态',
  'task.log': '任务日志',
  'task.artifact': '任务产物',
  'task.progress': '任务进度',
}

function toggle() {
  open.value = !open.value
  if (open.value) events.markRead()
}

function fmtTime(iso: string): string {
  const d = new Date(iso)
  return isNaN(d.getTime()) ? iso : d.toLocaleTimeString('zh-CN', { hour12: false })
}

const list = computed(() => events.recent)
</script>

<template>
  <div ref="root" class="bell-root">
    <button
      class="bell-btn"
      :class="{ on: open }"
      data-test="notif-bell"
      aria-label="通知中心"
      :title="`通知中心（全局事件流${events.connectedOk ? ' · 已连接' : ' · 未连接'}）`"
      @click="toggle"
    >
      <svg viewBox="0 0 16 16" aria-hidden="true"><use href="#icon-bell" /></svg>
      <span v-if="events.unread > 0" class="bell-badge">{{ events.unread > 9 ? '9+' : events.unread }}</span>
    </button>
    <div v-if="open" class="bell-panel">
      <div class="bell-head">通知 · 全局事件流</div>
      <div v-if="list.length" class="bell-list">
        <div v-for="ev in list" :key="ev.seq" class="bell-item">
          <span class="tag bell-type">{{ TYPE_LABEL[ev.type] ?? ev.type }}</span>
          <div class="bell-body">
            <div class="bell-text" :title="ev.text">{{ ev.text || `任务 ${ev.taskId ? ev.taskId.slice(0, 8) : '—'}` }}</div>
            <div class="bell-meta mono">{{ fmtTime(ev.at) }} · {{ ev.taskId ? ev.taskId.slice(0, 8) : '系统' }}</div>
          </div>
        </div>
      </div>
      <div v-else class="bell-empty">暂无事件——任务状态/日志/产物事件将在此实时出现</div>
    </div>
  </div>
</template>

<style scoped>
.bell-root { position: relative; }
.bell-btn {
  position: relative;
  width: 28px;
  height: 28px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  cursor: pointer;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  transition: background .12s, color .12s;
}
.bell-btn:hover, .bell-btn.on { background: var(--bg-hover); color: var(--text-primary); }
.bell-btn svg { width: 15px; height: 15px; stroke: currentColor; fill: none; stroke-width: 1.5; }
.bell-badge {
  position: absolute;
  top: -5px;
  right: -5px;
  min-width: 14px;
  height: 14px;
  padding: 0 3px;
  font-size: 10px;
  font-family: var(--mono);
  line-height: 14px;
  text-align: center;
  background: var(--danger);
  color: var(--text-on-accent);
}
.bell-panel {
  position: absolute;
  top: 34px;
  right: 0;
  width: 340px;
  max-height: 420px;
  overflow-y: auto;
  background: var(--bg-panel);
  border: 1px solid var(--border);
  box-shadow: 0 6px 24px rgba(0, 0, 0, .5);
  z-index: 800;
}
.bell-head {
  padding: 8px 12px;
  font-size: 11px;
  font-weight: 600;
  letter-spacing: .8px;
  text-transform: uppercase;
  color: var(--text-muted);
  border-bottom: 1px solid var(--border-subtle);
}
.bell-list { padding: 4px 0; }
.bell-item {
  display: flex;
  gap: 8px;
  align-items: flex-start;
  padding: 6px 12px;
  border-bottom: 1px solid var(--border-subtle);
}
.bell-item:last-child { border-bottom: none; }
.bell-type { flex: none; font-size: 11px; margin-top: 1px; }
.bell-body { min-width: 0; }
.bell-text {
  font-size: 12px;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.bell-meta { font-size: 11px; color: var(--text-secondary); margin-top: 2px; }
.bell-empty { padding: 20px 14px; font-size: 12px; color: var(--text-secondary); }
@media (max-width: 900px) {
  .bell-panel { width: 280px; }
}
</style>

<script setup lang="ts">
import Icon from '@/components/Icon.vue'

/**
 * 【原型·票121】演示模式浮层控制条。
 * 演示模式是应用内 focus（隐藏 shell），不是浏览器 Fullscreen；真全屏由「全屏」按钮
 * 调用页面既有的 `useStageFullscreen`。
 */
withDefaults(
  defineProps<{
    task?: string
    scene?: string
    playing?: boolean
    hasPlayback?: boolean
    follow?: boolean
    hasFollow?: boolean
    fullscreen?: boolean
  }>(),
  {
    task: '',
    scene: '',
    playing: false,
    hasPlayback: false,
    follow: false,
    hasFollow: false,
    fullscreen: false,
  },
)

defineEmits<{
  (e: 'toggle-play'): void
  (e: 'toggle-follow'): void
  (e: 'toggle-fullscreen'): void
  (e: 'exit'): void
}>()
</script>

<template>
  <div class="present-bar" data-test="present-bar">
    <span class="pb-badge"><i></i>PRESENTATION</span>
    <span class="pb-task">{{ task || '未选择任务' }}</span>
    <span class="pb-sep">/</span>
    <span class="pb-scene">{{ scene || '—' }}</span>
    <span class="pb-gap"></span>
    <button v-if="hasPlayback" class="pb-btn" data-test="present-play" @click="$emit('toggle-play')">
      <Icon :name="playing ? 'pause' : 'play'" />{{ playing ? '暂停' : '播放' }}
    </button>
    <button v-if="hasFollow" class="pb-btn" data-test="present-follow" @click="$emit('toggle-follow')">
      <Icon name="target" />跟随：{{ follow ? '开' : '关' }}
    </button>
    <button class="pb-btn" data-test="present-fullscreen" @click="$emit('toggle-fullscreen')">
      {{ fullscreen ? '退出全屏' : '全屏' }}
    </button>
    <button class="pb-btn pb-exit" data-test="present-exit" @click="$emit('exit')">退出演示</button>
  </div>
</template>

<style scoped>
.present-bar {
  position: fixed;
  left: 50%;
  bottom: 18px;
  transform: translateX(-50%);
  z-index: 1300;
  display: flex;
  align-items: center;
  gap: 10px;
  max-width: calc(100vw - 32px);
  padding: 7px 12px;
  background: rgba(10, 14, 18, 0.92);
  border: 1px solid rgba(77, 191, 170, 0.5);
  box-shadow: 0 8px 28px rgba(0, 0, 0, 0.6);
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  white-space: nowrap;
}
.pb-badge {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  color: var(--accent-text);
  letter-spacing: 1px;
}
.pb-badge i {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: var(--accent-text);
  animation: pb-pulse 2s infinite;
}
@keyframes pb-pulse {
  0%, 100% { opacity: 1; }
  50% { opacity: 0.35; }
}
.pb-task {
  color: var(--text-primary);
  max-width: 260px;
  overflow: hidden;
  text-overflow: ellipsis;
}
.pb-scene {
  max-width: 200px;
  overflow: hidden;
  text-overflow: ellipsis;
}
.pb-sep { color: var(--border-strong); }
.pb-gap { width: 8px; }
.pb-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 3px 10px;
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  cursor: pointer;
}
.pb-btn:hover { border-color: var(--accent); color: var(--accent-text); }
.pb-exit { border-color: var(--warning-border); color: var(--warning-text); }
.pb-exit:hover { border-color: var(--warning); color: var(--warning-text); }
</style>

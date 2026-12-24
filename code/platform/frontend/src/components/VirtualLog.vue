<script setup lang="ts">
import { computed, ref } from 'vue'

/**
 * 等宽日志虚拟滚动（票据 31）：只渲染可视区 ± 缓冲行，DOM 恒定不随文件大小增长。
 * 前提：行高恒定（LINE_H 固定 + white-space:pre 不折行，长行横向滚动）。
 * 512KB 满额日志（约 2 万行）打开与滚动均为 O(可视行数)。
 */
const props = defineProps<{ lines: string[] }>()

const LINE_H = 18
const BUFFER = 20

const el = ref<HTMLElement | null>(null)
const scrollTop = ref(0)
const viewportH = ref(480)

function onScroll() {
  scrollTop.value = el.value?.scrollTop ?? 0
  viewportH.value = el.value?.clientHeight ?? 480
}

const start = computed(() => Math.max(0, Math.floor(scrollTop.value / LINE_H) - BUFFER))
const visibleCount = computed(() => Math.ceil(viewportH.value / LINE_H) + BUFFER * 2)
const slice = computed(() => props.lines.slice(start.value, start.value + visibleCount.value))
</script>

<template>
  <div ref="el" class="vlog" @scroll.passive="onScroll">
    <div class="vlog-canvas" :style="{ height: props.lines.length * LINE_H + 'px' }">
      <div class="vlog-window" :style="{ top: start * LINE_H + 'px' }">
        <div v-for="(line, i) in slice" :key="start + i" class="vlog-line">{{ line || ' ' }}</div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.vlog {
  height: 480px;
  overflow: auto;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  font-family: var(--mono);
  font-size: 12px;
}
.vlog-canvas {
  position: relative;
  min-width: 100%;
  width: max-content;
}
.vlog-window {
  position: absolute;
  left: 0;
}
.vlog-line {
  height: 18px;
  line-height: 18px;
  white-space: pre;
  width: max-content;
  padding: 0 10px;
  color: var(--text-secondary);
}
</style>

<script setup lang="ts">
import { onBeforeUnmount, onMounted } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import Icon from '@/components/Icon.vue'
import { isInputControl } from '@/lib/keyboard'

/**
 * 【原型】UI 原型变体悬浮切换条(prototype skill 标准件)。
 * 仅在 URL 带 ?variant=<key> 时由宿主页面挂载——不带参数的生产访问零影响。
 * 左右箭头按钮或 `,`/`.` 键循环变体(写回 ?variant=,可分享/刷新稳定);
 * 不用 ←/→:编辑器方向键已被航点微调占用(票92)。
 */
interface ProtoVariant {
  key: string
  label: string
  note?: string
}

const props = defineProps<{ page: string; variants: ProtoVariant[]; current: string }>()
const route = useRoute()
const router = useRouter()

function cycle(dir: 1 | -1) {
  const i = props.variants.findIndex((v) => v.key === props.current)
  const n = props.variants.length
  if (!n) return
  const next = props.variants[(((i < 0 ? 0 : i + dir) % n) + n) % n]
  if (!next || next.key === props.current) return
  void router.replace({ query: { ...route.query, variant: next.key } })
}

function onKey(e: KeyboardEvent) {
  if (isInputControl(e.target)) return
  if (e.key === ',') cycle(-1)
  else if (e.key === '.') cycle(1)
}
onMounted(() => window.addEventListener('keydown', onKey))
onBeforeUnmount(() => window.removeEventListener('keydown', onKey))
</script>

<template>
  <div class="proto-bar" data-test="proto-switcher">
    <span class="proto-tag">原型</span>
    <span class="page">{{ page }}</span>
    <button class="arr" title="上一个变体(快捷键 ,)" @click="cycle(-1)"><Icon name="chevron-left" /></button>
    <span class="cur" :title="variants.find((v) => v.key === current)?.note ?? ''">
      {{ current }} · {{ variants.find((v) => v.key === current)?.label ?? '' }}
    </span>
    <button class="arr" title="下一个变体(快捷键 .)" @click="cycle(1)"><Icon name="chevron-right" /></button>
    <slot />
  </div>
</template>

<style scoped>
.proto-bar {
  position: fixed;
  bottom: 14px;
  left: 50%;
  transform: translateX(-50%);
  z-index: 999;
  display: flex;
  align-items: center;
  gap: 8px;
  background: var(--overlay);
  border: 1px solid var(--warning);
  border-radius: 2px;
  padding: 6px 14px;
  color: var(--text-primary);
  font-size: 12px;
  box-shadow: 0 4px 16px rgba(0, 0, 0, 0.5);
}
.proto-tag {
  background: var(--warning);
  color: var(--text-inverse);
  font-weight: 700;
  border-radius: 2px;
  padding: 1px 6px;
  font-size: 12px;
}
.page {
  color: var(--text-secondary);
}
.arr {
  background: transparent;
  border: 1px solid var(--border-strong);
  border-radius: 2px;
  color: var(--text-primary);
  cursor: pointer;
  font-size: 12px;
  padding: 1px 8px;
}
.arr:hover {
  border-color: var(--warning);
  color: var(--warning-text);
}
.cur {
  min-width: 180px;
  text-align: center;
  font-family: var(--mono, monospace);
}
</style>

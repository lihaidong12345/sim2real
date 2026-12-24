<script setup lang="ts">
/**
 * 线性 SVG 图标（票104 P0-6：全站禁 emoji）。
 * 图形定义在 App.vue 的 <svg><defs> 精灵表，本组件只负责引用与尺寸。
 */
defineProps<{ name: string; size?: number }>()
</script>

<template>
  <svg class="ui-icon" :width="size ?? 14" :height="size ?? 14" viewBox="0 0 16 16" aria-hidden="true">
    <use :href="`#icon-${name}`" />
  </svg>
</template>

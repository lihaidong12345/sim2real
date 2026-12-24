<script setup lang="ts">
import { ref } from 'vue'
import { useClickOutside } from '@/composables/useClickOutside'

/* —— 票 106 P1-4/P2-4 用户菜单：顶栏右侧「用户 / 版本」形态（原型语言 OPS-CHEN / v*）。
 * 版本对齐 sidebar-foot 真实版本 v0.4.0（票例 v2.4.1 为原型虚构值，不采用）。
 * 菜单项：主题切换=入口占位（浅色主题=P2-7 留雾：需先有设计令牌体系[票 103/109 产物]，
 * map.md 雾区在册）；账号信息/退出=产品化底座不纳入本轮（102-Q3 拍板），占位禁用。 —— */
const APP_VERSION = 'v0.4.0'
const open = ref(false)
const root = ref<HTMLElement | null>(null)
useClickOutside(root, () => (open.value = false))

function toggle() {
  open.value = !open.value
}
</script>

<template>
  <div ref="root" class="user-root">
    <button class="user-chip" :class="{ on: open }" data-test="user-menu" aria-label="用户菜单" :title="`本地操作员 OPS-CHEN · ${APP_VERSION}`" @click="toggle">
      <svg viewBox="0 0 16 16" aria-hidden="true"><use href="#icon-user" /></svg>
      <span class="user-name mono">OPS-CHEN</span>
      <span class="user-sep">/</span>
      <span class="user-ver mono">{{ APP_VERSION }}</span>
      <svg class="user-chev" viewBox="0 0 16 16" aria-hidden="true"><use href="#icon-chevron-down" /></svg>
    </button>
    <div v-if="open" class="user-panel">
      <div class="user-panel-head">
        <div class="user-panel-name">OPS-CHEN</div>
        <div class="user-panel-sub mono">本地操作员 · {{ APP_VERSION }}</div>
      </div>
      <div class="user-item disabled" title="账号信息：产品化底座不纳入本轮（票 102-Q3 拍板）">
        账号信息 <span class="tag roadmap">占位</span>
      </div>
      <div
        class="user-item disabled"
        title="浅色主题 = UI 方案 P2-7（体验方案 §3.3）留雾：需先有设计令牌体系（票 103/109 产物）才谈切换"
      >
        主题切换 <span class="tag roadmap">P2-7 留雾</span>
      </div>
      <div class="user-item disabled" title="退出登录：产品化底座不纳入本轮（票 102-Q3 拍板）">
        退出登录 <span class="tag roadmap">占位</span>
      </div>
    </div>
  </div>
</template>

<style scoped>
.user-root { position: relative; }
.user-chip {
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
  transition: background .12s;
}
.user-chip:hover, .user-chip.on { background: var(--bg-hover); color: var(--text-primary); }
.user-chip svg { width: 14px; height: 14px; stroke: currentColor; fill: none; stroke-width: 1.5; }
.user-chev { width: 10px !important; height: 10px !important; }
.user-name { color: var(--text-primary); }
.user-sep { color: var(--text-muted); }
.user-ver { color: var(--accent-text); }
.user-panel {
  position: absolute;
  top: 32px;
  right: 0;
  width: 220px;
  background: var(--bg-panel);
  border: 1px solid var(--border);
  box-shadow: 0 6px 24px rgba(0, 0, 0, .5);
  z-index: 800;
}
.user-panel-head { padding: 10px 12px; border-bottom: 1px solid var(--border-subtle); }
.user-panel-name { font-size: 13px; font-weight: 600; color: var(--text-primary); }
.user-panel-sub { font-size: 11px; color: var(--text-secondary); margin-top: 2px; }
.user-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 8px 12px;
  font-size: 12px;
  color: var(--text-primary);
  border-bottom: 1px solid var(--border-subtle);
}
.user-item:last-child { border-bottom: none; }
.user-item.disabled { cursor: default; color: var(--text-secondary); }
</style>

<script setup lang="ts">
import { computed } from 'vue'
import type { CollisionManifestDTO } from '@/api/client'

/** 票52 CoACD 报告联动面板:kept/dropped 统计 + 块清单(青=保留/红=停用,与图层同色)。
 *  监控页与航线编辑器共用;数据 = 碰撞图层工厂拉取的 manifest(含报告摘要)。 */
const props = defineProps<{ manifest: CollisionManifestDTO | null }>()

const keptChunks = computed(() => props.manifest?.chunks.filter((c) => c.kind === 'kept') ?? [])
const airChunks = computed(() => props.manifest?.chunks.filter((c) => c.kind === 'airfiller') ?? [])

function kb(size: number): string {
  return size >= 1024 * 1024 ? `${(size / 1024 / 1024).toFixed(1)} MB` : `${Math.max(1, Math.round(size / 1024))} KB`
}
</script>

<template>
  <div v-if="manifest" class="collision-report">
    <div class="cr-head">碰撞几何 · {{ manifest.scene }}</div>
    <div class="cr-stats">
      <span class="dot kept"></span>保留 {{ manifest.counts.kept }}
      <span class="dot air" style="margin-left: 10px"></span>停用 {{ manifest.counts.airfiller }}
      <span class="dim">(共 {{ manifest.counts.total }})</span>
    </div>
    <div v-if="manifest.report" class="cr-report">
      CoACD {{ manifest.report.parts ?? '—' }} parts · 气腔停用
      {{ manifest.report.dropped ?? '—' }} 块 / {{ manifest.report.dropped_volume_m3 ?? '—' }} m³
      · 壳块 {{ manifest.report.shell_hulls ?? '—' }}
    </div>
    <div class="cr-list">
      <div v-for="c in keptChunks" :key="c.name" class="cr-item"><span class="dot kept"></span>{{ c.name }}<span class="dim">{{ kb(c.size) }}</span></div>
      <div v-for="c in airChunks" :key="c.name" class="cr-item"><span class="dot air"></span>{{ c.name }}<span class="dim">{{ kb(c.size) }}</span></div>
    </div>
  </div>
</template>

<style scoped>
.collision-report {
  background: var(--overlay);
  border: 1px solid var(--border);
  border-radius: 2px;
  padding: 8px 10px;
  color: var(--text-primary);
  font-size: 12px;
  max-height: 260px;
  width: 240px;
  display: flex;
  flex-direction: column;
  gap: 5px;
  pointer-events: auto;
}
.cr-head {
  font-weight: 600;
  color: var(--accent-text);
}
.cr-stats {
  display: flex;
  align-items: center;
  gap: 4px;
}
.cr-report {
  color: var(--text-secondary);
  border-top: 1px solid var(--border);
  padding-top: 4px;
}
.cr-list {
  overflow-y: auto;
  border-top: 1px solid var(--border);
  padding-top: 4px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.cr-item {
  display: flex;
  align-items: center;
  gap: 5px;
  font-family: ui-monospace, monospace;
  font-size: 12px;
  white-space: nowrap;
}
.cr-item .dim {
  margin-left: auto;
}
.dim {
  color: var(--text-secondary);
}
.dot {
  width: 8px;
  height: 8px;
  border-radius: 2px;
  flex: none;
}
.dot.kept {
  background: var(--accent-text);
}
.dot.air {
  background: var(--status-error);
}
</style>

<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref } from 'vue'
import { systemApi, type ResourceSampleDTO } from '@/api/client'

/* —— 票 106 P1-4 GPU 算力切换栏（2026-11-28 拍板口径：三档展示+本机真实读数）——
 * 三档卡=展示态（演示形态，显存占用为示意数据并标注——design-spec「示意数据」规范）；
 * 本机段=/api/system/resources 真实采样（nvidia-smi，与算力中心同源，30s 轮询）。 —— */
const TIERS = [
  { id: 'rtx4090', name: 'RTX 4090', short: '4090', memTotalGb: 24, demoUsedGb: 13.8 },
  { id: 'r9700', name: 'Radeon AI PRO R9700', short: 'R9700', memTotalGb: 32, demoUsedGb: 11.2 },
  { id: 'mtts5000', name: 'MTT S5000', short: 'S5000', memTotalGb: 32, demoUsedGb: 13.1 },
]
const selectedTier = ref(TIERS[0].id)
const tier = computed(() => TIERS.find((t) => t.id === selectedTier.value) ?? TIERS[0])
const tierPct = computed(() => Math.round((tier.value.demoUsedGb / tier.value.memTotalGb) * 100))

const sample = ref<ResourceSampleDTO | null>(null)
let timer: number | undefined

async function refresh() {
  sample.value = await systemApi.getResources().catch(() => null)
}

onMounted(() => {
  void refresh()
  timer = window.setInterval(refresh, 30_000)
})
onUnmounted(() => window.clearInterval(timer))

const localGpu = computed(() => sample.value?.gpu ?? null)
const localPct = computed(() =>
  localGpu.value ? Math.round((localGpu.value.mem_used_mb / localGpu.value.mem_total_mb) * 100) : null,
)
</script>

<template>
  <div class="gpu-bar" :title="'GPU 算力切换栏（票 106 P1-4）：三档为展示态，本机段为真实采样'">
    <div class="gpu-tiers">
      <button
        v-for="t in TIERS"
        :key="t.id"
        class="gpu-tier-btn"
        :class="{ active: t.id === selectedTier }"
        :title="`${t.name} · 算力档位演示（示意数据）`"
        @click="selectedTier = t.id"
      >{{ t.short }}</button>
    </div>
    <div class="gpu-usage" :title="`${tier.name} · 显存占用示意：${tier.demoUsedGb} / ${tier.memTotalGb} GB`">
      <div class="gpu-bar-track">
        <div class="gpu-bar-fill" :style="{ width: tierPct + '%' }"></div>
      </div>
      <span class="gpu-usage-val mono">{{ tier.demoUsedGb }} / {{ tier.memTotalGb }}GB</span>
      <span class="gpu-demo-tag">示意</span>
    </div>
    <div class="gpu-local">
      <span class="gpu-local-label">本机</span>
      <template v-if="localGpu">
        <span class="gpu-bar-track slim">
          <div class="gpu-bar-fill real" :style="{ width: (localPct ?? 0) + '%' }"></div>
        </span>
        <span class="gpu-local-val mono" :title="`${localGpu.name} · 真实采样（nvidia-smi）：显存 ${localGpu.mem_used_mb}/${localGpu.mem_total_mb}MB · 利用率 ${localGpu.util_pct}% · ${localGpu.temp_c}°C`">
          {{ Math.round(localGpu.mem_used_mb / 1024 * 10) / 10 }}/{{ Math.round(localGpu.mem_total_mb / 1024 * 10) / 10 }}GB · {{ localGpu.util_pct }}%
        </span>
      </template>
      <span v-else class="gpu-local-val mono">GPU 未检测到</span>
    </div>
  </div>
</template>

<style scoped>
.gpu-bar {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 3px 10px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
}
.gpu-tiers { display: flex; border: 1px solid var(--border); }
.gpu-tier-btn {
  padding: 2px 8px;
  font-size: 12px;
  font-family: var(--mono);
  cursor: pointer;
  color: var(--text-secondary);
  background: transparent;
  border: none;
  border-right: 1px solid var(--border);
  transition: background .12s, color .12s;
}
.gpu-tier-btn:last-child { border-right: none; }
.gpu-tier-btn.active { background: var(--accent-dim); color: var(--text-on-accent); }
.gpu-tier-btn:hover:not(.active) { background: var(--bg-hover); }
.gpu-usage { display: flex; align-items: center; gap: 6px; }
.gpu-bar-track {
  width: 64px;
  height: 5px;
  background: var(--bg-root);
  border: 1px solid var(--border);
}
.gpu-bar-track.slim { width: 46px; }
.gpu-bar-fill { height: 100%; background: var(--viz-2); }
.gpu-bar-fill.real { background: var(--accent); }
.gpu-usage-val, .gpu-local-val { font-size: 12px; color: var(--text-secondary); white-space: nowrap; }
.gpu-demo-tag {
  font-size: 10px;
  color: var(--text-secondary);
  border: 1px dashed var(--border-strong);
  padding: 0 3px;
}
.gpu-local { display: flex; align-items: center; gap: 6px; padding-left: 10px; border-left: 1px solid var(--border); }
.gpu-local-label { font-size: 11px; color: var(--text-muted); letter-spacing: .5px; }
/* 窄屏守卫（票 107 将建统一断点体系；此处只做顶栏不破版最小守卫） */
@media (max-width: 1680px) {
  .gpu-usage { display: none; }
}
@media (max-width: 1280px) {
  .gpu-bar { display: none; }
}
</style>

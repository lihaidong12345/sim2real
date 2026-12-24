<script setup lang="ts">
/* 票91 刀7:YOLO 训练效果页(对标 /dog-replay 定位:训练产出怎么看的独立页)。
 * 曲线 = /api/m4/runs/{name}/progress(progress.csv 列名 m4stats 口径,映射回 YOLO 语义);
 * 产物图 = /api/yolo/runs/{name}/plot(白名单 PNG → dataURL):val_batch labels/pred 并排、
 * 混淆矩阵、PR 族曲线。轮询 5s 只刷曲线(训练中实时);产物图按 run 变更/手动刷新拉取。 */
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { api, type M4RunProgress, type M4RunSummary, type YoloPlotDTO } from '@/api/client'
import Icon from '@/components/Icon.vue'
import LineChart from '@/components/dog/LineChart.vue'
import { useYoloProgress } from '@/composables/yoloProgress'

const runs = ref<M4RunSummary[]>([])
const runName = ref('')
const progress = ref<M4RunProgress | null>(null)
const plots = ref<string[]>([])
const plotUrls = ref<Record<string, string>>({})
const loadingPlots = ref(false)
let pollTimer: number | undefined

const yoloRuns = computed(() =>
  runs.value
    .filter((r) => r.profile === 'yolo')
    .sort((a, b) => (b.episodes ?? 0) - (a.episodes ?? 0) || b.name.localeCompare(a.name)),
)

async function loadRuns() {
  runs.value = (await api.listM4Runs().catch(() => [])) as M4RunSummary[]
  if (!runName.value && yoloRuns.value.length) runName.value = yoloRuns.value[0].name
}

async function loadPlots(name: string) {
  if (!name) return
  const list = await api.yoloPlots(name).catch(() => null)
  plots.value = list?.plots ?? []
  loadingPlots.value = true
  const next: Record<string, string> = {}
  await Promise.all(
    plots.value.map(async (f) => {
      const d: YoloPlotDTO | null = await api.yoloPlot(name, f).catch(() => null)
      if (d) next[f] = d.data_url
    }),
  )
  plotUrls.value = next
  loadingPlots.value = false
}

watch(runName, async (n) => {
  progress.value = n ? await api.getM4RunProgress(n).catch(() => null) : null
  void loadPlots(n)
})

/** progress.csv 列名是 m4stats 曲线口径别名(train_yolo.py 定案),映射回 YOLO 语义。 */
const { epoch, last, metricSeries, lossSeries } = useYoloProgress(progress)
const meta = computed(() => runs.value.find((r) => r.name === runName.value) ?? null)

/** val_batchN 按组并排:labels(真值)左 pred(检出)右。 */
const valBatches = computed(() => {
  const ids = new Set(
    plots.value.map((f) => (f.match(/^val_batch(\d+)_/) ?? [])[1]).filter((v): v is string => !!v),
  )
  return [...ids].sort()
})
/** 按图内序取 val_batch 产物实际文件名(ultralytics 实存 .jpg,别硬编码扩展名)。 */
function valFile(b: string, kind: 'labels' | 'pred'): string {
  return plots.value.find((f) => f.startsWith(`val_batch${b}_${kind}.`)) ?? ''
}
const matrixPlots = computed(() => plots.value.filter((f) => f.startsWith('confusion_matrix')))
const curvePlots = computed(() => plots.value.filter((f) => /_curve\.png$/.test(f)))

function pct(v: number | null | undefined): string {
  return v == null ? '—' : `${(v * 100).toFixed(1)}%`
}

onMounted(async () => {
  await loadRuns()
  pollTimer = window.setInterval(async () => {
    if (!runName.value) return
    const p = await api.getM4RunProgress(runName.value).catch(() => null)
    if (p) progress.value = p
  }, 5000)
})
onBeforeUnmount(() => window.clearInterval(pollTimer))
</script>

<template>
  <div>
    <div class="view-head">
      <h1>缺陷分割评估</h1>
      <span class="view-sub">票91 · 缺陷分割微调产物:训练曲线 + 验证批真值/检出并排 + 混淆矩阵 + PR 曲线(对标机器狗训练回放定位)</span>
    </div>

    <div class="config-section">
      <div style="display: flex; gap: 8px; align-items: center; flex-wrap: wrap">
        <select v-model="runName" class="form-input" style="width: 320px" aria-label="训练 run">
          <option value="" disabled>选择训练 run…</option>
          <option v-for="r in yoloRuns" :key="r.name" :value="r.name">
            {{ r.name }}（epoch {{ r.episodes ?? '—' }}{{ r.wall_time_s ? ` · ${Math.round(r.wall_time_s)}s` : '' }}）
          </option>
        </select>
        <button class="btn" @click="loadRuns(); runName && loadPlots(runName)">刷新</button>
        <span class="stat-sub" v-if="!yoloRuns.length">暂无 YOLO 训练 run——先在作业仿真配置发起 yolo_finetune 任务</span>
      </div>
    </div>

    <template v-if="runName">
      <div class="config-section">
        <div class="config-section-title">
          训练进度 · epoch {{ epoch ?? '—' }}
          <span v-if="meta" class="stat-sub" style="margin-left: 8px">模型 {{ meta.robot }} · 数据 {{ meta.rows }} epoch 采样</span>
        </div>
        <div style="display: flex; gap: 14px; flex-wrap: wrap; margin-bottom: 10px">
          <div class="stat-sub" style="text-align: center; min-width: 90px"><b style="font-size: 20px; display: block">{{ pct(last.p) }}</b>Precision</div>
          <div class="stat-sub" style="text-align: center; min-width: 90px"><b style="font-size: 20px; display: block">{{ pct(last.r) }}</b>Recall</div>
          <div class="stat-sub" style="text-align: center; min-width: 90px"><b style="font-size: 20px; display: block">{{ pct(last.map50) }}</b>mAP50</div>
          <div class="stat-sub" style="text-align: center; min-width: 90px"><b style="font-size: 20px; display: block">{{ pct(last.map5095) }}</b>mAP50-95</div>
          <div class="stat-sub" style="text-align: center; min-width: 90px"><b style="font-size: 20px; display: block">{{ last.loss?.toFixed(2) ?? '—' }}</b>loss</div>
        </div>
        <div style="display: grid; grid-template-columns: 3fr 2fr; gap: 16px">
          <div>
            <div class="stat-sub" style="margin-bottom: 2px">检测指标（0-1）</div>
            <LineChart :series="metricSeries" :height="180" :y-min="0" :y-max="1" x-label="epoch" />
          </div>
          <div>
            <div class="stat-sub" style="margin-bottom: 2px">总损失</div>
            <LineChart :series="lossSeries" :height="180" x-label="epoch" />
          </div>
        </div>
      </div>

      <div class="config-section" v-if="valBatches.length">
        <div class="config-section-title">验证批:真值(左) vs 检出(右)</div>
        <div v-for="b in valBatches" :key="b" style="display: flex; gap: 12px; flex-wrap: wrap; margin-bottom: 10px">
          <figure v-for="kind in (['labels', 'pred'] as const)" :key="kind" style="margin: 0">
            <img
              v-if="plotUrls[valFile(b, kind)]"
              :src="plotUrls[valFile(b, kind)]"
              :alt="valFile(b, kind)"
              style="max-width: 480px; width: 100%; border: 1px solid var(--border); border-radius: 2px"
            />
            <figcaption class="stat-sub" style="text-align: center">val_batch{{ b }} {{ kind === 'labels' ? '真值' : '模型检出' }}</figcaption>
          </figure>
        </div>
      </div>

      <div class="config-section" v-if="matrixPlots.length || curvePlots.length">
        <div class="config-section-title">混淆矩阵与 PR 族曲线</div>
        <div style="display: flex; gap: 12px; flex-wrap: wrap">
          <figure v-for="f in [...matrixPlots, ...curvePlots]" :key="f" style="margin: 0">
            <img
              v-if="plotUrls[f]"
              :src="plotUrls[f]"
              :alt="f"
              :title="f"
              style="max-width: 420px; width: 100%; border: 1px solid var(--border); border-radius: 2px"
            />
            <figcaption class="stat-sub" style="text-align: center">{{ f }}</figcaption>
          </figure>
        </div>
      </div>

      <div class="stat-sub" style="margin-top: 10px">
        <Icon name="warn" class="inline" />验证批图源自 Kannonzaki 场景渲染(CC BY-NC-ND 4.0)——仅本地演示,不得对外再分发。
      </div>
    </template>
  </div>
</template>

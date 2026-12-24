import { computed, type Ref } from 'vue'
import type { M4RunProgress } from '@/api/client'
import type { ChartSeries } from '@/components/dog/LineChart.vue'
import { cssVar } from '@/lib/theme'

/**
 * YOLO 训练曲线映射（票 91 刀 7）：progress.csv 列名是 m4stats 曲线口径别名
 * （train_yolo.py 定案），此处映射回 YOLO 语义（P/R/mAP50/mAP50-95/loss）。
 * 票 99-S3：MonitorView（useYoloPanel）与 YoloEffectView 的两份同形实现收编于此。
 */
export function useYoloProgress(progress: Ref<M4RunProgress | null>) {
  function colIdx(name: string): number {
    return progress.value?.cols.indexOf(name) ?? -1
  }

  function series(col: string, invert = false): Array<[number, number]> {
    const p = progress.value
    if (!p) return []
    const xi = colIdx('epoch')
    const yi = colIdx(col)
    if (xi < 0 || yi < 0) return []
    const pts: Array<[number, number]> = []
    for (const r of p.rows) {
      const x = r[xi]
      const y = r[yi]
      if (x == null || y == null) continue
      pts.push([x, invert ? 1 - y : y])
    }
    return pts
  }

  const epoch = computed(() => series('epoch').at(-1)?.[0] ?? null)
  const last = computed(() => ({
    p: series('success_rate').at(-1)?.[1] ?? null,
    r: series('fall_rate').at(-1)?.[1] ?? null,
    map50: series('mean_progress').at(-1)?.[1] ?? null,
    map5095: series('ep_rew_mean').at(-1)?.[1] ?? null,
    loss: series('loss').at(-1)?.[1] ?? null,
  }))
  const metricSeries = computed<ChartSeries[]>(() => [
    { name: 'Precision', color: cssVar('--viz-5'), points: series('success_rate') },
    { name: 'Recall', color: cssVar('--viz-3'), points: series('fall_rate', true) },
    { name: 'mAP50', color: cssVar('--viz-2'), points: series('mean_progress') },
    { name: 'mAP50-95', color: cssVar('--viz-4'), points: series('ep_rew_mean') },
  ])
  const lossSeries = computed<ChartSeries[]>(() => [
    { name: 'loss', color: cssVar('--viz-6'), points: series('loss') },
  ])

  return { epoch, last, metricSeries, lossSeries }
}

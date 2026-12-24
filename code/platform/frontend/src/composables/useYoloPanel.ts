import { ref } from 'vue'
import { api, type M4RunProgress, type TaskDTO } from '@/api/client'
import { useYoloProgress } from '@/composables/yoloProgress'

/**
 * 票91 刀7 YOLO 微调面板数据源（项6/S6 自 MonitorView 抽离，行为不变）。
 * 数据 = /api/m4/runs/{task_id}/progress（run 目录名=task_id，yolo_finetune runner 定案）；
 * progress.csv 列名是 m4stats 曲线口径别名，此处映射回 YOLO 语义（P/R/mAP50/mAP50-95/loss）。
 * 轮询 5s；stopYoloPoll 由宿主在切换任务与卸载时调用（清理点保持原位）。
 */
export function useYoloPanel() {
  const yoloProg = ref<M4RunProgress | null>(null)
  const yoloTotalEpochs = ref(0)
  let yoloTimer: number | undefined

  function startYoloPoll(task: TaskDTO) {
    stopYoloPoll()
    yoloTotalEpochs.value = Number((task.params as { epochs?: number } | null)?.epochs ?? 0)
    const tick = async () => {
      yoloProg.value = await api.getM4RunProgress(task.id).catch(() => null)
    }
    void tick()
    yoloTimer = window.setInterval(tick, 5000)
  }

  function stopYoloPoll() {
    window.clearInterval(yoloTimer)
    yoloTimer = undefined
    yoloProg.value = null
  }

  const { epoch: yoloEpoch, last: yoloLast, metricSeries: yoloMetricSeries, lossSeries: yoloLossSeries } =
    useYoloProgress(yoloProg)

  return {
    yoloProg,
    yoloTotalEpochs,
    yoloEpoch,
    yoloLast,
    yoloMetricSeries,
    yoloLossSeries,
    startYoloPoll,
    stopYoloPoll,
  }
}

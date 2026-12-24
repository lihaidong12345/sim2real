/* 票 113.1：m4 训练实时遥测消费侧——/ws/tasks/{id}/telemetry 上 kind="train_metrics" 样本。
 * 后端 1Hz 发全量行窗（rows）+ 末行快照（latest）；本 composable 只做订阅/换任务重挂/
 * 卸载清场，不做聚合。无人机 trace 样本（无 kind 或 kind=drone）在此被过滤。 */
import { onBeforeUnmount, ref, watch, type Ref } from 'vue'

export interface TrainMetricRow {
  t: number
  ep: number
  success: number
  fall_rate: number
  quality: number
  reward: number | null
  loss: number | null
  steps: number | null
  fall_count: number | null
  track_rms: number
  step_rate: number | null
}

export interface TrainMetricsLatest {
  t_s: number
  episodes: number
  success_rate: number
  fall_rate: number
  reward: number | null
  step_rate: number | null
  fall_count: number | null
  track_rms: number
}

interface TrainMetricsSample {
  kind?: string
  rows?: TrainMetricRow[]
  latest?: TrainMetricsLatest
}

export function useTrainMetrics(taskId: Ref<string | null>) {
  const rows = ref<TrainMetricRow[]>([])
  const latest = ref<TrainMetricsLatest | null>(null)
  const connected = ref(false)
  let ws: WebSocket | null = null
  let closed = false
  let retry = 0
  let boundId: string | null = null

  function disconnect() {
    closed = true
    ws?.close()
    ws = null
    connected.value = false
    retry = 0
    boundId = null
    rows.value = []
    latest.value = null
  }

  function connect(id: string) {
    disconnect()
    closed = false
    boundId = id
    const open = () => {
      if (closed || boundId !== id) return
      ws = new WebSocket(`/ws/tasks/${id}/telemetry`)
      ws.onopen = () => {
        retry = 0
        connected.value = true
      }
      ws.onmessage = (ev) => {
        try {
          const data = JSON.parse(ev.data as string) as { type: string; sample?: TrainMetricsSample }
          if (data.type === 'telemetry' && data.sample?.kind === 'train_metrics') {
            rows.value = data.sample.rows ?? []
            latest.value = data.sample.latest ?? null
          }
        } catch {
          /* 非 JSON 帧（heartbeat 之外的异常形态）静默 */
        }
      }
      ws.onclose = () => {
        connected.value = false
        // 断线重连（指数退避，封顶 8s）；任务已切换/组件卸载则不再重连
        if (!closed && boundId === id) {
          const delay = Math.min(1000 * 2 ** retry, 8000)
          retry += 1
          window.setTimeout(open, delay)
        }
      }
    }
    open()
  }

  watch(taskId, (id) => {
    if (id) connect(id)
    else disconnect()
  }, { immediate: true })

  onBeforeUnmount(() => disconnect())

  return { rows, latest, connected }
}

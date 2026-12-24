import { ref } from 'vue'
import { api, type TrainingDiagnosisDTO } from '@/api/client'

/**
 * 票据 26 ④训练过程视觉诊断（项6/S6 自 MonitorView 抽离，行为不变）：
 * 3D 双视图截图 + HUD 上下文 → GLM 解读（就地展示）。
 * 截图/HUD 组装依赖宿主 3D 装配，经 deps 注入。
 */
export function useTrainingDiagnosis(deps: {
  /** 同帧显式渲染后取像素（免 preserveDrawingBuffer，票据 18 captureStill 同技法）。 */
  captureStill: () => string | null
  /** HUD 上下文（phase/speed/alt/hdg/t/fps/live/scene/demo）。 */
  hudContext: () => Record<string, unknown>
  taskId: () => string | null
}) {
  const diagBusy = ref(false)
  const diagnosis = ref<TrainingDiagnosisDTO | null>(null)
  const diagErr = ref('')

  async function runDiagnosis() {
    const img = deps.captureStill()
    if (!img) {
      diagErr.value = '3D 视图未就绪，无法截图'
      return
    }
    diagBusy.value = true
    diagErr.value = ''
    try {
      diagnosis.value = await api.trainingDiagnosis(deps.taskId(), img, deps.hudContext())
    } catch (e) {
      diagErr.value = (e as Error).message
    } finally {
      diagBusy.value = false
    }
  }

  return { diagBusy, diagnosis, diagErr, runDiagnosis }
}

export const ASSESS_LABEL: Record<string, string> = { normal: '正常', suspect: '可疑', abnormal: '异常' }

/** 0-1 比例 → 百分数文案(空值=—)。 */
export function pct(v: number | null | undefined): string {
  return v == null ? '—' : `${(v * 100).toFixed(1)}%`
}

/** Agent 域：/api/agent/*（GLM 会话/确认卡/日报/多模态①②）+ /api/visual/*（视觉诊断；票据 18/26）。 */
import { request } from '../http'

/* —— Agent GLM（M4′；契约 /api/agent/*）—— */

export interface AgentToolCallDTO {
  id: string
  type: string
  function: { name: string; arguments: string }
}

export interface AgentMessageDTO {
  role: 'user' | 'assistant' | 'tool' | 'system'
  content: string | Array<Record<string, unknown>> | null
  tool_calls?: AgentToolCallDTO[]
  tool_call_id?: string
}

export interface AgentConfirmDTO {
  id: string
  tool: 'launch_task' | 'deploy_policy'
  summary: string
  detail: Record<string, unknown>
  status: 'pending' | 'executed' | 'rejected'
  result?: Record<string, unknown>
  created_at: string
  resolved_at?: string
}

export interface AgentSessionDTO {
  id: string
  title: string
  created_at: string | null
  message_count: number
  last_message: string
  pending_confirmations: number
}

export interface AgentSessionDetailDTO extends AgentSessionDTO {
  messages: AgentMessageDTO[]
  confirmations: Record<string, AgentConfirmDTO>
}

export interface AgentTraceItemDTO {
  tool: string
  args: Record<string, unknown>
  ok: boolean
  confirm_id: string | null
}

export interface AgentTurnDTO {
  session_id: string
  reply: string
  trace: AgentTraceItemDTO[]
  confirmations: AgentConfirmDTO[]
}

export interface AgentDailyReportDTO {
  report: string
  model: string
  generated_at: string
  stats: Record<string, unknown>
}

export interface SceneAnnotationDTO {
  scene_id: string
  scene_name: string
  annotation: {
    scene_type?: string
    summary?: string
    elements?: Array<{ label: string; count?: number; location?: string; inspection_hint?: string }>
    materials?: string[]
    inspection_suggestions?: string[]
    risks?: string[]
  }
  model: string
  status: 'draft'
}

export interface MaterialSuggestDTO {
  suggestions: Array<{
    identified: string | null
    where: string
    matched: string | null
    physics: { friction: number; restitution: number; density: number; roughness: number } | null
    note: string
  }>
  model: string
  status: 'draft'
}

/* —— 视觉诊断（票据 26 / P1⑥；契约 /api/visual/*）—— */

export interface SceneQualityFindingDTO {
  metric: string
  value: string
  comment: string
}

export interface SceneQualityDTO {
  scene_id: string
  scene_name: string
  metrics: Record<string, unknown>
  report: {
    overall: 'pass' | 'warn' | 'fail'
    score_1to10?: number
    findings?: SceneQualityFindingDTO[]
    risks?: string[]
    suggestions?: string[]
  }
  model: string
  status: 'draft'
}

export interface TrainingDiagnosisDTO {
  task_id: string | null
  interpretation: {
    situation: string
    assessment: 'normal' | 'suspect' | 'abnormal'
    anomalies?: string[]
    advice?: string[]
  }
  model: string
}

export interface ChartInterpretDTO {
  title: string
  interpretation: {
    headline: string
    key_findings?: string[]
    anomalies?: string[]
    conclusion?: string
  }
  model: string
}

export const agentApi = {
  createAgentSession(title?: string): Promise<AgentSessionDTO> {
    return request('/api/agent/sessions', { method: 'POST', body: JSON.stringify({ title }) })
  },
  listAgentSessions(): Promise<AgentSessionDTO[]> {
    return request('/api/agent/sessions')
  },
  getAgentSession(id: string): Promise<AgentSessionDetailDTO> {
    return request(`/api/agent/sessions/${id}`)
  },
  sendAgentMessage(id: string, text: string, imageB64?: string): Promise<AgentTurnDTO> {
    return request(`/api/agent/sessions/${id}/messages`, {
      method: 'POST',
      body: JSON.stringify({ text, image_b64: imageB64 }),
    })
  },
  confirmAgent(id: string, confirmId: string, approved: boolean): Promise<AgentConfirmDTO> {
    return request(`/api/agent/sessions/${id}/confirm`, {
      method: 'POST',
      body: JSON.stringify({ confirm_id: confirmId, approved }),
    })
  },
  aiLaunchedTasks(): Promise<{ task_ids: string[] }> {
    return request('/api/agent/ai-launched-tasks')
  },
  dailyReport(): Promise<AgentDailyReportDTO> {
    return request('/api/agent/daily-report')
  },
  annotateScene(sceneId: string, imageB64: string): Promise<SceneAnnotationDTO> {
    return request('/api/agent/scene-annotation', {
      method: 'POST',
      body: JSON.stringify({ scene_id: sceneId, image_b64: imageB64 }),
    })
  },
  applySceneAnnotation(sceneId: string, annotation: Record<string, unknown>): Promise<{ applied: boolean }> {
    return request('/api/agent/scene-annotation/apply', {
      method: 'POST',
      body: JSON.stringify({ scene_id: sceneId, annotation }),
    })
  },
  materialSuggest(imageB64: string): Promise<MaterialSuggestDTO> {
    return request('/api/agent/material-suggest', {
      method: 'POST',
      body: JSON.stringify({ image_b64: imageB64 }),
    })
  },
  applyMaterialBindings(sceneId: string, bindings: Array<Record<string, unknown>>): Promise<{ applied: boolean }> {
    return request('/api/agent/material-bindings/apply', {
      method: 'POST',
      body: JSON.stringify({ scene_id: sceneId, bindings }),
    })
  },
  sceneQuality(sceneId: string, imageB64: string): Promise<SceneQualityDTO> {
    return request('/api/visual/scene-quality', {
      method: 'POST',
      body: JSON.stringify({ scene_id: sceneId, image_b64: imageB64 }),
    })
  },
  applySceneQuality(sceneId: string, report: Record<string, unknown>): Promise<{ applied: boolean }> {
    return request('/api/visual/scene-quality/apply', {
      method: 'POST',
      body: JSON.stringify({ scene_id: sceneId, report }),
    })
  },
  trainingDiagnosis(taskId: string | null, imageB64: string, hud: Record<string, unknown>): Promise<TrainingDiagnosisDTO> {
    return request('/api/visual/training-diagnosis', {
      method: 'POST',
      body: JSON.stringify({ task_id: taskId, image_b64: imageB64, hud }),
    })
  },
  chartInterpret(title: string, data: Record<string, unknown> | unknown[], imageB64: string): Promise<ChartInterpretDTO> {
    return request('/api/visual/chart-interpret', {
      method: 'POST',
      body: JSON.stringify({ title, data, image_b64: imageB64 }),
    })
  },
}

/** 行业域：/api/industry*（行业包清单与详情）。 */
import { request } from '../http'

export interface IndustryPackSummaryDTO {
  id: string
  name: string
  current: boolean
  summary: Record<string, unknown>
}

export interface IndustryCapabilityCell {
  status: string
  note?: string
}

export interface IndustryCapabilityRow {
  /** 被验证对象：航线 / 场景 / 故障响应 / 检出模型 / 策略。 */
  object: string
  dog: IndustryCapabilityCell
  drone: IndustryCapabilityCell
}

export interface IndustryPackDTO extends Record<string, unknown> {
  name: string
  current?: boolean
  fault_modes?: Array<{
    name: string
    scene: string
    template: string
    task_kind: string
    task_params: Record<string, unknown>
    coverage: string
    evidence?: string
  }>
  scene_packs?: Array<{ name: string; scene_asset: string; training: string }>
  capability_matrix?: { note?: string; rows?: IndustryCapabilityRow[] }
  regulations?: Array<{ title: string; status: string }>
  regulations_note?: string
}

export const industryApi = {
  listIndustryPacks(): Promise<IndustryPackSummaryDTO[]> {
    return request('/api/industry')
  },
  getIndustryPack(id: string): Promise<IndustryPackDTO> {
    return request(`/api/industry/${encodeURIComponent(id)}`)
  },
}

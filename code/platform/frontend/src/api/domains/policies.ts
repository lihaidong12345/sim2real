/** 策略域：/api/policies*（版本库/真下发/检查点导出）。 */
import { request } from '../http'
import type { HilVerify } from './waypoints'

/** 票123：狗端策略下发记录（票前旧记录仅 {gateway, at}；新记录含真下发 ack + 模拟真机验证）。 */
export interface PolicyDeployRecord {
  gateway: string
  at: string
  deploy?: string
  policy?: string
  robot?: string
  ok?: boolean
  error?: string
  active?: boolean
  note?: string
  ack?: { name: string; deployed: string[]; meta_sent: boolean; gateway_deploy_sha256: string | null }
  hil_verify?: HilVerify
}

export interface PolicyDTO {
  id: string
  name: string
  algorithm: string
  device_kind: string
  checkpoint_path: string | null
  meta: {
    manifest?: Record<string, unknown>
    /* 票119：policy_runtime.json 侧车（旧 run 未回填 = null） */
    runtime?: Record<string, unknown> | null
    model_zip?: string | null
    run_dir?: string
    origin?: string
    deploys?: PolicyDeployRecord[]
  } & Record<string, unknown>
  created_at: string | null
}

export interface EvalReportDTO {
  rel: string
  tag: string
  trained_pass: number | null
  random_pass: number | null
  trained_per_feature: Record<string, { pass: number; fall: number; mean_progress: number }>
  features: string[]
}

export interface PolicyListDTO {
  policies: PolicyDTO[]
  eval_reports: EvalReportDTO[]
}

export const policiesApi = {
  listPolicies(): Promise<PolicyListDTO> {
    return request('/api/policies')
  },
  /** 票123：策略真下发 = 登记台账 + 三件套真字节 deploy 设备网关(:8420) + sha256 对账 + 模拟真机验证 + active 记账。 */
  deployPolicy(id: string, gateway = 'mock-8420'): Promise<{ id: string; name: string; deploys: PolicyDeployRecord[]; record: PolicyDeployRecord }> {
    return request(`/api/policies/${id}/deploy`, { method: 'POST', body: JSON.stringify({ gateway }) })
  },
  policyFileUrl(id: string): string {
    return `/api/policies/${id}/file`
  },
}

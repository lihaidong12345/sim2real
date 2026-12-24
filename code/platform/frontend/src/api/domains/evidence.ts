/** 证据域：/api/evidence*（目录浏览/预览/全文下载；票据 31）。 */
import { request } from '../http'

export interface EvidenceEntryDTO {
  name: string
  rel: string
  is_dir: boolean
  size: number
  mtime: number
}

export interface EvidenceFileDTO {
  rel: string
  kind: 'text' | 'image' | 'binary' | 'image_too_large'
  size?: number
  content?: string
  truncated?: boolean
  data_url?: string
}

export const evidenceApi = {
  listEvidence(dir = ''): Promise<{ rel: string; entries: EvidenceEntryDTO[] }> {
    return request(`/api/evidence?dir=${encodeURIComponent(dir)}`)
  },
  getEvidenceFile(path: string): Promise<EvidenceFileDTO> {
    return request(`/api/evidence/file?path=${encodeURIComponent(path)}`)
  },
}

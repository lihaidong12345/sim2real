/** 数据回流域：/api/backflow*（票 115：multipart 上传/血缘/按类导入/标签队列/运行时收口）。 */
import { request } from '../http'

export interface BackflowItemDTO {
  id: string
  parent_id: string | null
  source: 'upload' | 'runtime' | 'derive'
  kind: string
  level: 'L0' | 'L1' | 'L2'
  status: string
  path: string
  sha256: string | null
  size: number
  sniffed_type: string | null
  task_id: string | null
  dest: string | null
  dest_ref: string | null
  meta: Record<string, unknown>
  error: string | null
  created_at: string | null
  children?: BackflowItemDTO[]
}

export interface BackflowUploadResult {
  batch: string
  items: Array<{ filename: string; item_id: string; kind: string; level: string; sha256: string; size: number; sniffed_type: string; path: string }>
  rejected: Array<{ filename: string; error: string }>
}

export interface ImportResult {
  item?: BackflowItemDTO
  children?: BackflowItemDTO[]
  child?: BackflowItemDTO
  metrics?: Record<string, unknown>
  detections?: number
  queue?: LabelQueueDTO
  task_id?: string
  scene_name?: string
  lines?: number
  classes?: string[]
  scene?: string
}

export interface LabelQueueItemDTO {
  qid: string
  fingerprint: string
  origin: 'cache' | 'file'
  photo_id: string
  image_rel: string | null
  source: string
  class: string | null
  conf: number | null
  box: Array<number> | null
  mask_poly: Array<Array<number>> | null
  file_rel?: string
  lines?: string[]
  file_classes?: string[]
  status: 'pending' | 'accepted' | 'rejected' | 'deleted'
  dataset?: string
  label_file?: string
  reviewed_at?: string
  reviewer?: string
  history: Array<Record<string, unknown>>
}

export interface LabelQueueDTO {
  scene: string
  items: LabelQueueItemDTO[]
}

export interface LabelDatasetDTO {
  name: string
  path: string
  images: number
  label_files: number
  has_yaml: boolean
}

export interface CollectResult {
  source: string
  registered: Array<{ path: string; kind: string }>
  skipped: number
}

const KIND_ZH: Record<string, string> = {
  photo: '照片', video: '视频', mesh: '网格', pointcloud: '点云',
  dataset_colmap: 'COLMAP 数据集', dataset_yolo: 'YOLO 数据集', label: '标注',
  ulog: 'PX4 ULog', log_bag: 'bag/mcap', telemetry: '遥测', archive: '压缩包',
  rar: 'RAR', usd: 'USD', hdf5: 'HDF5', unknown: '未知', metrics: '指标',
}

export function kindLabel(kind: string): string {
  return KIND_ZH[kind] ?? kind
}

export const backflowApi = {
  upload(files: File[]): Promise<BackflowUploadResult> {
    const fd = new FormData()
    for (const f of files) fd.append('files', f, f.name)
    return fetch('/api/backflow/upload', { method: 'POST', body: fd }).then(async (res) => {
      if (!res.ok) throw new Error(`${res.status}: ${await res.text()}`)
      return (await res.json()) as BackflowUploadResult
    })
  },
  listItems(filter: { kind?: string; level?: string; status?: string; source?: string; limit?: number } = {}):
    Promise<{ items: BackflowItemDTO[] }> {
    const q = new URLSearchParams()
    for (const [k, v] of Object.entries(filter)) if (v) q.set(k, String(v))
    return request(`/api/backflow/items?${q}`)
  },
  itemDetail(id: string): Promise<BackflowItemDTO> {
    return request(`/api/backflow/items/${id}`)
  },
  import(item_id: string, params: Record<string, unknown> = {}): Promise<ImportResult> {
    return request('/api/backflow/import', { method: 'POST', body: JSON.stringify({ item_id, params }) })
  },
  downloadUrl(id: string): string {
    return `/api/backflow/items/${id}/download`
  },
  collect(source: string, extra: Record<string, unknown> = {}): Promise<CollectResult> {
    return request('/api/backflow/collect', { method: 'POST', body: JSON.stringify({ source, ...extra }) })
  },
  labelQueues(): Promise<{ queues: Array<{ scene: string; counts: Record<string, number>; total: number }> }> {
    return request('/api/backflow/labels/queues')
  },
  labelQueue(scene: string): Promise<LabelQueueDTO> {
    return request(`/api/backflow/labels/${encodeURIComponent(scene)}/queue`)
  },
  labelReview(scene: string, body: { action: string; qids: string[]; target_class?: string; reviewer?: string; dataset?: string }):
    Promise<{ scene: string; touched: number; counts: Record<string, number>; dataset: string | null }> {
    return request(`/api/backflow/labels/${encodeURIComponent(scene)}/review`, {
      method: 'POST', body: JSON.stringify(body),
    })
  },
  labelDatasets(): Promise<{ datasets: LabelDatasetDTO[] }> {
    return request('/api/backflow/labels/datasets')
  },
}

/** 缺陷域：/api/defects/*（检出/报告/渲染图/实拍回灌；票90 刀2/3 + 票91 刀8/9）。 */
import { request } from '../http'

/** 票90 刀2:缺陷检出(YOLO11-seg 推理,像素反投影回 ENU;instance_id=场景 meta.defects 常驻实例)。 */
export interface DefectDetection {
  class: string
  conf: number
  pixel: number[]
  enu: number[]
  instance_id: string | null
  align_err_m?: number | null // 票91 刀9:反投影簇中心 vs 注册实例位(m)
  ray_spread_m?: number | null // 票91 刀9:轮廓多射线交点离散度(m)
}

export interface DefectDetectDTO {
  scene: string
  model: string | null
  photos: Array<{ photo_id: string; rgb: string; pos_enu: number[]; detections: DefectDetection[] }>
  totals: Record<string, number>
}

/** 票91 刀8:遥测实拍回灌返回(photo_id=live_*,检出已并入场景缓存)。 */
export interface DefectIngestDTO {
  photo_id: string
  detections: DefectDetection[]
  totals: Record<string, number>
}

/** 票90 刀3:缺陷报告(逐拍摄点每类 top-1 + 逐实例命中)。 */
export interface DefectReportDTO {
  scene: string
  model: string | null
  photos: Array<{ photo_id: string; pos_enu: number[]; source?: 'render' | 'real'; n_raw: number; top: DefectDetection[] }>
  instances: Array<{ instance_id: string; class: string; hits: string[]; best_conf: number }>
  totals: Record<string, number>
  totals_top1: Record<string, number>
}

export const defectsApi = {
  /** 票90 刀2:缺陷检出(YOLO 推理+检出回 3D;编辑器 3D 标注与报告页同源)。 */
  detectDefects(scene: string, refresh = false): Promise<DefectDetectDTO> {
    return request('/api/defects/detect', { method: 'POST', body: JSON.stringify({ scene, refresh }) })
  },
  /** 票90 刀3:缺陷报告数据源(逐拍摄点每类 top-1+逐实例命中+汇总)。 */
  defectReport(scene: string): Promise<DefectReportDTO> {
    return request(`/api/defects/report/${encodeURIComponent(scene)}`)
  },
  /** 票90 刀3:拍摄点渲染图 dataURL(报告显示与 HTML 导出共用)。 */
  defectPhoto(scene: string, photoId: string): Promise<{ photo_id: string; data_url: string }> {
    return request(`/api/defects/photo/${encodeURIComponent(scene)}/${encodeURIComponent(photoId)}`)
  },
  /** 票91 刀8:遥测实拍回灌(teleop 拍照 PNG+机位 ENU → 推理+反投影 → 检出缓存并入)。 */
  defectIngest(body: {
    scene: string
    image: string
    pos_enu: number[]
    dir_enu: number[]
    vfov_deg?: number
  }): Promise<DefectIngestDTO> {
    return request('/api/defects/ingest', { method: 'POST', body: JSON.stringify(body) })
  },
}

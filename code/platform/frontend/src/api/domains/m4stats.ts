/** M4/YOLO 训练产物域：/api/m4/*（狗训练曲线+回放；票88）+ /api/yolo/*（训练效果页；票91 刀7）。 */
import { request } from '../http'

/* —— M4 狗训练曲线+回放（票88）—— */

/** 训练 run 摘要（progress.csv + train_meta.json 聚合）。 */
export interface M4RunSummary {
  name: string
  source: 'v1' | 'platform'
  profile: 'default' | 'velocity' | 'yolo' // 票90 刀2:yolo 微调曲线同口径入册
  robot: string
  steps: number | null
  episodes: number | null
  wall_time_s: number | null
  cols: string[]
  curve_cols: string[]
  rows: number
  last: Record<string, number | null> | null
  /** 票 112.2.1:超参表(train_meta.json 透出;旧 run 缺键 = null)。 */
  hyper: {
    seed: number | null
    learning_rate: number | null
    feature_probs: Record<string, number> | null
    reward: Record<string, unknown> | null
    dr: Record<string, unknown> | null
  }
  /** 票 112.2.1:命名/标签/备注(run_notes.json 边车;缺省 = 空值)。 */
  label: string | null
  tags: string[]
  note: string | null
}

/** 票 112.2.1:run 命名/标签/备注(全字段可选 = 局部更新)。 */
export interface RunNotes {
  label: string | null
  tags: string[]
  note: string | null
  updated_at: string | null
}

/** progress 全量行：与 cols 等长，数值列缺失/空串=null。 */
export interface M4RunProgress {
  name: string
  cols: string[]
  rows: Array<Array<number | null>>
}

/** 可回放 run 摘要：ckpt 采集（run=训练 run 名）或网关任务产物（run='_gateway'）。 */
export interface M4RolloutSummary {
  run: string
  ckpt: string
  id: string
  result: string | null
  progress: number | null
  rows: number | null
  steps: number | null
  policy: string | null
  robot: string | null
  ended_at: string | null
}

/** 回放数据：log.csv 按值解析（旧 6+12 列 / 票88 起尾追加 cmd_vy/cmd_wyaw/base_x/base_y/quat_*）。 */
export interface M4RolloutDetail {
  run: string
  ckpt: string
  meta: Record<string, unknown> & { result?: string; progress?: number; steps?: number; robot?: string }
  cols: string[]
  rows: Array<Array<number | null>>
}

/* —— YOLO 训练效果页（票91 刀7）—— */

/** run 目录白名单产物 PNG 清单。 */
export interface YoloPlotsDTO {
  name: string
  plots: string[]
}

/** 单张产物 PNG dataURL。 */
export interface YoloPlotDTO {
  file: string
  data_url: string
}

export const m4statsApi = {
  listM4Runs(q?: string): Promise<M4RunSummary[]> {
    const suffix = q ? `?q=${encodeURIComponent(q)}` : ''
    return request(`/api/m4/runs${suffix}`)
  },
  getM4RunProgress(name: string): Promise<M4RunProgress> {
    return request(`/api/m4/runs/${encodeURIComponent(name)}/progress`)
  },
  /** 票 112.2.1:写 run 命名/标签/备注(run_notes.json 边车,局部更新)。 */
  putRunNotes(name: string, body: Partial<RunNotes>): Promise<RunNotes> {
    return request(`/api/m4/runs/${encodeURIComponent(name)}/notes`, {
      method: 'PUT',
      body: JSON.stringify(body),
    })
  },
  listM4Rollouts(): Promise<M4RolloutSummary[]> {
    return request('/api/m4/rollouts')
  },
  getM4Rollout(run: string, ckpt: string): Promise<M4RolloutDetail> {
    return request(`/api/m4/rollouts/${encodeURIComponent(run)}/${encodeURIComponent(ckpt)}`)
  },
  /** YOLO 训练效果页:run 目录白名单产物 PNG(曲线复用 getM4RunProgress;票91 刀7)。 */
  yoloPlots(name: string): Promise<YoloPlotsDTO> {
    return request(`/api/yolo/runs/${encodeURIComponent(name)}/plots`)
  },
  yoloPlot(name: string, file: string): Promise<YoloPlotDTO> {
    return request(`/api/yolo/runs/${encodeURIComponent(name)}/plot?file=${encodeURIComponent(file)}`)
  },
}

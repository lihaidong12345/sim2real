/** 遥操作域：/api/teleop/*（会话启停/状态；票89 狗端 + 票94 无人机扩展）。 */
import { request } from '../http'

export interface TeleopSession {
  status: 'running' | 'idle'
  robot: string | null
  port: number
  policy: string | null
  started_at: number | null
  renewals?: number
  pid: number | null
  /* 票94 无人机端扩展 */
  scene?: string | null
  fence?: number
  /* 票91:矩形围栏(spawn 相对 NED 米);缺省=旧方形 fence 口径 */
  fence_box?: { n: [number, number]; e: [number, number] } | null
  fsm?: string | null
}

export const teleopApi = {
  teleopStart(robot: string): Promise<TeleopSession> {
    return request('/api/teleop/start', { method: 'POST', body: JSON.stringify({ robot }) })
  },
  teleopStop(): Promise<TeleopSession> {
    return request('/api/teleop/stop', { method: 'POST' })
  },
  teleopStatus(): Promise<TeleopSession> {
    return request('/api/teleop/status')
  },
}

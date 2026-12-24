/** 设备域：/api/devices*（列表状态聚合 + 机器人设备 CRUD；票据 30 设备池）。 */
import { request } from '../http'

export interface DeviceDTO {
  id: string
  name: string
  kind: string
  type?: string
  model?: string | null
  status: string
  meta: Record<string, unknown>
  running_task_id?: string | null
  updated_at: string | null
}

export const devicesApi = {
  listDevices(): Promise<DeviceDTO[]> {
    return request('/api/devices')
  },
  createDevice(body: { name: string; kind: string; model: string }): Promise<DeviceDTO> {
    return request('/api/devices', { method: 'POST', body: JSON.stringify(body) })
  },
  updateDevice(id: string, body: { name?: string; status?: 'online' | 'offline' }): Promise<{ id: string; name: string; status: string }> {
    return request(`/api/devices/${id}`, { method: 'PATCH', body: JSON.stringify(body) })
  },
  deleteDevice(id: string): Promise<{ deleted: string }> {
    return request(`/api/devices/${id}`, { method: 'DELETE' })
  },
}

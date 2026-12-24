/** REST 客户端聚合出口（契约见票据 08）。

项6/S4 分域：实态在 ./domains/*（每域自含 DTO+方法）与 ./http（fetch 基座）。
本文件保留聚合 `api` 对象与全量类型 re-export——**视图 import 面零变化**
（`import { api, type TaskDTO } from '@/api/client'` 照旧）；新代码可按域
`import { tasksApi, type TaskDTO } from '@/api/domains/tasks'` 渐进迁移。
*/
export * from './domains/tasks'
export * from './domains/system'
export * from './domains/scenes'
export * from './domains/defects'
export * from './domains/waypoints'
export * from './domains/policies'
export * from './domains/devices'
export * from './domains/evidence'
export * from './domains/industry'
export * from './domains/agent'
export * from './domains/m4stats'
export * from './domains/teleop'
export * from './domains/patrol'
export * from './domains/mapping'
export * from './domains/maps'
export * from './domains/backflow'

import { agentApi } from './domains/agent'
import { backflowApi } from './domains/backflow'
import { defectsApi } from './domains/defects'
import { devicesApi } from './domains/devices'
import { evidenceApi } from './domains/evidence'
import { industryApi } from './domains/industry'
import { m4statsApi } from './domains/m4stats'
import { policiesApi } from './domains/policies'
import { scenesApi } from './domains/scenes'
import { systemApi } from './domains/system'
import { tasksApi } from './domains/tasks'
import { teleopApi } from './domains/teleop'
import { patrolApi } from './domains/patrol'
import { mappingApi } from './domains/mapping'
import { mapsApi } from './domains/maps'
import { waypointsApi } from './domains/waypoints'

export const api = {
  ...tasksApi,
  ...systemApi,
  ...scenesApi,
  ...defectsApi,
  ...waypointsApi,
  ...policiesApi,
  ...devicesApi,
  ...evidenceApi,
  ...industryApi,
  ...agentApi,
  ...m4statsApi,
  ...teleopApi,
  ...patrolApi,
  ...mappingApi,
  ...mapsApi,
  ...backflowApi,
}

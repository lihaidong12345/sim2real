import { createRouter, createWebHistory } from 'vue-router'

const router = createRouter({
  history: createWebHistory(),
  routes: [
    { path: '/', name: 'task-center', component: () => import('@/views/TaskCenterView.vue') },
    { path: '/scenes', name: 'scenes', component: () => import('@/views/ScenesView.vue') },
    { path: '/training', name: 'training', component: () => import('@/views/TrainingView.vue') },
    { path: '/monitor', name: 'monitor', component: () => import('@/views/MonitorView.vue') },
    { path: '/dog-replay', name: 'dog-replay', component: () => import('@/views/DogReplayView.vue') },
    { path: '/yolo-effect', name: 'yolo-effect', component: () => import('@/views/YoloEffectView.vue') },
    { path: '/dog-teleop', name: 'dog-teleop', component: () => import('@/views/DogTeleopView.vue') },
    { path: '/dog-patrol', name: 'dog-patrol', component: () => import('@/views/DogPatrolView.vue') }, // 票118
    { path: '/dog-mapping', name: 'dog-mapping', component: () => import('@/views/MapAcquisitionView.vue') }, // 票216 3D建图采集(双模式拆分·与巡检并列)
    { path: '/dog-patrol-replay', name: 'dog-patrol-replay', component: () => import('@/views/DogPatrolReplayView.vue') }, // 票206 巡检会话回放(并列路由)
    { path: '/drone-teleop', name: 'drone-teleop', component: () => import('@/views/DroneTeleopView.vue') },
    { path: '/strategy', name: 'strategy', component: () => import('@/views/StrategyView.vue') },
    { path: '/devices', name: 'devices', component: () => import('@/views/DevicesView.vue') },
    { path: '/replay', name: 'replay', component: () => import('@/views/ReplayView.vue') },
    { path: '/evidence', name: 'evidence', component: () => import('@/views/EvidenceView.vue') },
    { path: '/data-return', name: 'data-return', component: () => import('@/views/DataReturnView.vue') },
    { path: '/route-editor', name: 'route-editor', component: () => import('@/views/RouteEditorView.vue') },
    { path: '/defects-report', name: 'defects-report', component: () => import('@/views/DefectReportView.vue') },
    { path: '/industry', name: 'industry', component: () => import('@/views/IndustryView.vue') },
    { path: '/compute', name: 'compute', component: () => import('@/views/ComputeView.vue') },
    { path: '/ai-tasks', name: 'ai-task-center', component: () => import('@/views/AITaskCenterView.vue') },
    { path: '/:pathMatch(.*)*', redirect: '/' },
  ],
})

export default router

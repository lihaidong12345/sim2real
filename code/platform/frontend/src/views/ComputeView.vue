<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'
import { api, type QueueDTO, type ResourceSampleDTO, type TaskDTO } from '@/api/client'
import Icon from '@/components/Icon.vue'
import { useTaskStore } from '@/stores/tasks'

const taskStore = useTaskStore()

const res = ref<ResourceSampleDTO | null>(null)
const queue = ref<QueueDTO | null>(null)
const tasks = ref<TaskDTO[]>([])
let timer: number | undefined
let frameTimer: number | undefined

const gpu = computed(() => res.value?.gpu ?? null)
const gpuPct = computed(() => (gpu.value ? Math.round((gpu.value.mem_used_mb / gpu.value.mem_total_mb) * 100) : 0))

const flowTask = computed(() => {
  const active = queue.value?.tasks ?? []
  return active.find((t) => t.status === 'running') ?? active[0] ?? null
})
const flowSteps = computed(() => {
  const t = flowTask.value
  const st = t?.status ?? 'queued'
  const idxOf = (name: string) => (st === name ? 'active' : '')
  // 阶段条按任务状态机推导（排队→运行→收尾→终态）
  const stages: Array<{ label: string; cls: string }> = [
    { label: '排队（令牌等待）', cls: st !== 'queued' ? 'done' : idxOf('queued') },
    { label: '链路执行', cls: st === 'running' ? 'active' : ['done', 'failed', 'cancelled'].includes(st) ? 'done' : '' },
    { label: '证据索引', cls: ['done', 'failed'].includes(st) ? 'done' : '' },
    { label: t ? (st === 'done' ? '完成' : st === 'failed' ? '失败' : st === 'cancelled' ? '已取消' : '终态') : '终态', cls: st === 'done' ? 'done' : st === 'failed' ? 'error' : '' },
  ]
  return stages
})

async function poll() {
  res.value = await api.getResources().catch(() => res.value)
  queue.value = await api.getQueue().catch(() => queue.value)
  tasks.value = await api.listTasks(20).catch(() => tasks.value)
}

onMounted(() => {
  void taskStore.initialLoad()
  void poll()
  timer = window.setInterval(poll, 3000)
})

onBeforeUnmount(() => {
  window.clearInterval(timer)
  if (frameTimer) window.clearInterval(frameTimer)
})

/* 成本核算为演示标注（gap-analysis #20：单机档位，演示数据标注） */
const costRows = computed(() =>
  tasks.value
    .filter((t) => t.status === 'done')
    .slice(0, 5)
    .map((t) => ({
      name: t.name,
      kind: t.kind,
      spec: t.resource_tokens.includes('gpu') ? 'RTX 4070 Ti SUPER · 16GB' : 'SITL（CPU/GPU 轻载）',
      cost: t.resource_tokens.includes('gpu') ? '¥0.5' : '¥0.1',
    })),
)
</script>

<template>
  <div>
    <div class="view-head">
      <h1>算力中心</h1>
      <span class="view-sub">M3′ · 单机简化版 · CPU/内存/磁盘/GPU 真实采样（3s 刷新）+ 资源令牌互斥 + 任务队列</span>
    </div>

    <div class="pool-grid layout-collapse">
      <div class="pool-card main-pool">
        <div class="pool-name">本地训练池 · {{ gpu?.name ?? 'GPU 未检测到（nvidia-smi）' }}</div>
        <div class="pool-util-row">
          <div class="pool-util-item">
            <span class="stat-label">显存</span>
            <span class="pool-util">{{ gpu ? `${Math.round(gpu.mem_used_mb)} / ${Math.round(gpu.mem_total_mb)} MB` : '—' }}</span>
          </div>
          <div class="pool-util-item">
            <span class="stat-label">GPU 利用率</span>
            <span class="pool-util">{{ gpu ? gpu.util_pct + '%' : '—' }}</span>
          </div>
          <div class="pool-util-item">
            <span class="stat-label">温度</span>
            <span class="pool-util">{{ gpu ? gpu.temp_c + '°C' : '—' }}</span>
          </div>
        </div>
        <div class="progress-bar-bg" style="margin-top: 8px"><div class="progress-bar-fill" :style="{ width: gpuPct + '%' }"></div></div>
      </div>
      <div class="pool-card">
        <div class="pool-name">主机 · {{ res?.cores ?? '—' }} 核 CPU</div>
        <div class="pool-util-row">
          <div class="pool-util-item">
            <span class="stat-label">CPU</span>
            <span class="pool-util">{{ res ? res.cpu_pct.toFixed(0) + '%' : '—' }}</span>
          </div>
          <div class="pool-util-item">
            <span class="stat-label">内存</span>
            <span class="pool-util">{{ res ? `${res.ram.used_gb} / ${res.ram.total_gb} GB` : '—' }}</span>
          </div>
          <div class="pool-util-item">
            <span class="stat-label">磁盘 {{ res?.disk.drive }}</span>
            <span class="pool-util">{{ res ? `${res.disk.used_gb} / ${res.disk.total_gb} GB` : '—' }}</span>
          </div>
        </div>
        <div class="progress-bar-bg" style="margin-top: 8px"><div class="progress-bar-fill" :style="{ width: (res?.ram.pct ?? 0) + '%' }"></div></div>
      </div>
      <div class="pool-card demo-pool">
        <div class="pool-name">多节点资源池 <span class="tag" style="margin-left: 6px">示意数据</span></div>
        <div class="stat-sub" style="line-height: 1.8">
          国产信创池 / 边缘节点 / 集群调度为多节点形态：<br />定位外不做，保留档位文案（gap-analysis C 级/定位外）。
        </div>
      </div>
    </div>

    <div class="panel-title" style="margin: 18px 0 10px">资源令牌（互斥错峰）</div>
    <div class="token-row">
      <div v-for="t in res?.tokens ?? []" :key="t.token" class="token-card" :class="{ held: t.held }">
        <span class="mono">{{ t.token }}</span>
        <span class="tag" :class="t.held ? 'running' : ''">{{ t.held ? `占用 ${t.task_id?.slice(0, 8)}` : '空闲' }}</span>
      </div>
    </div>

    <div class="panel-title" style="margin: 18px 0 10px">仿真工作流 · {{ flowTask ? flowTask.name : '（无活动任务）' }}</div>
    <div class="flow-steps">
      <div v-for="s in flowSteps" :key="s.label" class="flow-step" :class="s.cls">
        <div class="flow-step-title"><Icon v-if="s.cls === 'done'" name="check" class="inline" />{{ s.label }}</div>
      </div>
    </div>

    <div class="panel" style="margin-top: 16px">
      <div class="panel-title">任务队列 <span class="stat-sub" style="margin-left: 8px">排队 + 运行中（/api/system/queue）</span></div>
      <table v-if="queue?.tasks.length" class="data-table">
        <thead><tr><th>任务</th><th style="width: 70px">类型</th><th style="width: 90px">状态</th><th style="width: 170px">令牌</th><th style="width: 90px">进度</th></tr></thead>
        <tbody>
          <tr v-for="t in queue.tasks" :key="t.id">
            <td style="color: var(--text-primary)">{{ t.name }} <span class="mono stat-sub">{{ t.id.slice(0, 8) }}</span></td>
            <td><span class="tag">{{ t.kind }}</span></td>
            <td><span class="tag" :class="t.status === 'running' ? 'running' : ''">{{ t.status === 'running' ? '运行中' : '排队中' }}</span></td>
            <td class="mono">{{ t.tokens.join(' / ') }}</td>
            <td class="mono">{{ t.progress }}%</td>
          </tr>
        </tbody>
      </table>
      <div v-else class="stat-sub">队列为空 —— 所有资源令牌空闲</div>
    </div>

    <div class="panel" style="margin-top: 14px">
      <div class="panel-title">任务级成本核算 <span class="tag" style="margin-left: 6px">示意数据</span></div>
      <table v-if="costRows.length" class="data-table">
        <thead><tr><th>任务</th><th style="width: 90px">类型</th><th style="width: 200px">算力规格</th><th style="width: 90px">成本（示意）</th></tr></thead>
        <tbody>
          <tr v-for="r in costRows" :key="r.name">
            <td style="color: var(--text-primary)">{{ r.name }}</td>
            <td><span class="tag">{{ r.kind }}</span></td>
            <td class="mono">{{ r.spec }}</td>
            <td class="mono">{{ r.cost }}</td>
          </tr>
        </tbody>
      </table>
      <div v-else class="stat-sub">暂无已结束任务</div>
      <div class="stat-sub" style="margin-top: 8px">单机档位无计费体系：成本列按档位单价示意（design-spec 标注规范），任务/规格列为真数据。</div>
    </div>
  </div>
</template>

<style scoped>
.pool-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 12px;
  margin: 14px 0;
}
.pool-card {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 14px 16px;
}
.pool-card.main-pool {
  border-color: var(--accent-dim);
}
.pool-name {
  color: var(--text-primary);
  font-size: 13px;
  font-weight: 600;
  margin-bottom: 10px;
}
.pool-util-row {
  display: flex;
  gap: 18px;
  flex-wrap: wrap;
}
.pool-util-item .stat-label {
  display: block;
  margin-bottom: 2px;
}
.pool-util {
  font-family: var(--mono);
  font-size: 14px;
  color: var(--text-primary);
}
.demo-pool {
  opacity: 0.75;
}
.token-row {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(220px, 1fr));
  gap: 10px;
}
.token-card {
  display: flex;
  justify-content: space-between;
  align-items: center;
  border: 1px solid var(--border);
  padding: 8px 12px;
  background: var(--bg-elevated);
}
.token-card.held {
  border-color: var(--accent-dim);
}
.flow-steps {
  display: flex;
  gap: 8px;
}
.flow-step {
  flex: 1;
  border: 1px solid var(--border);
  padding: 10px 12px;
  color: var(--text-secondary);
}
.flow-step.done {
  color: var(--text-secondary);
  border-color: var(--border);
}
.flow-step.done .flow-step-title {
  color: var(--success-text);
}
.flow-step.active {
  border-color: var(--accent-dim);
  color: var(--text-primary);
}
.flow-step.error {
  border-color: var(--danger-border);
  color: var(--danger);
}
.flow-step-title {
  font-size: 12px;
}
</style>

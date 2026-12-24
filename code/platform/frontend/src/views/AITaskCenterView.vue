<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useUiStore } from '@/stores/ui'
import {
  api,
  type ArtifactDTO,
  type EventDTO,
  type TaskDTO,
  type AgentConfirmDTO,
  type AgentSessionDTO,
} from '@/api/client'
import { useAgentStore } from '@/stores/agent'
import { useTaskStore } from '@/stores/tasks'

const agent = useAgentStore()
const taskStore = useTaskStore()

const STATUS_TAG: Record<string, { cls: string; label: string }> = {
  queued: { cls: '', label: '排队中' },
  running: { cls: 'running', label: '运行中' },
  paused: { cls: 'warn', label: '已暂停' },
  done: { cls: 'done', label: '已完成' },
  failed: { cls: 'error', label: '失败' },
  cancelled: { cls: 'warn', label: '已取消' },
}

const aiTaskIds = ref<Set<string>>(new Set())
const ui = useUiStore()
const sessions = ref<AgentSessionDTO[]>([])
const pendingCards = ref<Array<AgentConfirmDTO & { session_id: string; session_title: string }>>([])

// 票 191 自愈刀（row34/182/190 同族）：任务面此前=挂载时快照读一次，页面打开期间
// 任务终局/进度/新任务滞留。改吃任务 store 活列表（/ws/events → applyEvent 自动推进，
// 与任务中心同源）；AI 快照面（发起方式标记/会话数/确认卡）无 WS 源，30s 低频回读兜底。
const tasks = computed<TaskDTO[]>(() => taskStore.list.slice(0, 50))

async function loadAiSnapshot() {
  const [launched, sess] = await Promise.all([
    api.aiLaunchedTasks().catch(() => ({ task_ids: [] as string[] })),
    api.listAgentSessions().catch(() => [] as AgentSessionDTO[]),
  ])
  aiTaskIds.value = new Set(launched.task_ids)
  sessions.value = sess
  // 待确认卡：逐会话拉 detail（学习项目会话量小；只取含 pending 的会话）
  const withPending = sess.filter((s) => s.pending_confirmations > 0).slice(0, 10)
  const cards: Array<AgentConfirmDTO & { session_id: string; session_title: string }> = []
  for (const s of withPending) {
    try {
      const detail = await api.getAgentSession(s.id)
      for (const c of Object.values(detail.confirmations)) {
        if (c.status === 'pending') cards.push({ ...c, session_id: s.id, session_title: s.title })
      }
    } catch {
      /* 单会话失败不阻塞 */
    }
  }
  pendingCards.value = cards
}

const stats = computed(() => {
  const list = tasks.value
  return [
    { label: '执行中', value: String(list.filter((t) => ['running', 'queued'].includes(t.status)).length), cls: 'running' },
    { label: '待人工确认', value: String(pendingCards.value.length), cls: 'warn' },
    { label: '已完成', value: String(list.filter((t) => t.status === 'done').length), cls: 'done' },
    { label: '异常', value: String(list.filter((t) => ['failed', 'cancelled'].includes(t.status)).length), cls: 'error' },
  ]
})

/* —— 任务详情 · 执行步骤（事件时间线，真数据） —— */
const selectedId = ref('')
const detailTask = ref<TaskDTO | null>(null)
const detailEvents = ref<EventDTO[]>([])
const detailArtifacts = ref<ArtifactDTO[]>([])

async function selectTask(id: string) {
  selectedId.value = id
  const [task, events, artifacts] = await Promise.all([
    api.getTask(id),
    fetch(`/api/tasks/${id}/events?after_seq=0`).then((r) => r.json() as Promise<EventDTO[]>),
    api.getArtifacts(id).catch(() => [] as ArtifactDTO[]),
  ])
  detailTask.value = task
  detailEvents.value = events
  detailArtifacts.value = artifacts
}

function openInAgent(sessionId: string) {
  agent.togglePanel(true)
  void agent.selectSession(sessionId)
}

function shortId(id: string): string {
  return id.slice(0, 8)
}

// 详情面板状态活更新：任务终局/进度事件经 store 推进后合并进选中详情（事件时间线仍为
// 选中时刻快照，不随事件追加——快照式详情语义保留）。getter 内解构标量字段=新对象
// 身份（applyEvent 对 task 原地改字段，返回原引用不触发浅 watch，首跑实锤）
watch(
  () => {
    const t = selectedId.value ? taskStore.entries[selectedId.value]?.task : undefined
    return t ? { id: t.id, status: t.status, progress: t.progress, error: t.error } : undefined
  },
  (s) => {
    if (s && detailTask.value?.id === s.id) {
      detailTask.value = { ...detailTask.value, status: s.status, progress: s.progress, error: s.error }
    }
  },
)

let snapshotTimer: number | undefined
onMounted(() => {
  void taskStore.initialLoad()
  /* 票 192 方向 B：/ws/events 单连接正源已上移 App 外壳（本页零 start 调用）。 */
  void loadAiSnapshot()
  snapshotTimer = window.setInterval(() => void loadAiSnapshot(), 30_000)
})

onBeforeUnmount(() => {
  if (snapshotTimer !== undefined) window.clearInterval(snapshotTimer)
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>AI 任务中心</h1>
      <span class="view-sub">M4' Agent GLM · 对话式编排（function calling）· 下发类操作人工确认卡 · 不做全自动无人干预下发</span>
    </div>

    <!-- 状态行（真数据；列宽走 .stat-grid 全局定义+票107 断点规则，勿用内联列宽——内联会压过 1366 收窄） -->
    <div class="stat-grid" style="margin-bottom: 14px">
      <div v-for="s in stats" :key="s.label" class="stat-card">
        <div class="stat-label">{{ s.label }}</div>
        <div class="stat-value">{{ s.value }}</div>
      </div>
    </div>

    <!-- 待人工确认卡（跨会话汇总） -->
    <div v-if="pendingCards.length" class="panel" style="margin-bottom: 14px; border-color: var(--warning)">
      <div class="panel-title">待人工确认卡 <span class="tag warn">安全边界</span></div>
      <table class="data-table">
        <thead>
          <tr><th style="width: 130px">会话</th><th>操作</th><th style="width: 110px">工具</th><th style="width: 150px">发起时间</th><th style="width: 110px">处理</th></tr>
        </thead>
        <tbody>
          <tr v-for="c in pendingCards" :key="c.session_id + c.id">
            <td class="mono">{{ c.session_title }}</td>
            <td>{{ c.summary }}</td>
            <td><span class="tag">{{ c.tool }}</span></td>
            <td class="mono">{{ c.created_at?.slice(0, 19).replace('T', ' ') }}</td>
            <td><button class="btn btn-primary" style="padding: 2px 10px" @click="openInAgent(c.session_id)">去处理</button></td>
          </tr>
        </tbody>
      </table>
      <div class="stat-sub" style="margin-top: 8px">确认卡在 AI 助手面板中确认/驳回后执行；此处为跨会话汇总入口。</div>
    </div>

    <div style="display: grid; grid-template-columns: minmax(0, 1fr) 380px; gap: 14px; align-items: start">
      <div>
        <div class="panel" style="overflow-x: auto">
          <div class="panel-title">任务编排记录 <span class="stat-sub" style="margin-left: 8px">最近 50 条 · 发起方式按确认卡执行记录标注</span></div>
          <table v-if="tasks.length" class="data-table">
            <thead>
              <tr>
                <th style="width: 86px">任务 ID</th>
                <th>名称</th>
                <th style="width: 70px">类型</th>
                <th style="width: 84px">状态</th>
                <th style="width: 100px">发起方式</th>
                <th style="width: 80px">操作</th>
              </tr>
            </thead>
            <tbody>
              <tr
                v-for="t in tasks"
                :key="t.id"
                class="clickable"
                :class="{ selected: t.id === selectedId }"
                @click="selectTask(t.id)"
              >
                <td class="mono">{{ shortId(t.id) }}</td>
                <td>{{ t.name }}</td>
                <td><span class="tag">{{ t.kind }}</span></td>
                <td><span class="tag" :class="STATUS_TAG[t.status]?.cls">{{ STATUS_TAG[t.status]?.label ?? t.status }}</span></td>
                <td>
                  <span v-if="aiTaskIds.has(t.id)" class="tag ai">AI 生成</span>
                  <span v-else class="stat-sub">手动</span>
                </td>
                <td><button class="btn" style="padding: 2px 10px" @click.stop="selectTask(t.id)">详情</button></td>
              </tr>
            </tbody>
          </table>
          <div v-else class="cloud-placeholder">
            <div class="grid-overlay"></div>
            <div class="placeholder-text">暂无任务 · 打开右侧 AI 助手对话发起，或到任务中心手动发起</div>
          </div>
        </div>

        <!-- 详情 · 执行步骤（事件时间线 + 产物） -->
        <div v-if="detailTask" class="panel">
          <div class="panel-title">任务详情 · 执行步骤 · {{ detailTask.name }}</div>
          <div class="status-bar" style="margin-bottom: 10px">
            <div class="status-item"><span class="label">状态</span><span class="tag" :class="STATUS_TAG[detailTask.status]?.cls">{{ STATUS_TAG[detailTask.status]?.label }}</span></div>
            <div class="status-item"><span class="label">进度</span><span class="val">{{ detailTask.progress }}%</span></div>
            <div class="status-item"><span class="label">类型</span><span class="val">{{ detailTask.kind }}</span></div>
            <div class="status-item"><span class="label">发起方式</span><span class="tag ai" v-if="aiTaskIds.has(detailTask.id)">AI 生成</span><span v-else class="val">手动</span></div>
          </div>
          <div v-if="detailTask.error" class="modal-body" style="border: 1px solid var(--danger-border); color: var(--danger); padding: 8px 12px; margin-bottom: 10px">
            {{ detailTask.error }}
          </div>
          <div class="log-panel" style="max-height: 300px">
            <div v-if="!detailEvents.length" class="log-line"><span class="msg">（暂无事件）</span></div>
            <div v-for="e in detailEvents" :key="e.seq" class="log-line">
              <span class="ts">{{ e.created_at?.slice(11, 19) }}</span>
              <span class="msg">{{ e.type }} · {{ JSON.stringify(e.payload).slice(0, 180) }}</span>
            </div>
          </div>
          <div v-if="detailArtifacts.length" class="panel" style="padding: 8px 12px; margin-top: 10px; background: var(--bg-elevated)">
            <div class="panel-title" style="margin-bottom: 6px">中间产物（{{ detailArtifacts.length }}）</div>
            <div v-for="a in detailArtifacts" :key="a.id" class="log-line"><span class="msg">{{ a.path }}</span></div>
          </div>
        </div>
      </div>

      <!-- Agent 偏好配置（拍板口径：全自动下发不做，静态展示安全边界） -->
      <div class="panel">
        <div class="panel-title">Agent 偏好配置</div>
        <div class="pref-label">品类偏好（与顶栏切换器同步，票35）</div>
        <div class="seg-switch">
          <button class="seg-btn" :class="{ active: ui.category === 'dog' }" @click="ui.setCategory('dog')">机器狗</button>
          <button class="seg-btn" :class="{ active: ui.category === 'drone' }" @click="ui.setCategory('drone')">无人机</button>
        </div>
        <div class="pref-note">AI 助手发起任务时的默认品类语境；作业仿真配置/设备/策略三视图过滤跟随此偏好。</div>
        <div class="pref-label">执行模式</div>
        <div class="seg-switch">
          <button class="seg-btn active">建议确认（默认）</button>
          <button class="seg-btn" disabled title="安全边界：全自动无人干预下发不做（2026-09-09 拍板）">全自动执行</button>
        </div>
        <div class="pref-row">
          <span
            class="toggle-switch"
            role="switch"
            :aria-checked="false"
            style="opacity: 0.4"
          ></span>
          <span class="toggle-label" style="color: var(--text-secondary)">允许自动下发策略（安全边界，禁用）</span>
        </div>
        <div class="pref-row">
          <span class="toggle-switch on" role="switch" aria-checked="true"></span>
          <span class="toggle-label">训练中进度回传（M4 runner 内建）</span>
        </div>
        <div class="pref-note">
          底线：影响执行的操作（发起任务 / 下发策略）始终需要人工确认卡确认后生效；查询类操作直接执行。
        </div>
        <div class="pref-note" style="margin-top: 10px">
          当前会话数：{{ sessions.length }} ·
          <button class="btn" style="padding: 2px 10px" @click="agent.togglePanel(true)">打开 AI 助手</button>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.pref-label {
  font-size: 12px;
  letter-spacing: 0.12em;
  text-transform: uppercase;
  color: var(--text-secondary);
  margin: 12px 0 6px;
}
.seg-switch {
  display: flex;
  border: 1px solid var(--border);
}
.seg-btn {
  flex: 1;
  padding: 6px 8px;
  background: transparent;
  border: none;
  color: var(--text-secondary);
  font-size: 12px;
  cursor: pointer;
}
.seg-btn.active {
  background: rgba(61, 158, 142, 0.16);
  color: var(--accent);
}
.seg-btn + .seg-btn {
  border-left: 1px solid var(--border);
}
.pref-row {
  display: flex;
  align-items: center;
  gap: 10px;
  margin-top: 12px;
}
.pref-note {
  margin-top: 14px;
  font-size: 12px;
  line-height: 1.7;
  color: var(--text-secondary);
  border-top: 1px solid var(--border);
  padding-top: 10px;
}
</style>

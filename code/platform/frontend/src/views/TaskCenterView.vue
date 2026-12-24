<script setup lang="ts">
import { computed, nextTick, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { api, type TaskDTO } from '@/api/client'
import { useAgentStore } from '@/stores/agent'
import { useEventStore } from '@/stores/events'
import { useTaskStore } from '@/stores/tasks'
import { useUiStore } from '@/stores/ui'
import { missionBriefingQuery, usePresentationStore } from '@/stores/presentation'
import { FLIGHT_TASK_KINDS } from '@/three/sceneOptions'

const taskStore = useTaskStore()
const eventStore = useEventStore()
const ui = useUiStore()
const agent = useAgentStore()
/* —— 【票122】任务发起边界：任务行默认提供「监控/回放」简报入口 —— */
const presentation = usePresentationStore()
const MONITOR_KINDS = ['m2a', 'm2b', 'm3', 'm4f', 'm4', 'yolo_finetune']
const canMonitor = (row: TaskDTO) => MONITOR_KINDS.includes(row.kind)
const canReplay = (row: TaskDTO) =>
  (FLIGHT_TASK_KINDS as readonly string[]).includes(row.kind) && ['done', 'failed'].includes(row.status)
function missionLink(row: TaskDTO, path: '/monitor' | '/replay') {
  return { path, query: missionBriefingQuery(row.id, presentation.chrome) }
}

/* —— M4′ Agent GLM：NL 指令框 + AI 日报 —— */
const nlText = ref('')

async function sendNL() {
  const text = nlText.value.trim()
  if (!text || agent.busy) return
  nlText.value = ''
  agent.togglePanel(true)
  await agent.send(text)
}

async function generateReport() {
  agent.togglePanel(true)
  await agent.generateReport()
}

/* —— 视觉语言：tag/状态文案映射（原型 .tag 系）—— */
const STATUS_TAG: Record<string, { cls: string; label: string }> = {
  queued: { cls: '', label: '排队中' },
  running: { cls: 'running', label: '运行中' },
  paused: { cls: 'warn', label: '已暂停' },
  done: { cls: 'done', label: '已完成' },
  failed: { cls: 'error', label: '失败' },
  cancelled: { cls: 'warn', label: '已取消' },
}

/* —— 概览统计（真数据）—— */
const stats = computed(() => {
  const list = taskStore.list
  const running = list.filter((t) => t.status === 'running').length
  const done = list.filter((t) => t.status === 'done').length
  const failed = list.filter((t) => t.status === 'failed').length
  return [
    { label: '累计任务', value: String(list.length), unit: '', sub: '含全部状态' },
    { label: '运行中', value: String(running), unit: '', sub: running > 0 ? '资源令牌占用中' : '空闲' },
    { label: '已完成', value: String(done), unit: '', sub: '本库累计' },
    { label: '失败', value: String(failed), unit: '', sub: 'failed 终态' },
  ]
})

/* —— 异常记录（真数据）—— */
const abnormalTasks = computed(() => taskStore.list.filter((t) => ['failed', 'cancelled'].includes(t.status)).slice(0, 8))

/* —— 发起任务（手写模态，原型 .modal 语言）—— */
const dialogVisible = ref(false)
const submitting = ref(false)
const form = ref({
  kind: 'fake' as 'fake' | 'm2a',
  name: '',
  steps: 6,
  stepSeconds: 1.2,
  fail: false,
  iterations: 1,
  tokens: ['gpu'] as string[],
})

const KIND_META: Record<'fake' | 'm2a', { label: string; hint: string }> = {
  fake: { label: '假任务（冒烟）', hint: '不驱动真实链路，用于验证编排与事件流' },
  m2a: { label: 'M2a 无人机闭环', hint: '调用 v1 run_m2a.sh：SITL 优化→下发→执行→回流→指标。单轮约 6-8 分钟，需 WSL 环境' },
}

function onKindChange() {
  form.value.tokens = form.value.kind === 'm2a' ? ['gz-14540'] : ['gpu']
}

function defaultName(): string {
  const d = new Date()
  const pad = (n: number) => String(n).padStart(2, '0')
  const prefix = form.value.kind === 'm2a' ? 'M2a闭环' : '假任务'
  return `${prefix}-${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
}

function openDialog() {
  form.value.name = defaultName()
  dialogVisible.value = true
}

async function submitTask() {
  submitting.value = true
  try {
    const params =
      form.value.kind === 'm2a'
        ? { iterations: form.value.iterations }
        : { steps: form.value.steps, step_seconds: form.value.stepSeconds, fail: form.value.fail }
    const task = await api.createTask({
      kind: form.value.kind,
      name: form.value.name,
      params,
      tokens: form.value.tokens,
    })
    taskStore.putTask(task)
    taskStore.select(task.id)
    dialogVisible.value = false
    ui.push('ok', '任务已提交')
  } catch (e) {
    ui.push('err', `提交失败：${(e as Error).message}`)
  } finally {
    submitting.value = false
  }
}

async function cancelTask(id: string) {
  try {
    const task = await api.cancelTask(id)
    taskStore.putTask(task)
    ui.push('ok', '已请求取消')
  } catch (e) {
    ui.push('err', `取消失败：${(e as Error).message}`)
  }
}

/* —— 详情 —— */
const detail = computed(() => taskStore.selected)
const stepCells = computed(() => {
  const status = detail.value?.task.status ?? 'queued'
  if (status === 'done') return ['completed', 'completed', 'active']
  if (status === 'running') return ['completed', 'active', '']
  if (status === 'queued') return ['active', '', '']
  return ['', '', ''] // failed/cancelled/paused：步骤条不着色，看状态 tag 与错误框
})
const stepLabels = ['排队', '运行', '完成']

const logBox = ref<HTMLElement | null>(null)
watch(
  () => detail.value?.logs.length,
  async () => {
    await nextTick()
    logBox.value?.scrollTo({ top: logBox.value.scrollHeight })
  },
)

onMounted(() => {
  void taskStore.initialLoad()
  /* 票 192 方向 B：/ws/events 单连接正源已上移 App 外壳（本页零 start 调用）；
   * eventStore 仅作连接状态读数。 */
})
onBeforeUnmount(() => {
  /* M0′ 单页：WS 连接随应用生命周期存续（票 192 起 App 层单连接） */
})

function shortId(id: string): string {
  return id.slice(0, 8)
}

function formatSize(n: number): string {
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(1)} MB`
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`
  return `${n} B`
}

/* 产物时间戳形如 xxx_trace.csv —— 面板里去目录前缀只显文件名 */
function baseName(p: string): string {
  return p.split('/').pop() ?? p
}
</script>

<template>
  <div>
    <div class="view-head">
      <h1>任务中心</h1>
      <span class="view-sub">M1' 编排核心 · 假任务冒烟 + M2a 无人机闭环（状态机 + 资源令牌 + 事件流 + 证据索引）</span>
    </div>

    <div style="display: flex; justify-content: space-between; align-items: center; margin-bottom: 14px; gap: 16px">
      <button class="btn btn-primary" @click="openDialog">＋ 发起任务</button>
      <div class="status-bar">
        <div class="status-item">
          <span class="status-dot" :class="eventStore.connected ? 'live' : 'off'"></span>
          <span class="label">事件流</span>
          <span class="val">{{ eventStore.connected ? '已连接' : '断开' }}</span>
        </div>
        <div class="status-item"><span class="label">last_event_id</span><span class="val">{{ eventStore.lastEventId }}</span></div>
      </div>
    </div>

    <div class="stat-grid">
      <div v-for="s in stats" :key="s.label" class="stat-card">
        <div class="stat-label">{{ s.label }}</div>
        <div class="stat-value">{{ s.value }}<span v-if="s.unit" class="stat-unit">{{ s.unit }}</span></div>
        <div class="stat-sub">{{ s.sub }}</div>
      </div>
    </div>

    <!-- 工作台快捷操作（M3′ 真触发；NL 指令为 M4′ Agent 接入项） -->
    <div class="quick-actions">
      <router-link class="btn btn-primary" to="/scenes">新建场景</router-link>
      <router-link class="btn" to="/training">发起训练</router-link>
      <router-link class="btn" to="/strategy">策略下发</router-link>
      <router-link class="btn" to="/route-editor">航线编辑</router-link>
      <span class="tag" :class="presentation.briefSkipped ? 'warn' : 'done'">
        任务简报：{{ presentation.briefSkipped ? '已跳过' : '启用' }}
      </span>
      <button v-if="presentation.briefSkipped" class="btn" data-test="brief-restore" @click="presentation.resetBriefingSkip()">
        恢复简报
      </button>
      <div style="flex: 1; display: flex; gap: 8px">
        <input
          v-model="nlText"
          class="form-input"
          style="flex: 1"
          :disabled="agent.busy"
          placeholder="自然语言指令（如「用 avoid_case_tower1 航线发起一次 m2b 避障任务」）· 下发类操作将生成人工确认卡"
          @keydown.enter="sendNL"
        />
        <button class="btn btn-primary" :disabled="agent.busy || !nlText.trim()" @click="sendNL">执行</button>
      </div>
    </div>

    <!-- AI 运维日报（M4′：GLM 基于任务库/证据库真实统计生成） -->
    <div class="panel" style="margin-bottom: 20px; border-color: var(--accent-dim)">
      <div class="panel-title" style="display: flex; align-items: center; gap: 8px">
        AI 运维日报
        <span class="tag ai">GLM</span>
        <span style="margin-left: auto; font-family: var(--mono); font-size: 12px; color: var(--text-secondary); text-transform: none; letter-spacing: 0">
          {{ agent.dailyReport ? `生成于 ${agent.dailyReportAt.slice(0, 19).replace('T', ' ')} UTC · GLM 真实产物` : '基于任务库与证据库真实统计' }}
        </span>
        <button class="btn" style="padding: 2px 12px" :disabled="agent.reportBusy" @click="generateReport">
          {{ agent.reportBusy ? '生成中…' : agent.dailyReport ? '刷新' : '生成' }}
        </button>
      </div>
      <div v-if="agent.dailyReport" class="report-body">{{ agent.dailyReport }}</div>
      <div v-else class="stat-sub" style="line-height: 1.9">
        由 Agent GLM 读取任务库（状态分布/异常样例）、证据索引数、策略与场景资产数后生成运维日报（任务/异常/建议三段）。
        点击「生成」调用 GLM（需 .env 配置 SIM2REAL_GLM_API_KEY）。
      </div>
    </div>

    <div class="panel" style="margin-bottom: 14px">
      <div class="panel-title">最近训练任务</div>
      <table v-if="taskStore.list.length" class="data-table">
        <thead>
          <tr>
            <th style="width: 90px">ID</th>
            <th>名称</th>
            <th style="width: 70px">类型</th>
            <th style="width: 84px">状态</th>
            <th style="width: 170px">进度</th>
            <th style="width: 130px">资源令牌</th>
            <th style="width: 130px">执行设备</th>
            <th style="width: 200px">操作</th>
          </tr>
        </thead>
        <tbody>
          <tr
            v-for="row in taskStore.list"
            :key="row.id"
            class="clickable"
            :class="{ selected: row.id === taskStore.selectedId }"
            @click="taskStore.select(row.id)"
          >
            <td class="mono">{{ shortId(row.id) }}</td>
            <td>{{ row.name }}</td>
            <td><span class="tag">{{ row.kind }}</span></td>
            <td><span class="tag" :class="STATUS_TAG[row.status]?.cls">{{ STATUS_TAG[row.status]?.label ?? row.status }}</span></td>
            <td>
              <div class="progress-cell">
                <div class="progress-bar-bg"><div class="progress-bar-fill" :style="{ width: row.progress + '%' }"></div></div>
                <span class="progress-val">{{ row.progress }}%</span>
              </div>
            </td>
            <td class="mono">{{ row.resource_tokens.join(' / ') || '—' }}</td>
            <td>{{ row.device_name ?? '未绑定' }}</td>
            <td>
              <div style="display: flex; gap: 6px; align-items: center; flex-wrap: wrap">
                <router-link
                  v-if="canMonitor(row)"
                  class="btn"
                  style="padding: 2px 8px; text-decoration: none"
                  :to="missionLink(row, '/monitor')"
                  data-test="brief-entry-monitor"
                  title="进入仿真监控（先看任务简报）"
                >监控</router-link>
                <router-link
                  v-if="canReplay(row)"
                  class="btn"
                  style="padding: 2px 8px; text-decoration: none"
                  :to="missionLink(row, '/replay')"
                  data-test="brief-entry-replay"
                  title="查看仿真回放（先看任务简报）"
                >回放</router-link>
                <button
                  v-if="['queued', 'running'].includes(row.status)"
                  class="btn btn-danger-plain"
                  style="padding: 2px 10px"
                  @click.stop="cancelTask(row.id)"
                >
                  取消
                </button>
                <span v-if="!canMonitor(row) && !canReplay(row) && !['queued', 'running'].includes(row.status)" class="mono" style="color: var(--text-secondary); font-size: 12px">—</span>
              </div>
            </td>
          </tr>
        </tbody>
      </table>
      <div v-else class="cloud-placeholder">
        <div class="grid-overlay"></div>
        <div class="dots"></div>
        <div class="placeholder-text">暂无任务 · 点击上方「发起任务」或「快捷操作 → 发起训练」开始</div>
      </div>
    </div>

    <!-- 异常记录（真数据：failed/cancelled 终态任务，替代原型的「真机异常表」） -->
    <div class="panel" style="margin-bottom: 14px">
      <div class="panel-title">异常与取消记录 <span class="stat-sub" style="margin-left: 8px">failed / cancelled 终态任务（真数据）</span></div>
      <table v-if="abnormalTasks.length" class="data-table">
        <thead>
          <tr><th style="width: 90px">ID</th><th>任务名称</th><th style="width: 70px">类型</th><th style="width: 84px">状态</th><th>错误信息</th><th style="width: 90px">操作</th></tr>
        </thead>
        <tbody>
          <tr v-for="row in abnormalTasks" :key="row.id" class="clickable" :class="{ selected: row.id === taskStore.selectedId }" @click="taskStore.select(row.id)">
            <td class="mono">{{ shortId(row.id) }}</td>
            <td>{{ row.name }}</td>
            <td><span class="tag">{{ row.kind }}</span></td>
            <td><span class="tag" :class="STATUS_TAG[row.status]?.cls">{{ STATUS_TAG[row.status]?.label }}</span></td>
            <td class="stat-sub" style="max-width: 320px; overflow: hidden; text-overflow: ellipsis; white-space: nowrap">{{ row.error ?? '（无错误信息）' }}</td>
            <td><button class="btn" style="padding: 2px 10px" @click.stop="taskStore.select(row.id)">详情</button></td>
          </tr>
        </tbody>
      </table>
      <div v-else class="stat-sub">暂无异常记录</div>
    </div>

    <div v-if="detail" class="panel">
      <div class="panel-title" style="display: flex; justify-content: space-between; align-items: center">
        <span>任务详情 · {{ detail.task.name }}</span>
        <button
          v-if="['queued', 'running'].includes(detail.task.status)"
          class="btn btn-danger-plain"
          style="padding: 2px 10px"
          @click="cancelTask(detail.task.id)"
        >
          取消任务
        </button>
      </div>

      <div class="step-strip">
        <div v-for="(label, i) in stepLabels" :key="label" class="step-cell" :class="stepCells[i]">
          <span class="step-num">{{ i + 1 }}</span>
          <span>{{ label }}</span>
        </div>
      </div>

      <div class="status-bar" style="margin-bottom: 12px">
        <div class="status-item"><span class="label">状态</span><span class="tag" :class="STATUS_TAG[detail.task.status]?.cls">{{ STATUS_TAG[detail.task.status]?.label }}</span></div>
        <div class="status-item"><span class="label">进度</span><span class="val">{{ detail.task.progress }}%</span></div>
        <div class="status-item"><span class="label">类型</span><span class="val">{{ detail.task.kind }}</span></div>
        <div class="status-item">
          <span class="label">令牌</span>
          <span class="val">{{ detail.task.resource_tokens.join(' / ') || '—' }}</span>
        </div>
        <div class="status-item">
          <span class="label">执行设备</span>
          <span class="val">{{ detail.task.device_name ?? '未绑定' }}</span>
        </div>
      </div>

      <div v-if="detail.task.error" class="modal-body" style="border: 1px solid var(--danger-border); color: var(--danger); padding: 8px 12px; margin-bottom: 12px">
        {{ detail.task.error }}
      </div>

      <div ref="logBox" class="log-panel" style="max-height: 260px">
        <div v-if="detail.logs?.length === 0" class="log-line"><span class="msg">（暂无日志，等待事件…）</span></div>
        <div v-for="line in detail.logs" :key="line.seq" class="log-line" :class="line.level === 'warning' ? 'warn' : line.level === 'error' ? 'err' : line.level === 'success' ? 'ok' : ''">
          <span class="ts">{{ line.ts }}</span>
          <span class="msg">{{ line.message }}</span>
        </div>
      </div>

      <div v-if="detail.artifacts?.length" class="panel" style="padding: 10px 14px; background: var(--bg-elevated)">
        <div class="panel-title" style="margin-bottom: 8px">证据产物（{{ detail.artifacts.length }}，索引于 .scratch/evidence/）</div>
        <div v-for="a in detail.artifacts" :key="a.path" class="log-line">
          <span class="msg">{{ baseName(a.path) }}</span>
          <span class="ts" style="margin-left: 8px">{{ formatSize(a.size) }}</span>
        </div>
      </div>
    </div>

    <!-- 手写模态（原型 .modal 语言） -->
    <div v-if="dialogVisible" class="modal-overlay" @click.self="dialogVisible = false">
      <div class="modal-box">
        <div class="modal-title">发起任务（M1' 编排）</div>
        <div class="modal-body">
          <div class="form-row">
            <span class="form-label">任务类型</span>
            <div class="checkbox-group" role="group" aria-label="任务类型">
              <label class="checkbox-item">
                <input type="radio" value="fake" v-model="form.kind" @change="onKindChange" /> {{ KIND_META.fake.label }}
              </label>
              <label class="checkbox-item">
                <input type="radio" value="m2a" v-model="form.kind" @change="onKindChange" /> {{ KIND_META.m2a.label }}
              </label>
            </div>
            <div class="stat-sub" style="margin-top: 6px">{{ KIND_META[form.kind].hint }}</div>
          </div>
          <div class="form-row">
            <label class="form-label" for="al-tc-1">任务名称</label>
            <input id="al-tc-1" v-model="form.name" class="form-input" />
          </div>
          <template v-if="form.kind === 'fake'">
            <div class="form-row">
              <label class="form-label" for="al-tc-2">阶段数</label>
              <input id="al-tc-2" v-model.number="form.steps" type="number" min="1" max="50" class="form-input" />
            </div>
            <div class="form-row">
              <label class="form-label" for="al-tc-3">每步秒数</label>
              <input id="al-tc-3" v-model.number="form.stepSeconds" type="number" min="0.1" max="10" step="0.1" class="form-input" />
            </div>
            <div class="form-row switch-row">
              <span
                class="toggle-switch"
                :class="{ on: form.fail }"
                role="switch"
                :aria-checked="form.fail"
                tabindex="0"
                @click="form.fail = !form.fail"
                @keydown.enter.prevent="form.fail = !form.fail"
              ></span>
              <span class="toggle-label">模拟失败（验证 failed 路径与错误上屏）</span>
            </div>
          </template>
          <div v-else class="form-row">
            <label class="form-label" for="al-tc-4">迭代轮数（每轮 = 优化→SITL 执行→回流→指标修正）</label>
            <input id="al-tc-4" v-model.number="form.iterations" type="number" min="1" max="5" class="form-input" />
          </div>
          <div class="form-row">
            <span class="form-label">资源令牌（互斥）</span>
            <div class="checkbox-group" role="group" aria-label="资源令牌（互斥）">
              <label v-for="t in ['gpu', 'gz-14540', 'm4-train']" :key="t" class="checkbox-item">
                <input v-model="form.tokens" type="checkbox" :value="t" /> {{ t }}
              </label>
            </div>
          </div>
        </div>
        <div class="modal-nav">
          <button class="btn" @click="dialogVisible = false">取消</button>
          <button class="btn btn-primary" :disabled="submitting" @click="submitTask">提交</button>
        </div>
      </div>
    </div>
  </div>
</template>

<script setup lang="ts">
import { computed, onMounted, ref, watch } from 'vue'
import { api, type DeviceDTO, type TaskDTO } from '@/api/client'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const devices = ref<DeviceDTO[]>([])
const tasks = ref<TaskDTO[]>([])
const selectedId = ref('')

/* —— 票据 30：模拟设备池——机器人设备（可添加/启停/删除/绑定任务）+ 基础设施（种子，令牌/探活推导）—— */
/* 票35：机器人组按顶栏品类过滤（drone↔drone、dog↔quadruped），基础设施分组保持全显（票30拍板） */
const CATEGORY_KIND: Record<'dog' | 'drone', string> = { dog: 'quadruped', drone: 'drone' }
const robotDevices = computed(() => devices.value.filter((d) => d.type === 'robot' && d.kind === CATEGORY_KIND[ui.category]))
watch(() => ui.category, () => {
  // 切品类后选中项被过滤掉则清空详情，避免详情与列表不一致
  if (selected.value && selected.value.type === 'robot' && selected.value.kind !== CATEGORY_KIND[ui.category]) selectedId.value = ''
  form.value.kind = CATEGORY_KIND[ui.category] // 新增表单品类默认=顶栏品类
  form.value.model = MODEL_PRESETS[form.value.kind]?.[0] ?? 'x500'
})
const infraDevices = computed(() => devices.value.filter((d) => d.type !== 'robot'))
const selected = computed(() => devices.value.find((d) => d.id === selectedId.value) ?? null)

const TYPE_LABEL: Record<string, string> = {
  sitl: 'SITL 实例',
  gateway: 'Mock 网关',
  trainer: '训练工作器',
  reconstructor: '重建工作器',
  robot: '机器人',
}
const STATUS_TAG: Record<string, { cls: string; label: string }> = {
  online: { cls: 'done', label: '在线' },
  busy: { cls: 'running', label: '忙碌' },
  running: { cls: 'running', label: '运行中' },
  idle: { cls: '', label: '空闲' },
  offline: { cls: '', label: '离线' },
}

/* —— 票 106 P1-8 设备 AI 健康分（2026-11-28 拍板=B「合成+标注」口径）——
 * 依据 gap-analysis 功能矩阵演示数据标注列原始定案「AI 健康分（可由真实指标合成，标注）」：
 * 输入=任务库真数据（该设备终态任务史 done/failed/cancelled，在途任务不计入），
 * 公式在列头/单元格 tooltip 明示；真机遥测口径（电池循环/电机温度/振动谱/故障史）未接=roadmap。
 * 原「AI 健康分依赖真机指标，不在单机 Mock 层伪造」为从严实现期注记（无独立拍板留痕），
 * 本次按功能矩阵定案改写，变更史留痕票 106 Answer。 —— */
const TERMINAL_STATUSES = ['done', 'failed', 'cancelled'] as const
function healthOf(d: DeviceDTO): { score: number | null; done: number; failed: number; cancelled: number; total: number } {
  const mine = tasks.value.filter((t) => t.device_id === d.id && (TERMINAL_STATUSES as readonly string[]).includes(t.status))
  const done = mine.filter((t) => t.status === 'done').length
  const failed = mine.filter((t) => t.status === 'failed').length
  const cancelled = mine.filter((t) => t.status === 'cancelled').length
  const total = mine.length
  if (!total) return { score: null, done, failed, cancelled, total: 0 }
  const raw = 100 * (done / total) - (d.status === 'offline' ? 20 : 0)
  return { score: Math.max(0, Math.min(100, Math.round(raw))), done, failed, cancelled, total }
}
function healthTitle(d: DeviceDTO): string {
  const h = healthOf(d)
  if (h.score === null)
    return 'AI 健康分（模拟口径·示意数据）：该设备无终态任务史，无从合成——发起任务后出现'
  return `AI 健康分（模拟口径·示意数据）：100×完成率（done ${h.done} / 终态 ${h.total}；failed ${h.failed} · cancelled ${h.cancelled} 不计完成）− 离线罚 20。输入=任务库真数据；真机遥测口径（电池循环/电机温度/振动谱/故障史）未接=roadmap`
}
function healthBand(score: number): string {
  return score >= 80 ? 'hi' : score >= 60 ? 'mid' : 'low'
}

/* —— 添加模拟设备 —— */
const adding = ref(false)
const addBusy = ref(false)
const form = ref({ name: '', kind: CATEGORY_KIND[ui.category], model: CATEGORY_KIND[ui.category] === 'quadruped' ? 'b2' : 'x500' })
const MODEL_PRESETS: Record<string, string[]> = { drone: ['x500'], quadruped: ['b2', 'go2'] }

async function submitAdd() {
  if (!form.value.name.trim()) {
    ui.push('err', '请填写设备名称')
    return
  }
  addBusy.value = true
  try {
    const d = await api.createDevice({ name: form.value.name.trim(), kind: form.value.kind, model: form.value.model })
    ui.push('ok', `设备已添加：${d.name}`)
    adding.value = false
    form.value = { name: '', kind: form.value.kind, model: MODEL_PRESETS[form.value.kind]?.[0] ?? 'x500' }
    await refresh()
    selectedId.value = d.id
  } catch (e) {
    ui.push('err', `添加失败：${(e as Error).message}`)
  } finally {
    addBusy.value = false
  }
}

async function toggleEnabled(d: DeviceDTO) {
  try {
    await api.updateDevice(d.id, { status: d.status === 'offline' ? 'online' : 'offline' })
    await refresh()
  } catch (e) {
    ui.push('err', `操作失败：${(e as Error).message}`)
  }
}

async function removeDevice(d: DeviceDTO) {
  if (!window.confirm(`删除设备「${d.name}」？历史任务记录保留（设备名快照），绑定关系解除。`)) return
  try {
    await api.deleteDevice(d.id)
    ui.push('ok', `设备已删除：${d.name}`)
    if (selectedId.value === d.id) selectedId.value = ''
    await refresh()
  } catch (e) {
    ui.push('err', `删除失败：${(e as Error).message}`)
  }
}

/* —— 任务历史（双向可见）：该设备名下所有任务（device_id 绑定 + 令牌占用中的）—— */
const deviceTasks = computed(() => {
  if (!selected.value) return []
  const map = new Map<string, TaskDTO>()
  for (const t of tasks.value) {
    if (t.device_id === selected.value.id) map.set(t.id, t)
  }
  if (selected.value.running_task_id) {
    const rt = tasks.value.find((t) => t.id === selected.value?.running_task_id)
    if (rt) map.set(rt.id, rt)
  }
  return [...map.values()]
})

const STATUS_TEXT: Record<string, string> = {
  queued: '排队中',
  running: '运行中',
  done: '已完成',
  failed: '失败',
  cancelled: '已取消',
  paused: '已暂停',
}

const evidenceLinks = computed(() => {
  if (!selected.value) return []
  const type = selected.value.type
  if (type === 'sitl')
    return [
      { label: 'M2a 闭环证据', dir: 'm2a_loop' },
      { label: 'M2b 避障证据', dir: 'm2b_loop' },
      { label: 'M3 环飞证据', dir: 'm3_ring' },
      { label: 'M4F 故障证据', dir: 'm4f_gps' },
    ]
  if (type === 'trainer' || type === 'gateway')
    return [
      { label: 'M4 训练证据', dir: 'm4_dog_v1' },
      { label: '训练日志', dir: 'm4_dog_v1/train' },
      { label: '网关运行记录', dir: 'm4_dog_v1/gateway' },
    ]
  return []
})

function shortId(id?: string | null): string {
  return id ? id.slice(0, 8) : '—'
}

function subLine(d: DeviceDTO): string {
  const cat = d.kind === 'drone' ? '无人机' : '机器狗'
  if (d.type === 'robot') return `${cat} · ${d.model ?? d.meta.model ?? '—'}`
  return `${cat} · ${d.meta.token ?? d.meta.port ?? d.meta.stage ?? ''}`
}

async function refresh() {
  devices.value = await api.listDevices().catch(() => [])
  tasks.value = await api.listTasks(200).catch(() => [])
}

onMounted(async () => {
  await refresh()
  if (!selectedId.value && devices.value.length) selectedId.value = devices.value[0].id
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>设备管理</h1>
      <span class="view-sub">票据 30 · 机器人设备池（模拟，可添加/绑定任务）+ 基础设施（SITL/网关/训练器/重建器，状态真数据推导）</span>
    </div>

    <div class="devices-layout layout-collapse">
      <div class="panel">
        <div class="panel-title" style="display: flex; justify-content: space-between; align-items: center">
          <span>设备列表</span>
          <div style="display: flex; gap: 8px">
            <button class="btn btn-primary" style="padding: 2px 12px" @click="adding = !adding">{{ adding ? '收起' : '+ 添加设备' }}</button>
            <button class="btn" style="padding: 2px 12px" @click="refresh">刷新状态</button>
          </div>
        </div>

        <!-- 添加模拟设备 -->
        <div v-if="adding" class="add-form">
          <div class="form-row">
            <label class="form-label" for="al-dev-1">设备名称</label>
            <input id="al-dev-1" v-model="form.name" class="form-input" placeholder="如：巡检无人机 01" />
          </div>
          <div class="form-row">
            <span class="form-label">品类</span>
            <div class="checkbox-group" role="group" aria-label="品类">
              <label class="checkbox-item"><input v-model="form.kind" type="radio" value="drone" /> 无人机</label>
              <label class="checkbox-item"><input v-model="form.kind" type="radio" value="quadruped" /> 机器狗</label>
            </div>
          </div>
          <div class="form-row">
            <label class="form-label" for="al-dev-2">型号</label>
            <select id="al-dev-2" v-model="form.model" class="form-input">
              <option v-for="m in MODEL_PRESETS[form.kind]" :key="m" :value="m">{{ m.toUpperCase() }}</option>
            </select>
          </div>
          <div class="btn-group">
            <button class="btn btn-primary" :disabled="addBusy" @click="submitAdd">{{ addBusy ? '添加中…' : '确认添加' }}</button>
          </div>
          <div class="stat-sub" style="margin-top: 6px">模拟设备：状态由任务绑定自动推导（忙碌/在线），可手动禁用；发起任务时默认自动分配空闲设备。</div>
        </div>

        <!-- 机器人设备 -->
        <div class="config-section-title" style="margin-top: 10px">机器人设备（可绑定任务）</div>
        <table class="data-table">
          <thead>
            <tr>
              <th>设备</th>
              <th style="width: 110px" title="模拟口径·示意数据（gap-analysis 演示数据标注列「可由真实指标合成，标注」）：100×完成率−离线罚 20，输入=任务库真数据；真机遥测口径未接=roadmap">AI 健康分 <span class="tag roadmap">示意</span></th>
              <th style="width: 90px">状态</th>
              <th style="width: 150px">操作</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="d in robotDevices" :key="d.id" class="clickable" :class="{ selected: d.id === selectedId }" @click="selectedId = d.id">
              <td>
                {{ d.name }}
                <div class="stat-sub">{{ subLine(d) }}</div>
              </td>
              <td class="mono" :title="healthTitle(d)">
                <span v-if="healthOf(d).score !== null" class="health-score" :class="healthBand(healthOf(d).score ?? 0)">{{ healthOf(d).score }}</span>
                <span v-else class="stat-sub">—</span>
              </td>
              <td><span class="tag" :class="STATUS_TAG[d.status]?.cls">{{ STATUS_TAG[d.status]?.label ?? d.status }}</span></td>
              <td>
                <div style="display: flex; gap: 6px">
                  <button class="btn" style="padding: 1px 8px" @click.stop="toggleEnabled(d)">{{ d.status === 'offline' ? '启用' : '禁用' }}</button>
                  <button class="btn" style="padding: 1px 8px" @click.stop="removeDevice(d)">删除</button>
                </div>
              </td>
            </tr>
            <tr v-if="!robotDevices.length">
              <td colspan="4" class="stat-sub">当前品类（{{ ui.category === 'dog' ? '机器狗' : '无人机' }}）暂无设备——点击「+ 添加设备」创建模拟设备后，任务发起时将自动分配；切顶栏品类可看另一池</td>
            </tr>
          </tbody>
        </table>

        <!-- 基础设施 -->
        <div class="config-section-title" style="margin-top: 14px">基础设施（系统内置 · 状态推导）</div>
        <table class="data-table">
          <thead>
            <tr><th>设备</th><th style="width: 100px">类型</th><th style="width: 90px">状态</th><th style="width: 120px">占用任务</th></tr>
          </thead>
          <tbody>
            <tr v-for="d in infraDevices" :key="d.id" class="clickable" :class="{ selected: d.id === selectedId }" @click="selectedId = d.id">
              <td>
                {{ d.name }}
                <div class="stat-sub">{{ subLine(d) }}</div>
              </td>
              <td><span class="tag">{{ TYPE_LABEL[d.type ?? ''] ?? d.type }}</span></td>
              <td><span class="tag" :class="STATUS_TAG[d.status]?.cls">{{ STATUS_TAG[d.status]?.label ?? d.status }}</span></td>
              <td class="mono">{{ shortId(d.running_task_id) }}</td>
            </tr>
          </tbody>
        </table>
        <div class="stat-sub" style="margin-top: 8px">
          真机设备 / HITL 切换 / QGC 集成为硬件项不做（gap-analysis C 级）。AI 健康分=演示数据标注口径
          （gap-analysis 功能矩阵定案「可由真实指标合成，标注」· 2026-11-28 票 106 拍板 B 档）：
          输入=任务库真数据（100×完成率 − 离线罚 20，公式见列头悬停）；
          真机遥测口径（电池循环/电机温度/振动谱/故障史）未接=roadmap——
          原「AI 健康分依赖真机指标，不在单机 Mock 层伪造」为从严实现期注记（无独立拍板留痕），
          本次按功能矩阵定案改写，变更史留痕票 106 Answer。
        </div>
      </div>

      <div class="panel">
        <div class="panel-title">设备详情{{ selected ? ` · ${selected.name}` : '' }}</div>
        <template v-if="selected">
          <div class="status-bar" style="justify-content: flex-start; gap: 14px; flex-wrap: wrap">
            <div class="status-item"><span class="label">状态</span><span class="tag" :class="STATUS_TAG[selected.status]?.cls">{{ STATUS_TAG[selected.status]?.label }}</span></div>
            <div class="status-item"><span class="label">品类</span><span class="val">{{ selected.kind === 'drone' ? '无人机' : '机器狗' }}</span></div>
            <div class="status-item"><span class="label">类型</span><span class="val">{{ TYPE_LABEL[selected.type ?? ''] ?? selected.type }}</span></div>
            <div v-if="selected.type === 'robot'" class="status-item"><span class="label">型号</span><span class="val mono">{{ selected.model ?? '—' }}</span></div>
            <div v-else class="status-item"><span class="label">关联资源</span><span class="val mono">{{ selected.meta.token ?? (selected.meta.port ? ':' + selected.meta.port : '—') }}</span></div>
          </div>

          <div class="config-section-title" style="margin-top: 14px">任务历史（双向可见）</div>
          <table v-if="deviceTasks.length" class="data-table">
            <thead><tr><th>任务</th><th style="width: 90px">状态</th><th style="width: 70px">进度</th></tr></thead>
            <tbody>
              <tr v-for="t in deviceTasks" :key="t.id">
                <td>
                  {{ t.name }}
                  <div class="stat-sub">{{ t.kind }} · {{ shortId(t.id) }}</div>
                </td>
                <td><span class="tag" :class="t.status === 'running' ? 'running' : t.status === 'done' ? 'done' : ''">{{ STATUS_TEXT[t.status] ?? t.status }}</span></td>
                <td class="mono">{{ t.progress }}%</td>
              </tr>
            </tbody>
          </table>
          <div v-else class="stat-sub">
            {{
              selected.type === 'robot'
                ? selected.status === 'busy'
                  ? `任务 ${shortId(selected.running_task_id)} 执行中`
                  : '该设备暂无任务记录（发起任务时将自动分配空闲设备）'
                : selected.status === 'running'
                  ? `令牌被任务 ${shortId(selected.running_task_id)} 占用`
                  : selected.type === 'gateway'
                    ? '网关离线（M4 闭环演示期间在线 · 状态为探活真数据）'
                    : '当前空闲'
            }}
          </div>

          <template v-if="evidenceLinks.length">
            <div class="config-section-title" style="margin-top: 14px">关联证据（证据中心直达）</div>
            <div class="btn-group">
              <router-link v-for="l in evidenceLinks" :key="l.dir" class="btn" style="padding: 3px 12px" :to="`/evidence?dir=${l.dir}`">
                {{ l.label }}
              </router-link>
            </div>
          </template>

          <div class="stat-sub" style="margin-top: 14px">
            运行日志/失败案例接证据库（上方直达）；AI 智能诊断与自动闭环为 M4′ Agent（GLM）接入项。
          </div>
        </template>
        <div v-else class="stat-sub">左侧选择设备</div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.devices-layout {
  display: grid;
  grid-template-columns: 1.4fr 1fr;
  gap: 16px;
  align-items: start;
  margin-top: 14px;
}
.config-section-title {
  font-size: 12px;
  font-family: var(--mono);
  text-transform: uppercase;
  letter-spacing: 1px;
  color: var(--text-secondary);
  margin-bottom: 8px;
}
.add-form {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 12px 14px;
  margin-bottom: 12px;
}
/* 票 106 P1-8：AI 健康分（合成+标注口径）档位色 */
.health-score { font-size: 14px; font-weight: 600; font-variant-numeric: tabular-nums; }
.health-score.hi { color: var(--success-text); }
.health-score.mid { color: var(--warning-text); }
.health-score.low { color: var(--danger-text); }
</style>

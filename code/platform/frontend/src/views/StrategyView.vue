<script setup lang="ts">
import { computed, onMounted, ref, watch } from 'vue'
import { api, type ChartInterpretDTO, type EvalReportDTO, type PolicyDTO, type PolicyDeployRecord, type WaypointFileDTO } from '@/api/client'
import { cssVar } from '@/lib/theme'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()

const policies = ref<PolicyDTO[]>([])
const evalReports = ref<EvalReportDTO[]>([])
const waypoints = ref<WaypointFileDTO[]>([])
const selectedId = ref('')
const deploying = ref(false)
// 票35：策略过滤默认随顶栏品类；「全部」不反向改顶栏，选具体品类则双向同步
const deviceFilter = ref<'all' | 'quadruped' | 'drone'>(ui.category === 'dog' ? 'quadruped' : 'drone')
watch(() => ui.category, (c) => { deviceFilter.value = c === 'dog' ? 'quadruped' : 'drone' })
watch(deviceFilter, (f) => { if (f !== 'all') ui.setCategory(f === 'quadruped' ? 'dog' : 'drone') })

const filtered = computed(() => policies.value.filter((p) => deviceFilter.value === 'all' || p.device_kind === deviceFilter.value))
const selected = computed(() => policies.value.find((p) => p.id === selectedId.value) ?? null)
const selectedEval = computed(() => evalReports.value[0] ?? null)

const manifest = computed(() => (selected.value?.meta.manifest ?? {}) as Record<string, unknown>)

/* 票119：运行配置侧车（policy_runtime.json）；旧 run 未回填 = 不展示该节 */
const runtime = computed(() => (selected.value?.meta.runtime ?? null) as Record<string, any> | null)
const runtimeControl = computed(() => runtime.value?.control ?? null)
const runtimeCommand = computed(() => runtime.value?.command ?? null)
const runtimeSafety = computed(() => runtime.value?.safety ?? null)
const runtimeJointPd = computed(() => runtime.value?.joint_pd ?? null)
function pdShort(arr: unknown): string {
  // kp/kd 12 关节三联模式：[hip,thigh,calf]×4 相同 → "150/300/400 ×4" 紧凑展示
  const a = Array.isArray(arr) ? (arr as number[]) : []
  const tri = (i: number) => a.slice(i * 3, i * 3 + 3).join('/')
  if (a.length === 12 && [1, 2, 3].every((i) => tri(i) === tri(0))) return `${tri(0)} ×4`
  return JSON.stringify(a)
}

const ORIGIN_LABELS: Record<string, string> = {
  'm4-run': 'm4 训练产物',
  'm4-platform-velocity': 'm4 velocity 指令化（票据22）',
  import: '导入',
}
function originLabel(origin: unknown): string {
  return ORIGIN_LABELS[String(origin)] ?? '导入'
}

const stats = computed(() => [
  { label: '策略版本', value: String(policies.value.length), unit: '版', sub: 'm4 训练产物（runs/ 只读引用）' },
  { label: '机器狗策略', value: String(policies.value.filter((p) => p.device_kind === 'quadruped').length), unit: '版', sub: 'MuJoCo PPO' },
  { label: '可执行航线', value: String(waypoints.value.length), unit: '条', sub: '无人机（.waypoints v1）' },
  {
    label: '最新通过率',
    value: selectedEval.value?.trained_pass != null ? `${Math.round(selectedEval.value.trained_pass * 100)}%` : '—',
    unit: '',
    sub: selectedEval.value ? `未训练基线 ${Math.round((selectedEval.value.random_pass ?? 0) * 100)}%（eval 产物）` : '无评估产物',
  },
])

async function refresh() {
  const [pl, wp] = await Promise.all([api.listPolicies().catch(() => null), api.listWaypointFiles().catch(() => [])])
  if (pl) {
    policies.value = pl.policies
    evalReports.value = pl.eval_reports
  }
  waypoints.value = wp
  if (!selected.value && policies.value.length) selectedId.value = policies.value[0].id
}

/* 票123：策略真下发（三件套真字节 → 设备网关 :8420 → sha256 对账 → 模拟真机验证 → active 记账） */
async function deploy(p: PolicyDTO) {
  deploying.value = true
  try {
    const res = await api.deployPolicy(p.id)
    p.meta.deploys = res.deploys
    const rec = res.record
    if (rec.ok === false) {
      ui.push('err', `真下发失败（已登记台账）：${rec.error ?? rec.note ?? '未知原因'}`)
    } else if (rec.deploy) {
      const v = rec.hil_verify?.result === 'pass' ? '通过（模拟）' : '失败（模拟预检）'
      ui.push('ok', `已真下发 ${rec.deploy} → ${rec.gateway}（无会话自动拉起/有会话热切换）· 模拟真机验证 ${v}`)
    } else {
      ui.push('ok', `已登记（${rec.gateway}）`)
    }
  } catch (e) {
    ui.push('err', `下发失败：${(e as Error).message}`)
  } finally {
    deploying.value = false
  }
}

function exportPolicy(p: PolicyDTO) {
  window.open(api.policyFileUrl(p.id), '_blank')
}

/* 票123：航线下发 = 登记台账 + 真字节 upload Mock 伴飞机网关(:8422) + sha256 对账 + 模拟真机验证 */
const deployingWp = ref('')
async function deployWaypoint(w: WaypointFileDTO) {
  if (deployingWp.value) return
  deployingWp.value = w.name
  try {
    const rec = await api.deployWaypointFile(w.name)
    ;(w.deploys ??= []).push(rec)
    if (rec.ok === false) {
      ui.push('err', `真下发失败（已登记台账）：${rec.error ?? '未知原因'}`)
    } else {
      const v = rec.hil_verify?.result === 'pass' ? '通过（模拟）' : '失败（模拟预检）'
      ui.push('ok', `已下发 Mock 伴飞机网关（${rec.gateway}）· sha256 回读对账一致 · 模拟真机验证 ${v}`)
    }
  } catch (e) {
    ui.push('err', `下发失败：${(e as Error).message}`)
  } finally {
    deployingWp.value = ''
  }
}

/* 票123：下发记录标签/悬停文案（真下发 ack + 模拟验证标记） */
function deployTag(d: PolicyDeployRecord): string {
  return d.ok === false ? '下发失败' : d.gateway
}
function deployTitle(d: PolicyDeployRecord): string {
  const v = d.hil_verify ? ` · 模拟验证${d.hil_verify.result === 'pass' ? '通过' : '失败'}` : ''
  const body = d.deploy ? `${d.deploy}（ack ${d.ack?.deployed?.join(' + ') ?? '—'}）` : (d.note ?? d.gateway)
  return `${body} · ${d.at}${v}${d.ok === false ? ` · ${d.error ?? ''}` : ''}`
}
function verifyLabel(v: { result: 'pass' | 'failed' } | undefined): string {
  return v ? (v.result === 'pass' ? '通过(模拟)' : '失败(模拟)') : ''
}

function passCls(v: number | null): string {
  if (v == null) return ''
  return v >= 0.85 ? 'done' : v >= 0.5 ? 'running' : 'warn'
}

/* —— 票据 26 ⑥图表视觉解读：eval 对比区截图（html2canvas）+ 数据 JSON 同传 GLM —— */
const evalBlock = ref<HTMLElement | null>(null)
const interpretBusy = ref(false)
const interpretation = ref<ChartInterpretDTO | null>(null)

async function runInterpret() {
  if (!selectedEval.value || !evalBlock.value || interpretBusy.value) return
  interpretBusy.value = true
  interpretation.value = null
  try {
    const mod = await import('html2canvas')
    const canvas = await mod.default(evalBlock.value, { backgroundColor: cssVar('--bg-diagram', '#16171a'), scale: 2 })
    const img = canvas.toDataURL('image/png')
    const e = selectedEval.value
    const data = {
      tag: e.tag,
      trained_pass: e.trained_pass,
      random_pass: e.random_pass,
      per_feature: e.features.map((f) => ({
        feature: f,
        pass: e.trained_per_feature[f]?.pass ?? null,
        fall: e.trained_per_feature[f]?.fall ?? null,
        mean_progress: e.trained_per_feature[f]?.mean_progress ?? null,
      })),
    }
    interpretation.value = await api.chartInterpret(`效果对比 · ${selected.value?.name ?? ''}（${e.tag}）`, data, img)
  } catch (e) {
    ui.push('err', `图表解读失败：${(e as Error).message}`)
  } finally {
    interpretBusy.value = false
  }
}

onMounted(refresh)
</script>

<template>
  <div>
    <div class="view-head">
      <h1>策略中心</h1>
      <span class="view-sub">M3′ · 策略版本库（m4 产物只读引用）+ 评估对比（eval 产物真数据）+ 航线包 + 网关真下发（Mock 载体 + 模拟真机验证）</span>
    </div>

    <div class="stat-grid">
      <div v-for="s in stats" :key="s.label" class="stat-card">
        <div class="stat-label">{{ s.label }}</div>
        <div class="stat-value">{{ s.value }}<span v-if="s.unit" class="stat-unit">{{ s.unit }}</span></div>
        <div class="stat-sub">{{ s.sub }}</div>
      </div>
    </div>

    <div class="strategy-layout layout-collapse">
      <div class="panel">
        <div class="panel-title" style="display: flex; justify-content: space-between; align-items: center">
          <span>策略版本管理</span>
          <div class="seg-switch">
            <button :class="{ active: deviceFilter === 'all' }" @click="deviceFilter = 'all'">全部</button>
            <button :class="{ active: deviceFilter === 'quadruped' }" @click="deviceFilter = 'quadruped'">机器狗</button>
            <button :class="{ active: deviceFilter === 'drone' }" @click="deviceFilter = 'drone'">无人机</button>
          </div>
        </div>

        <table class="data-table">
          <thead>
            <tr>
              <th>版本</th><th style="width: 80px">算法</th><th style="width: 80px">品类</th><th style="width: 120px">下发记录</th><th style="width: 150px">操作</th>
            </tr>
          </thead>
          <tbody>
            <tr v-for="p in filtered" :key="p.id" class="clickable" :class="{ selected: p.id === selectedId }" @click="selectedId = p.id">
              <td>
                {{ p.name }}
                <div class="stat-sub">{{ originLabel(p.meta.origin) }} · {{ (p.created_at ?? '').slice(0, 10) }}</div>
              </td>
              <td class="mono">{{ p.algorithm }}</td>
              <td><span class="tag">{{ p.device_kind === 'quadruped' ? '机器狗' : '无人机' }}</span></td>
              <td>
                <span v-if="(p.meta.deploys ?? []).length" class="tag" :class="(p.meta.deploys!.at(-1)!.ok === false) ? 'warn' : 'done'" :title="deployTitle(p.meta.deploys!.at(-1)!)">{{ deployTag(p.meta.deploys!.at(-1)!) }}</span>
                <span v-if="verifyLabel(p.meta.deploys?.at(-1)?.hil_verify)" class="tag" :class="p.meta.deploys!.at(-1)!.hil_verify!.result === 'pass' ? 'done' : 'warn'">{{ verifyLabel(p.meta.deploys!.at(-1)!.hil_verify) }}</span>
                <span v-if="!(p.meta.deploys ?? []).length" class="stat-sub">未下发</span>
              </td>
              <td>
                <button class="btn" style="padding: 2px 10px" :disabled="deploying" @click.stop="deploy(p)">下发</button>
                <button class="btn" style="padding: 2px 10px" @click.stop="exportPolicy(p)">导出</button>
              </td>
            </tr>
            <tr v-if="!filtered.length">
              <td colspan="5" class="stat-sub" style="text-align: center">{{ deviceFilter === 'all' ? '暂无策略（M4 训练完成后自动注册，见「作业仿真配置」发起 m4）' : `当前品类（${deviceFilter === 'quadruped' ? '机器狗' : '无人机'}）暂无策略——可切「全部」查看，或发起对应品类训练任务` }}</td>
            </tr>
          </tbody>
        </table>
        <div class="stat-sub" style="margin-top: 6px">
          「一键回流优化」已落地（票 115）：Mock 执行产物/外部文件回流 → 优化 → 检出升标签人工复核 → 再训练。
          「真机数据回流」仍不做（硬件项）。
          <router-link class="btn" style="padding: 1px 8px; font-size: 12px" to="/data-return">一键回流优化（数据回流）</router-link>
        </div>

        <div class="panel-title" style="margin-top: 16px">可执行航线（无人机）</div>
        <table v-if="waypoints.length" class="data-table">
          <thead><tr><th>航线</th><th style="width: 100px">大小</th><th style="width: 110px">下发记录</th><th style="width: 210px">操作</th></tr></thead>
          <tbody>
            <tr v-for="w in waypoints" :key="w.name">
              <td class="mono">{{ w.name }}</td>
              <td class="mono">{{ (w.size / 1024).toFixed(1) }} KB</td>
              <td>
                <span v-if="(w.deploys ?? []).length" class="tag" :class="w.deploys!.at(-1)!.ok === false ? 'warn' : 'done'" :title="`${w.deploys!.length} 次下发 · 最近 ${w.deploys!.at(-1)!.at}`">{{ w.deploys!.at(-1)!.target }}<template v-if="w.deploys!.at(-1)!.ok === false"> · 下发失败</template></span>
                <span v-if="verifyLabel(w.deploys?.at(-1)?.hil_verify)" class="tag" :class="w.deploys!.at(-1)!.hil_verify!.result === 'pass' ? 'done' : 'warn'">{{ verifyLabel(w.deploys!.at(-1)!.hil_verify) }}</span>
                <span v-if="!(w.deploys ?? []).length" class="stat-sub">未下发</span>
              </td>
              <td>
                <router-link class="btn" style="padding: 2px 10px" to="/route-editor">编辑器打开</router-link>
                <button class="btn" style="padding: 2px 10px" :disabled="deployingWp === w.name" @click="deployWaypoint(w)">{{ deployingWp === w.name ? '下发中…' : '登记并下发' }}</button>
              </td>
            </tr>
          </tbody>
        </table>
        <div v-else class="stat-sub">暂无平台航线 —— 航线编辑器创建或模板生成</div>
        <div class="stat-sub" style="margin-top: 4px">登记并下发 = 真字节 upload Mock 伴飞机网关（:8422）+ sha256 回读对账 + 模拟真机验证（「通过(模拟)」= 真机验收缺位的替代结论，明打模拟标）；真机 mission upload 硬件项不做（票 123）。</div>
      </div>

      <div class="panel">
        <div class="panel-title">版本详情{{ selected ? ` · ${selected.name}` : '' }}</div>
        <template v-if="selected">
          <div class="config-section-title">训练元数据（policy_manifest.json）</div>
          <div class="status-bar" style="justify-content: flex-start; gap: 14px; flex-wrap: wrap; margin-bottom: 10px">
            <div v-for="(v, k) in manifest" :key="k" class="status-item">
              <span class="label">{{ k }}</span><span class="val mono">{{ String(v).slice(0, 40) }}</span>
            </div>
            <div v-if="!Object.keys(manifest).length" class="stat-sub">（无 manifest）</div>
          </div>

          <!-- 票119：运行配置侧车（与 policy.npz 三件同版本下发至机载计算单元；旧 run 未回填不展示） -->
          <template v-if="runtime">
            <div class="config-section-title">运行配置（policy_runtime.json · 随包下发）</div>
            <div class="status-bar" style="justify-content: flex-start; gap: 14px; flex-wrap: wrap; margin-bottom: 10px">
              <div v-if="runtimeControl" class="status-item">
                <span class="label">控制</span>
                <span class="val mono">{{ runtimeControl.control_hz }}Hz / dt{{ runtimeControl.ctrl_dt_s }}s / clip ±{{ runtimeControl.action_clip }} / scale {{ runtimeControl.act_scale }}</span>
              </div>
              <div v-if="runtimeCommand" class="status-item">
                <span class="label">指令域</span>
                <span class="val mono">vx {{ runtimeCommand.cmd_low?.[0] }}~{{ runtimeCommand.cmd_high?.[0] }} · vy ±{{ runtimeCommand.cmd_high?.[1] }} · wyaw ±{{ runtimeCommand.cmd_high?.[2] }}</span>
              </div>
              <div v-if="runtimeJointPd" class="status-item">
                <span class="label">PD</span>
                <span class="val mono">kp {{ pdShort(runtimeJointPd.kp) }} · kd {{ pdShort(runtimeJointPd.kd) }}</span>
              </div>
              <div v-if="runtimeSafety" class="status-item">
                <span class="label">安全</span>
                <span class="val mono">看门狗 {{ runtimeSafety.watchdog_timeout_s }}s · 围栏 {{ runtimeSafety.fence_default_m }}m · 单任务 {{ runtimeSafety.max_task_s }}s</span>
              </div>
              <div class="status-item">
                <span class="label">schema</span><span class="val mono">v{{ runtime.schema_version }}</span>
              </div>
            </div>
            <div class="stat-sub" style="margin-bottom: 10px">下发通路：平台 → 机载计算单元（HTTP 三件同版本）→ 本体（DDS rt/lowcmd，真机挂账）；PD 仅随包携带，仿真侧不改（票 119）。</div>
          </template>

          <div class="config-section-title" style="display: flex; justify-content: space-between; align-items: center">
            <span>效果对比 · 评估产物（{{ selectedEval?.tag ?? '—' }}）</span>
            <button
              v-if="selectedEval"
              class="btn"
              style="padding: 2px 10px"
              :disabled="interpretBusy"
              @click="runInterpret"
            >
              {{ interpretBusy ? '解读中…' : 'AI 解读（截图+数据 → GLM）' }}
            </button>
          </div>
          <template v-if="selectedEval">
            <div ref="evalBlock">
              <div class="compare-row">
                <div class="stat-label">整体通过率（trained）</div>
                <div style="display: flex; align-items: center; gap: 10px">
                  <span class="mono" style="font-size: 22px; color: var(--accent-text)">{{ Math.round((selectedEval.trained_pass ?? 0) * 100) }}%</span>
                  <div class="progress-bar-bg" style="flex: 1"><div class="progress-bar-fill" :style="{ width: (selectedEval.trained_pass ?? 0) * 100 + '%' }"></div></div>
                </div>
                <div class="stat-sub">未训练随机基线 {{ Math.round((selectedEval.random_pass ?? 0) * 100) }}%</div>
              </div>
              <table class="data-table" style="margin-top: 10px">
                <thead><tr><th>地形特征</th><th style="width: 90px">通过率</th><th style="width: 90px">跌落率</th><th style="width: 110px">平均进度</th></tr></thead>
                <tbody>
                  <tr v-for="f in selectedEval.features" :key="f">
                    <td>{{ f }}</td>
                    <td><span class="tag" :class="passCls(selectedEval.trained_per_feature[f]?.pass ?? null)">{{ Math.round((selectedEval.trained_per_feature[f]?.pass ?? 0) * 100) }}%</span></td>
                    <td class="mono">{{ Math.round((selectedEval.trained_per_feature[f]?.fall ?? 0) * 100) }}%</td>
                    <td class="mono">{{ (selectedEval.trained_per_feature[f]?.mean_progress ?? 0).toFixed(2) }}</td>
                  </tr>
                </tbody>
              </table>
            </div>

            <!-- 票据 26 ⑥：AI 图表解读（就地展示） -->
            <div v-if="interpretation" class="ai-draft" style="margin-top: 10px">
              <div class="ai-draft-head">图表解读 · {{ interpretation.model }} · 截图 + 结构化数据双通道</div>
              <div class="status-bar" style="justify-content: flex-start; gap: 16px; margin: 8px 0">
                <div class="status-item">
                  <span class="label">总结</span>
                  <span class="val">{{ interpretation.interpretation.headline }}</span>
                </div>
              </div>
              <div v-if="interpretation.interpretation.key_findings?.length" class="stat-sub">
                要点：{{ interpretation.interpretation.key_findings.join('；') }}
              </div>
              <div v-if="interpretation.interpretation.anomalies?.length" class="stat-sub" style="color: var(--warning)">
                异常：{{ interpretation.interpretation.anomalies.join('；') }}
              </div>
              <div v-if="interpretation.interpretation.conclusion" class="stat-sub" style="margin-top: 4px">
                结论：{{ interpretation.interpretation.conclusion }}
              </div>
            </div>
          </template>
          <div v-else class="stat-sub">暂无 eval 产物（发起 m4 训练任务后生成）</div>

          <div class="config-section-title" style="margin-top: 14px">部署与迁移</div>
          <div class="stat-sub" style="line-height: 1.9">
            下发 = 选中策略包三件套真字节 deploy Mock 设备网关 :8420（无会话自动拉起、有会话热切换——下一控制步生效）；
            会话启动采用 active 版本（无 active 缺省回约定名 m4_vel_{robot}_v1）。「通过(模拟)」= 真机 FC/HIL 验收缺位的模拟替代结论（硬件不做）。<br />
            迁移等级文案（参数校准/领域自适应/零样本）为示意标注（design-spec 规范）；评估产物以 eval_metrics.json 为准。
          </div>
          <div v-if="(selected.meta.deploys ?? []).length" class="config-section-title" style="margin-top: 10px">下发历史</div>
          <div v-for="(d, i) in selected.meta.deploys ?? []" :key="i" class="log-line">
            <span class="ts">{{ d.at }}</span>
            <span class="msg">
              {{ d.gateway }} ·
              <template v-if="d.deploy">
                {{ d.deploy }} 真下发（{{ d.ok === false ? `失败：${d.error}` : `ack ${d.ack?.deployed?.join(' + ') ?? '—'}` }}）<template v-if="d.hil_verify"> · 模拟验证{{ d.hil_verify.result === 'pass' ? '通过' : '失败' }}</template><template v-if="d.active"> · active</template>
              </template>
              <template v-else-if="d.note">{{ d.note }}</template>
              <template v-else>策略已登记</template>
            </span>
          </div>
        </template>
        <div v-else class="stat-sub">左侧选择策略查看详情</div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.strategy-layout {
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
.compare-row {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 10px 14px;
}
</style>

<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import { api, type IndustryPackDTO, type IndustryPackSummaryDTO } from '@/api/client'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const router = useRouter()

const packs = ref<IndustryPackSummaryDTO[]>([])
const pack = ref<IndustryPackDTO | null>(null)
const launching = ref(false)

const faultModes = computed(() => pack.value?.fault_modes ?? [])
const capabilityRows = computed(() => pack.value?.capability_matrix?.rows ?? [])
const capabilityNote = computed(() => pack.value?.capability_matrix?.note ?? '')
const CAPABILITY_CATS = ['dog', 'drone'] as const
const currentName = computed(() => packs.value.find((p) => p.current)?.name ?? '—')

async function openPack(id: string) {
  pack.value = await api.getIndustryPack(id).catch(() => null)
}

/** 故障模式 → 发起对应链路真实任务（行业库↔训练用例真接线）。 */
async function launch(mode: NonNullable<IndustryPackDTO['fault_modes']>[number]) {
  launching.value = true
  try {
    const task = await api.createTask({
      kind: mode.task_kind,
      name: `行业用例-${mode.name}`,
      params: mode.task_params,
      tokens: mode.task_kind === 'm4' ? ['gpu'] : ['gz-14540'],
    })
    ui.push('ok', `已发起：${task.name}（${task.id.slice(0, 8)}）`)
    void router.push({ path: '/monitor', query: { task: task.id } })
  } catch (e) {
    ui.push('err', `发起失败：${(e as Error).message}`)
  } finally {
    launching.value = false
  }
}

function coverageCls(c: string): string {
  if (c === '已覆盖') return 'done'
  if (c === 'roadmap') return 'roadmap'
  return 'warn'
}

onMounted(async () => {
  packs.value = await api.listIndustryPacks().catch(() => [])
  if (packs.value.length) await openPack(packs.value[0].id)
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>行业中心</h1>
      <span class="view-sub">M3′ · 行业模板包本地化（JSON）· 故障模式库关联真实训练用例（一键发起对应链路）· 当前行业：{{ currentName }}</span>
    </div>

    <div class="industry-cards">
      <div v-for="p in packs" :key="p.id" class="industry-card" :class="{ current: p.current }" @click="openPack(p.id)">
        <div class="industry-card-name">
          {{ p.name }}
          <span v-if="p.current" class="tag done" style="margin-left: 6px">当前</span>
        </div>
        <div class="industry-meta">
          场景包 {{ p.summary.scene_packs ?? '—' }} 个 · 规程 {{ p.summary.regulations ?? '—' }} 篇<br />
          故障模式 {{ p.summary.fault_modes ?? '—' }} 项 · 机型 {{ p.summary.device_models ?? '—' }} 款<br />
          覆盖：{{ (p.summary.coverage as string[] | undefined)?.join(' / ') ?? '—' }}
        </div>
        <div class="stat-sub">其他行业包可按同一 JSON 结构扩展（数据/industry/）</div>
      </div>
    </div>

    <div class="panel" style="margin-bottom: 14px">
      <div class="panel-title">能力矩阵 · 被验证对象 × 品类</div>
      <table class="data-table" data-test="capability-matrix">
        <thead>
          <tr>
            <th style="width: 140px">被验证对象</th>
            <th>机器狗 · 策略训练链</th>
            <th>无人机 · 作业工程链</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="row in capabilityRows" :key="row.object">
            <td style="color: var(--text-primary)">{{ row.object }}</td>
            <td v-for="cat in CAPABILITY_CATS" :key="cat">
              <span class="tag" :class="coverageCls(row[cat].status)">{{ row[cat].status }}</span>
              <span v-if="row[cat].note" class="stat-sub" style="margin-left: 8px">{{ row[cat].note }}</span>
            </td>
          </tr>
          <tr v-if="!capabilityRows.length">
            <td colspan="3" class="stat-sub" style="text-align: center">（当前行业包未配置能力矩阵）</td>
          </tr>
        </tbody>
      </table>
      <div v-if="capabilityNote" class="stat-sub" style="margin-top: 8px">{{ capabilityNote }}</div>
    </div>

    <div class="panel">
      <div class="panel-title">行业故障模式库（{{ pack?.name ?? '' }} · 关联训练用例为真接线）</div>
      <table class="data-table">
        <thead>
          <tr>
            <th>故障模式</th><th>高发场景</th><th>关联训练模板</th><th style="width: 90px">训练覆盖</th><th style="width: 160px">操作</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="m in faultModes" :key="m.name">
            <td style="color: var(--text-primary)">{{ m.name }}</td>
            <td>{{ m.scene }}</td>
            <td>{{ m.template }} <span class="mono stat-sub">（{{ m.task_kind }}）</span></td>
            <td><span class="tag" :class="coverageCls(m.coverage)">{{ m.coverage }}</span></td>
            <td>
              <button class="btn btn-primary" style="padding: 2px 10px" :disabled="launching" @click="launch(m)">
                发起用例
              </button>
            </td>
          </tr>
          <tr v-if="!faultModes.length">
            <td colspan="5" class="stat-sub" style="text-align: center">（无故障模式条目）</td>
          </tr>
        </tbody>
      </table>
      <div class="stat-sub" style="margin-top: 8px">
        「发起用例」= 按行业包内 task_kind + task_params 创建真实链路任务（M4F 注入 / M2b 避障 / M4 训练），执行与指标见任务中心与仿真监控。
      </div>
    </div>

    <div class="panel" style="margin-top: 14px">
      <div class="panel-title">场景包与作业规程</div>
      <table v-if="(pack?.scene_packs ?? []).length" class="data-table">
        <thead><tr><th>场景包</th><th>关联场景资产</th><th>适用训练</th></tr></thead>
        <tbody>
          <tr v-for="s in pack?.scene_packs ?? []" :key="s.name">
            <td style="color: var(--text-primary)">{{ s.name }}</td>
            <td class="mono">{{ s.scene_asset }}</td>
            <td>{{ s.training }}</td>
          </tr>
        </tbody>
      </table>
      <ul class="reg-list">
        <li v-for="r in pack?.regulations ?? []" :key="r.title">
          {{ r.title }} <span class="tag">{{ r.status }}</span>
        </li>
      </ul>
      <div class="stat-sub">{{ pack?.regulations_note ?? '' }}</div>
    </div>
  </div>
</template>

<style scoped>
.industry-cards {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(260px, 1fr));
  gap: 12px;
  margin: 14px 0;
}
.industry-card {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 14px 16px;
  cursor: pointer;
}
.industry-card.current {
  border-color: var(--accent-dim);
  box-shadow: inset 0 0 0 1px var(--accent);
}
.industry-card-name {
  color: var(--text-primary);
  font-size: 13px;
  font-weight: 600;
  margin-bottom: 6px;
}
.industry-meta {
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.8;
}
.reg-list {
  list-style: none;
  padding: 0;
  margin: 10px 0;
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 2;
}
</style>

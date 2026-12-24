<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import {
  api,
  type MaterialSuggestDTO,
  type OnboardGateDTO,
  type OnboardReportDTO,
  type ReconstructWorkspaceDTO,
  type SceneAnnotationDTO,
  type SceneAssetDTO,
  type SceneQualityDTO,
} from '@/api/client'
import { useScenePreview, type PreviewMode } from '@/three/composables/useScenePreview'
import { useStageFullscreen } from '@/three/useStageFullscreen'
import { viewpointsFromMeta } from '@/three/sceneViewpoints'
import { palantirDarken, palantirExposure, proto3dMode, shouldDarken } from '@/three/proto3d'
import { installShellDebug, protoShellRequested } from '@/three/protoShell'
import PalantirFrame from '@/components/PalantirFrame.vue'
import { usePresentationStore } from '@/stores/presentation'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const router = useRouter()
/* —— 【原型·票121】原色场景 + Palantir 外壳（?proto=chrome） —— */
const presentation = usePresentationStore()
const chromeOn = computed(() => presentation.chrome)
const scenesReadout = computed(() => `${selected.value?.name ?? '—'} · FPS ${fps.value}`)

const scenes = ref<SceneAssetDTO[]>([])
const selectedId = ref('')
const loading = ref(false)

const previewEl = ref<HTMLElement | null>(null)
// 票97 追加:3D 预览舞台全屏
const { fsActive, toggleFs } = useStageFullscreen(previewEl)
const previewMode = ref<PreviewMode>('corridor')
/* 【原型·票105】3D 预览暗色化：?proto3d=scene|filter（与监控页同参数） */
const proto = proto3dMode()
const protoDark = proto === 'scene' || proto === 'full'
const protoFilter = proto === 'filter'
const { replicaOk, fps, selectReplica, captureStill, worldAxes, setWorldAxes, viewpoints, setViewpoints, flyToViewpoint, resetView, view, getActiveScene } = useScenePreview(previewEl, previewMode)

/* —— 票 183:参考件余量刀(口径注记块+缺省视角一键;页面语义逐页改写非照搬,缺省=既有行为零回退) —— */
const notesOpen = ref(true)
onMounted(() => {
  ;(window as unknown as Record<string, unknown>).__p183s = {
    get notesOpen() {
      return notesOpen.value
    },
    setNotesOpen: (v: boolean) => {
      notesOpen.value = v
    },
    resetView: () => resetView(),
    cam: () => view.camera.value?.position.toArray().map((v) => +v.toFixed(1)) ?? null,
  }
})

/* —— M4′ GLM 多模态①② + 票据 26 ③：AI 语义标注 / 材质建议 / 场景质检视觉诊断 —— */
const aiBusy = ref<'' | 'annotate' | 'material' | 'quality'>('')
const annotationDraft = ref<SceneAnnotationDTO | null>(null)
const materialDraft = ref<MaterialSuggestDTO | null>(null)
const pickedBindings = ref<Set<number>>(new Set())
const qualityDraft = ref<SceneQualityDTO | null>(null)

const appliedAnnotation = computed(() => {
  const meta = selected.value?.meta as
    | { ai_annotation?: { annotation?: SceneAnnotationDTO['annotation']; applied_at?: string } }
    | undefined
  return meta?.ai_annotation?.annotation ? meta.ai_annotation : null
})

const appliedQuality = computed(() => {
  const meta = selected.value?.meta as
    | { quality_report?: { report?: SceneQualityDTO['report']; applied_at?: string; model?: string } }
    | undefined
  return meta?.quality_report?.report ? meta.quality_report : null
})

const OVERALL_LABEL: Record<string, string> = { pass: '通过', warn: '预警', fail: '不通过' }

function requireCapture(): string | null {
  const img = captureStill()
  if (!img) {
    ui.push('err', '3D 预览未就绪，无法截图（先加载可预览场景）')
    return null
  }
  return img
}

async function runAnnotate() {
  if (!selected.value) return
  const img = requireCapture()
  if (!img) return
  aiBusy.value = 'annotate'
  annotationDraft.value = null
  try {
    annotationDraft.value = await api.annotateScene(selected.value.id, img)
  } catch (e) {
    ui.push('err', `语义标注失败：${(e as Error).message}`)
  } finally {
    aiBusy.value = ''
  }
}

async function applyAnnotation() {
  if (!annotationDraft.value || !selected.value) return
  try {
    await api.applySceneAnnotation(selected.value.id, annotationDraft.value.annotation)
    ui.push('ok', '语义标注已入库（scene_assets.meta.ai_annotation）')
    annotationDraft.value = null
    await refresh()
  } catch (e) {
    ui.push('err', `入库失败：${(e as Error).message}`)
  }
}

async function runMaterial() {
  if (!selected.value) return
  const img = requireCapture()
  if (!img) return
  aiBusy.value = 'material'
  materialDraft.value = null
  pickedBindings.value = new Set()
  try {
    materialDraft.value = await api.materialSuggest(img)
    materialDraft.value.suggestions.forEach((s, i) => {
      if (s.matched) pickedBindings.value.add(i)
    })
  } catch (e) {
    ui.push('err', `材质建议失败：${(e as Error).message}`)
  } finally {
    aiBusy.value = ''
  }
}

async function applyBindings() {
  if (!materialDraft.value || !selected.value) return
  const bindings = [...pickedBindings.value].map((i) => {
    const s = materialDraft.value!.suggestions[i]
    return { identified: s.identified, where: s.where, material: s.matched, physics: s.physics }
  })
  if (!bindings.length) {
    ui.push('err', '请先勾选要绑定的材质建议')
    return
  }
  try {
    await api.applyMaterialBindings(selected.value.id, bindings)
    ui.push('ok', `已绑定 ${bindings.length} 项材质物理参数（人工确认）`)
    materialDraft.value = null
    await refresh()
  } catch (e) {
    ui.push('err', `绑定失败：${(e as Error).message}`)
  }
}

/* —— 票据 26 ③场景质检视觉诊断：平台算几何指标 + 预览截图同传 GLM，人工确认入库 —— */
async function runQuality() {
  if (!selected.value) return
  const img = requireCapture()
  if (!img) return
  aiBusy.value = 'quality'
  qualityDraft.value = null
  try {
    qualityDraft.value = await api.sceneQuality(selected.value.id, img)
  } catch (e) {
    ui.push('err', `场景质检失败：${(e as Error).message}`)
  } finally {
    aiBusy.value = ''
  }
}

async function applyQuality() {
  if (!qualityDraft.value || !selected.value) return
  try {
    await api.applySceneQuality(selected.value.id, qualityDraft.value.report)
    ui.push('ok', '质检报告已入库（scene_assets.meta.quality_report）')
    qualityDraft.value = null
    await refresh()
  } catch (e) {
    ui.push('err', `质检入库失败：${(e as Error).message}`)
  }
}

/* —— 票123：flight_plan 下发 = 登记台账 + 真字节 upload Mock 伴飞机网关(:8422) + 对账 + 模拟真机验证 —— */
const deployingFp = ref(false)
async function deployFlightPlan(s: SceneAssetDTO) {
  if (deployingFp.value) return
  deployingFp.value = true
  try {
    const rec = await api.deployFlightPlan(s.name)
    ;(s.meta.deploys ??= []).push(rec)
    if (rec.ok === false) {
      ui.push('err', `真下发失败（已登记台账）：${rec.error ?? '未知原因'}`)
    } else {
      const v = rec.hil_verify?.result === 'pass' ? '通过（模拟）' : '失败（模拟预检）'
      ui.push('ok', `已下发 Mock 伴飞机网关（${rec.gateway}）· sha256 回读对账一致 · 模拟真机验证 ${v}`)
    }
  } catch (e) {
    ui.push('err', `下发失败：${(e as Error).message}`)
  } finally {
    deployingFp.value = false
  }
}

const SOURCE_LABEL: Record<string, string> = {
  procedural: '程序化',
  local: '本地注册',
  upload: '上传',
  reconstructed: '已重建',
}
const STATUS_TAG: Record<string, { cls: string; label: string }> = {
  ready: { cls: 'done', label: '可用' },
  raw: { cls: '', label: '原始数据' },
  missing: { cls: 'warn', label: '产物缺失' },
}

const selected = computed(() => scenes.value.find((s) => s.id === selectedId.value) ?? null)

/* —— 票189:onboarding 四段门预检(188 出范围面 API 化;卡片一键只读预检,结果内联面板) —— */
const onboardBusy = ref('')
const onboardResult = ref<{ name: string; pass: boolean; gates: OnboardGateDTO[]; recipe: OnboardReportDTO['recipe'] } | null>(null)
async function runOnboard(s: SceneAssetDTO): Promise<void> {
  if (onboardBusy.value) return
  onboardBusy.value = s.name
  try {
    const r = await api.onboardScene(s.name, false)
    onboardResult.value = { name: s.name, pass: r.pass, gates: r.report.gates ?? [], recipe: r.report.recipe }
    ui.push(r.pass ? 'ok' : 'err', `onboarding 预检 ${s.name}: ${r.pass ? 'PASS' : 'FAIL'}`)
  } catch (e) {
    ui.push('err', `onboarding 预检失败:${(e as Error).message}`)
  } finally {
    onboardBusy.value = ''
  }
}
const stats = computed(() => {
  const ready = scenes.value.filter((s) => s.status === 'ready').length
  const raw = scenes.value.length - ready
  return [
    { label: '场景资产', value: String(scenes.value.length), unit: '个', sub: `${ready} 可用 / ${raw} 原始数据` },
    { label: '实景重建', value: String(scenes.value.filter((s) => s.meta.renderer === 'replica').length), unit: '个', sub: 'Replica + 重建产物' },
    { label: '程序化场景', value: String(scenes.value.filter((s) => s.source === 'procedural').length), unit: '个', sub: '电力走廊（M2a/M2b/M4F）' },
    { label: 'Real2Sim 原始数据', value: String(scenes.value.filter((s) => s.status === 'raw').length), unit: '项', sub: 'COLMAP 重建管线 P1' },
  ]
})

function previewable(s: SceneAssetDTO): boolean {
  // 票51:纯 splat 场景(gl=null 但 meta.splat 存在)同样可预览
  return s.status === 'ready' && (s.meta.renderer === 'corridor' || (s.meta.renderer === 'replica' && (!!s.meta.glb || !!s.meta.splat)))
}

async function select(s: SceneAssetDTO) {
  selectedId.value = s.id
  if (!previewable(s)) return
  if (s.meta.renderer === 'corridor') {
    previewMode.value = 'corridor'
    setViewpoints([]) // 票84:走廊无观察点语义
  } else {
    previewMode.value = 'replica'
    await selectReplica(
      s.meta.glb ?? '',
      s.meta.splat as import('@/three/sceneOptions').SplatInfo | undefined,
      s.meta.mesh as import('@/three/sceneOptions').MeshInfo | undefined, // 票58:mesh 呈现信息透传
      typeof s.meta.ground_z_m === 'number' ? s.meta.ground_z_m : null, // 票76续:地面基准声明
      typeof s.meta.ground === 'string' ? s.meta.ground : null, // 票131:视觉地基
    ) // 票49;票51:glb 可空
    setViewpoints(viewpointsFromMeta(s.meta)) // 票84:场景观察点(节点+fly-to+双击聚焦)
  }
}

async function refresh(pushToast = false) {
  loading.value = true
  try {
    scenes.value = await api.listSceneAssets()
    if (pushToast) ui.push('ok', `场景同步完成：${scenes.value.length} 项`)
    if (selected.value && !previewable(selected.value)) previewMode.value = 'corridor'
  } catch (e) {
    ui.push('err', `场景同步失败：${(e as Error).message}`)
  } finally {
    loading.value = false
  }
}function sizeLabel(s: SceneAssetDTO): string {
  const bytes = (s.meta.mesh_bytes as number | undefined) ?? (s.meta.glb_bytes as number | undefined) ?? (s.meta.bytes as number | undefined)
  if (!bytes) return s.meta.length_m ? `走廊长 ${s.meta.length_m} m` : '—'
  return bytes > 2**20 ? `${(bytes / 2**20).toFixed(1)} MB` : `${(bytes / 2**10).toFixed(0)} KB`
}

/* —— 新建场景向导:NBV 为硬件项不做,Real2Sim 重建(票据 20)/重建入库(票据 21)/本地资产导入可用 —— */
const wizardStep = ref(1)
const collectKey = ref<'nbv' | 'recon' | 'local' | 'import' | null>(null)
const collectOptions = [
  {
    key: 'nbv',
    title: '连接真机自动扫描（NBV 主动扫描规划）',
    desc: '机器狗自主行走 / 无人机航线扫描采集点云 —— 硬件项，本平台不做（gap-analysis C 级）',
    enabled: false,
  },
  {
    key: 'recon',
    title: '数据集版 Real2Sim 重建（COLMAP 管线）',
    desc: '已解压数据集 → COLMAP 重建 → Poisson mesh + CoACD 碰撞分解（票据 20）—— GPU 长任务，运行期间勿重启后端',
    enabled: true,
  },
  {
    key: 'import',
    title: '重建产物入库（scene_import）',
    desc: '已完成的 scene_reconstruct 工作区 → 带色 glb 预览 + Gazebo model/world（CoACD 碰撞）+ 航线建议（票据 21）—— 轻任务，无 GPU',
    enabled: true,
  },
  {
    key: 'local',
    title: '本地资产导入（glb / 已重建场景）',
    desc: '将 visual.glb 放入 assets/scenes/<名称>/ 或 frontend/public/assets/replica/，重扫即注册 —— 现在可用',
    enabled: true,
  },
] as const

/* —— Real2Sim 重建发起（票据 20 scene_reconstruct runner,持 gpu 令牌） —— */
const reconDataset = ref('')
const reconBusy = ref(false)
const reconDatasets = computed(() =>
  scenes.value.filter(
    (s) =>
      s.status === 'raw' &&
      s.meta.category === 'reconstruction_input' &&
      s.path &&
      !/\.(7z|zip|rar)$/i.test(s.path),
  ),
)
function datasetParam(s: SceneAssetDTO): string {
  return (s.path ?? '').replace(/^datasets\//, '')
}
function pickCollect(key: 'nbv' | 'recon' | 'local' | 'import') {
  const opt = collectOptions.find((o) => o.key === key)
  if (!opt?.enabled) return
  collectKey.value = key
  if (key === 'recon') {
    if (!reconDataset.value && reconDatasets.value.length) {
      reconDataset.value = reconDatasets.value[0].path!
    }
  } else if (key === 'import') {
    void loadWorkspaces()
    wizardStep.value = 3
  } else {
    wizardStep.value = 2
  }
}

/* —— 重建产物入库（票据 21 scene_import runner,轻任务无令牌） —— */
const workspaces = ref<ReconstructWorkspaceDTO[]>([])
const importWorkspace = ref('')
const importBusy = ref(false)
async function loadWorkspaces() {
  try {
    workspaces.value = (await api.listReconstructWorkspaces()).items
    if (!importWorkspace.value) {
      importWorkspace.value = (workspaces.value.find((w) => w.ready)?.workspace) ?? ''
    }
  } catch (e) {
    ui.push('err', `工作区清单失败：${(e as Error).message}`)
  }
}
async function submitImport() {
  if (!importWorkspace.value || importBusy.value) return
  importBusy.value = true
  try {
    const ws = workspaces.value.find((w) => w.workspace === importWorkspace.value)!
    const task = await api.createTask({
      kind: 'scene_import',
      name: `场景入库-${ws.dataset}`,
      params: { workspace: ws.workspace },
      tokens: [],
    })
    ui.push('ok', `入库任务已提交：${ws.workspace}（转换 + Gazebo 组装 + 航线建议）`)
    void router.push({ path: '/monitor', query: { task: task.id } })
  } catch (e) {
    ui.push('err', `入库提交失败：${(e as Error).message}`)
  } finally {
    importBusy.value = false
  }
}
async function submitRecon() {
  if (!reconDataset.value || reconBusy.value) return
  reconBusy.value = true
  try {
    const dataset = datasetParam(reconDatasets.value.find((s) => s.path === reconDataset.value)!)
    const task = await api.createTask({
      kind: 'scene_reconstruct',
      name: `Real2Sim重建-${dataset}`,
      params: { dataset },
      tokens: ['gpu'],
    })
    ui.push('ok', `重建任务已提交：${dataset}（COLMAP 管线，GPU 长任务）`)
    void router.push({ path: '/monitor', query: { task: task.id } })
  } catch (e) {
    ui.push('err', `重建提交失败：${(e as Error).message}`)
  } finally {
    reconBusy.value = false
  }
}

onMounted(async () => {
  if (import.meta.env.DEV || protoShellRequested()) {
    installShellDebug(
      () => ({ scene: getActiveScene(), renderer: view.renderer.value }),
      () => ({ present: presentation.presenting, chrome: presentation.chrome, briefOpen: presentation.briefOpen }),
    )
  }
  if (protoDark) {
    // 场景随卡片切换而重建，逐帧幂等补暗色（userData 打标，不重复压光）
    view.onFrame(() => {
      const sc = getActiveScene()
      if (!sc || !shouldDarken(sc)) return
      palantirDarken(sc)
      if (view.renderer.value) palantirExposure(view.renderer.value)
    })
  }
  await refresh()
  const first = scenes.value.find((s) => previewable(s))
  if (first) void select(first)
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>场景管理</h1>
      <span class="view-sub">M3′ · datasets 只读注册 / 程序化 / 已重建资产 · COLMAP 重建管线 P1</span>
    </div>

    <div class="stat-grid">
      <div v-for="s in stats" :key="s.label" class="stat-card">
        <div class="stat-label">{{ s.label }}</div>
        <div class="stat-value">{{ s.value }}<span class="stat-unit">{{ s.unit }}</span></div>
        <div class="stat-sub">{{ s.sub }}</div>
      </div>
    </div>

    <div class="scenes-layout layout-collapse">
      <!-- 场景卡片 -->
      <div>
        <div style="display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px">
          <div class="panel-title" style="margin: 0">场景库</div>
          <button class="btn" style="padding: 3px 12px" :disabled="loading" @click="refresh(true)">重新扫描</button>
        </div>
        <div class="scene-cards">
          <button
            v-for="s in scenes"
            :key="s.id"
            class="scene-card"
            :class="{ selected: s.id === selectedId, previewable: previewable(s) }"
            @click="select(s)"
          >
            <div class="scene-card-name">{{ s.name }}</div>
            <div class="scene-card-meta">
              {{ SOURCE_LABEL[s.source] ?? s.source }} · {{ sizeLabel(s) }}
            </div>
            <div style="margin-top: 6px; display: flex; gap: 6px; flex-wrap: wrap">
              <span class="tag" :class="STATUS_TAG[s.status]?.cls">{{ STATUS_TAG[s.status]?.label ?? s.status }}</span>
              <span v-if="s.meta.renderer === 'replica'" class="tag">实景 3D</span>
              <span v-else-if="s.meta.renderer === 'corridor'" class="tag">程序化 3D</span>
              <span v-if="s.meta.flight_plan" class="tag">航线计划</span>
              <span v-if="(s.meta.deploys ?? []).length" class="tag" :class="s.meta.deploys!.at(-1)!.ok === false ? 'warn' : 'done'" :title="`最近下发 ${s.meta.deploys!.at(-1)!.target} · ${s.meta.deploys!.at(-1)!.at}`">已下发</span>
              <span
                v-if="(s.meta.quality_report as { demo_level?: boolean; note?: string } | undefined)?.demo_level"
                class="tag warn"
                :title="(s.meta.quality_report as { note?: string })?.note"
              >演示级</span>
              <span
                class="tag tag-btn"
                :class="{ busy: onboardBusy === s.name }"
                :title="'票188 onboarding 四段门预检(只读,不落包)'"
                @click.stop="runOnboard(s)"
              >{{ onboardBusy === s.name ? '预检中…' : 'onboarding' }}</span>
            </div>
          </button>
        </div>
        <div class="stat-sub" style="margin-top: 8px">
          扫描源：datasets/（只读引用）· assets/scenes/（平台重建产物）· 程序化内置；点击卡片加载 3D 预览。
        </div>

        <!-- 票189:onboarding 预检结果内联面板 -->
        <div v-if="onboardResult" class="panel" style="margin-top: 16px">
          <div class="panel-title">
            Onboarding 预检 · {{ onboardResult.name }}
            <span class="tag" :class="onboardResult.pass ? 'done' : 'warn'" style="margin-left: 8px">{{ onboardResult.pass ? 'PASS' : 'FAIL' }}</span>
            <button class="btn" style="padding: 1px 8px; margin-left: auto" @click="onboardResult = null">收起</button>
          </div>
          <div v-for="g in onboardResult.gates" :key="g.id" class="stat-sub">
            [{{ g.ok ? '×' : ' ' }}] <b>{{ g.id }} {{ g.name }}</b> — {{ g.detail }}
          </div>
          <div v-if="onboardResult.recipe" class="stat-sub" style="margin-top: 6px">
            配方推荐：l0_ground=<b>{{ onboardResult.recipe.l0_ground?.recommended ?? '—' }}</b>
            · cull=<b>{{ onboardResult.recipe.cull_ground_hulls?.recommended ?? '—' }}</b>
            · patrol=<b>{{ onboardResult.recipe.patrol_plan?.mode ?? '—' }}</b>
          </div>
          <div v-if="onboardResult.recipe?.policy_note" class="stat-sub">策略注记：{{ onboardResult.recipe.policy_note }}</div>
        </div>

        <!-- 新建场景向导（壳） -->
        <div class="panel" style="margin-top: 16px">
          <div class="panel-title">新建场景向导</div>
          <div class="wizard-steps">
            <div v-for="i in 3" :key="i" class="wizard-step" :class="{ active: wizardStep === i }">
              <span class="step-num">{{ i }}</span>{{ ['采集方式', '资产放置', '入库确认'][i - 1] }}
            </div>
          </div>

          <div v-if="wizardStep === 1" class="form-row">
            <div
              v-for="opt in collectOptions"
              :key="opt.key"
              class="wizard-option"
              :class="{ selected: collectKey === opt.key, disabled: !opt.enabled }"
              @click="pickCollect(opt.key)"
            >
              <div class="wizard-option-radio"></div>
              <div>
                <div class="wizard-option-title">{{ opt.title }}<span v-if="!opt.enabled" class="tag" style="margin-left: 6px">硬件项 · 不做</span><span v-else-if="opt.key === 'recon'" class="tag" style="margin-left: 6px">票据 20 · 可用</span><span v-else-if="opt.key === 'import'" class="tag" style="margin-left: 6px">票据 21 · 可用</span></div>
                <div class="wizard-option-desc">{{ opt.desc }}</div>
              </div>
            </div>
          </div>

          <!-- Real2Sim 重建表单（票据 20 scene_reconstruct） -->
          <div v-if="wizardStep === 1 && collectKey === 'recon'" class="form-row" style="margin-top: 12px">
            <div class="stat-sub" style="line-height: 1.8">
              数据集 = datasets/ 已解压目录（场景库「原始数据」项）；管线 = COLMAP 特征→匹配→重建
              （已知位姿自动走 point_triangulator）→ 稠密 → Poisson → CoACD 碰撞；有激光真值的数据集自动对标。
            </div>
            <div class="form-row" style="flex-direction: column; gap: 8px">
              <div style="display: flex; flex-direction: column; gap: 6px">
                <label class="stat-label" for="recon-dataset">重建数据集</label>
                <select id="recon-dataset" v-model="reconDataset" class="mono" style="background: var(--bg-elevated); color: var(--text-primary); border: 1px solid var(--border); padding: 6px 8px">
                  <option v-for="s in reconDatasets" :key="s.id" :value="s.path">{{ s.name }}（{{ datasetParam(s) }}）</option>
                </select>
                <span v-if="!reconDatasets.length" class="stat-sub">暂无已解压数据集（先解压校验并重扫）</span>
              </div>
              <div style="display: flex; gap: 8px; align-items: center">
                <button class="btn btn-primary" :disabled="reconBusy || !reconDataset" @click="submitRecon">
                  {{ reconBusy ? '提交中…' : '发起重建任务' }}
                </button>
                <span class="stat-sub">持 gpu 资源令牌（与 M4 训练互斥）· 预计数十分钟至数小时</span>
              </div>
            </div>
          </div>

          <div v-else-if="wizardStep === 2" class="form-row">
            <div class="stat-sub" style="line-height: 2">
              放置方式二选一：<br />
              ① <span class="mono">assets/scenes/&lt;名称&gt;/visual.glb</span> —— 平台重建资产区（含 collision.stl / process_report.json 更佳）；<br />
              ② <span class="mono">frontend/public/assets/replica/&lt;名称&gt;.glb</span> —— Replica 系实景，自动与 datasets/replica/&lt;名称&gt; 关联。
            </div>
            <div class="btn-group">
              <button class="btn" @click="wizardStep = 1">上一步</button>
              <button class="btn btn-primary" @click="wizardStep = 3">下一步</button>
            </div>
          </div>

          <div v-else-if="wizardStep === 3 && collectKey === 'import'" class="form-row" style="margin-top: 12px">
            <div class="stat-sub" style="line-height: 1.8">
              重建产物入库（票据 21）：scene_reconstruct 工作区 → 带色 glb 预览 + Gazebo model/world
              （视觉 OBJ 灰模 + CoACD 碰撞，dartsim）+ 自由空间航线建议（spawn + 8 点环）。完成后自动入库。
            </div>
            <div class="form-row" style="flex-direction: column; gap: 8px">
              <div style="display: flex; flex-direction: column; gap: 6px">
                <label class="stat-label" for="import-workspace">重建工作区</label>
                <select id="import-workspace" v-model="importWorkspace" class="mono" style="background: var(--bg-elevated); color: var(--text-primary); border: 1px solid var(--border); padding: 6px 8px">
                  <option v-for="w in workspaces" :key="w.workspace" :value="w.workspace" :disabled="!w.ready">
                    {{ w.workspace }}（{{ w.dataset }}{{ w.ready ? ` · ${w.collision_chunks} chunk` : ' · 产物不全' }}{{ w.imported_scene ? ` · 已入库 ${w.imported_scene}` : '' }}）
                  </option>
                </select>
                <span v-if="!workspaces.length" class="stat-sub">暂无重建工作区（先在「采集方式」发起 Real2Sim 重建）</span>
              </div>
              <div style="display: flex; gap: 8px; align-items: center">
                <button class="btn btn-primary" :disabled="importBusy || !importWorkspace" @click="submitImport">
                  {{ importBusy ? '提交中…' : '发起入库任务' }}
                </button>
                <span class="stat-sub">轻任务（CPU，无资源令牌）· 完成后场景库自动 ready</span>
              </div>
            </div>
          </div>

          <div v-else class="form-row">
            <div class="stat-sub">入库 = 文件系统扫描自动注册（幂等）；语义标注走详情区「AI 增强」（GLM 多模态①，已接入）。</div>
            <div class="btn-group">
              <button class="btn" @click="wizardStep = 2">上一步</button>
              <button class="btn btn-primary" @click="refresh(true); wizardStep = 1">扫描入库</button>
            </div>
          </div>
        </div>
      </div>

      <!-- 详情 + 3D 预览 -->
      <div>
        <div v-if="selected" class="panel">
          <div class="panel-title">场景详情 · {{ selected.name }}</div>
          <div class="status-bar" style="justify-content: flex-start; gap: 16px; margin-bottom: 10px">
            <div class="status-item"><span class="label">来源</span><span class="val">{{ SOURCE_LABEL[selected.source] ?? selected.source }}</span></div>
            <div class="status-item"><span class="label">路径</span><span class="val mono">{{ selected.path ?? '内置' }}</span></div>
            <div class="status-item"><span class="label">渲染</span><span class="val">{{ selected.meta.renderer ?? '—' }}</span></div>
            <div class="status-item"><span class="label">FPS</span><span class="val">{{ fps }}</span></div>
          </div>

          <!-- 票123：flight_plan 登记并下发（仅盘上有 flight_plan.json 的场景显示；真字节 → Mock 伴飞机网关 :8422） -->
          <div v-if="selected.meta.flight_plan" style="display: flex; align-items: center; gap: 10px; margin-bottom: 10px; flex-wrap: wrap">
            <button class="btn btn-primary" style="padding: 2px 12px" :disabled="deployingFp" @click="deployFlightPlan(selected)">
              {{ deployingFp ? '下发中…' : '登记并下发（flight_plan）' }}
            </button>
            <span v-if="(selected.meta.deploys ?? []).length" class="stat-sub mono">
              最近：{{ selected.meta.deploys!.at(-1)!.target }} · {{ selected.meta.deploys!.at(-1)!.at }}<template v-if="selected.meta.deploys!.at(-1)!.ok === false"> · 失败：{{ selected.meta.deploys!.at(-1)!.error }}</template><template v-else-if="selected.meta.deploys!.at(-1)!.hil_verify"> · 模拟验证{{ selected.meta.deploys!.at(-1)!.hil_verify!.result === 'pass' ? '通过' : '失败' }}</template>
            </span>
            <span v-else class="stat-sub">未下发（下发 = 真字节上传 Mock 伴飞机网关）</span>
          </div>

          <!-- 舞台常驻：useThreeView 的 onMounted 只跑一次，容器不能进 v-if（否则点击卡片后永不初始化） -->
          <div ref="previewEl" class="preview-stage" :class="{ 'proto-filter': protoFilter }">
            <!-- 【原型·票121】原色场景 + Palantir 外壳（四角框线/刻度/HUD，不加 filter） -->
            <PalantirFrame :active="chromeOn" label="SCENE PREVIEW // ORIGINAL COLOR" :readout="scenesReadout" label-position="bottom-right" />
            <div v-if="protoDark || protoFilter" class="proto-grid-overlay"></div>
            <!-- 票97 追加:3D 舞台全屏 -->
            <button
              class="btn stage-fs-btn"
              data-test="stage-fullscreen"
              :title="fsActive ? '退出全屏(Esc)' : '3D 窗口全屏'"
              @click="toggleFs"
            >{{ fsActive ? '退出全屏' : '全屏' }}</button>
            <div class="pane-tag" style="display: flex; align-items: center; gap: 10px">
              <span>3D 预览 · {{ selected?.name ?? '—' }}</span>
              <button
                class="btn"
                :class="{ 'btn-primary': worldAxes }"
                style="padding: 1px 10px; font-size: 12px; pointer-events: auto"
                title="原点世界坐标轴:红=Y竖直 蓝=X 绿=Z(票83 朝向判读)"
                @click="setWorldAxes(!worldAxes)"
              >世界轴 {{ worldAxes ? '开' : '关' }}</button>
              <!-- 票 183:回到缺省视角一键(观察点 fly-to/双击聚焦的反向;位姿=场景装载缺省) -->
              <button
                class="btn"
                style="padding: 1px 10px; font-size: 12px; pointer-events: auto"
                title="回到场景装载缺省机位(观察点/双击聚焦后的反向一键;票 183)"
                data-test="reset-view"
                @click="resetView"
              >缺省视角</button>
            </div>
            <!-- 票84:场景观察点列表(节点 fly-to;预览画布另支持双击模型面聚焦) -->
            <div v-if="previewMode === 'replica' && viewpoints.length" class="vp-list">
              <button
                v-for="(v, i) in viewpoints"
                :key="v.name + i"
                class="vp-btn"
                :title="v.note ? `${v.name} · ${v.note}` : v.name"
                @click="flyToViewpoint(i)"
              ><span class="num">{{ i + 1 }}</span>{{ v.name }}</button>
              <span class="vp-hint">观察点：点击节点飞往 · 滚轮前进/后退 · 双击表面聚焦</span>
            </div>
            <!-- 票 183:口径注记块(右上可折叠,全屏钮下方;场景预览页诚实口径,逐页改写非照搬) -->
            <div class="notes-panel" :class="{ collapsed: !notesOpen }" data-test="notes-panel" @pointerdown.stop @click.stop @wheel.stop>
              <button class="notes-head" data-test="notes-head" @click="notesOpen = !notesOpen">
                <span>口径注记</span>
                <span class="tag">如实</span>
                <span class="notes-fold">{{ notesOpen ? '▾' : '▸' }}</span>
              </button>
              <ul v-show="notesOpen" class="notes-body">
                <li>数据源三径:datasets/ 只读引用 · assets/scenes/ 平台重建 · 程序化内置(走廊)</li>
                <li>实景装载:visual.glb 网格;3DGS splat 场景按 meta.splat 装载(票 49)</li>
                <li>世界轴:红=Y 竖直 · 蓝=X · 绿=Z,原点恒显透建筑(票 83 朝向判读)</li>
                <li>观察点=meta.viewpoints 节点 fly-to · 双击表面聚焦 · 「缺省视角」=装载机位(票 183)</li>
                <li>AI 增强(标注/材质/质检)=截取当前 3D 预览送 GLM,人工确认后写入场景资产</li>
              </ul>
            </div>
            <div v-if="!selected || !previewable(selected)" class="preview-placeholder">
              <div class="grid-overlay"></div>
              <div class="dots"></div>
              <div class="placeholder-text">
                {{ selected ? '原始数据集暂无 3D 资产 · COLMAP 重建管线 P1 接入后生成场景资产' : '点击左侧场景卡片加载 3D 预览' }}
              </div>
            </div>
          </div>
          <div v-if="selected && previewable(selected) && previewMode === 'replica' && replicaOk === false" class="stat-sub" style="color: var(--warning); margin-top: 6px">
            {{ selected.meta.glb ? 'glb 加载失败：' + selected.meta.glb : 'splat 场景加载失败：' + (selected.meta.splat as any)?.url }}
          </div>

          <!-- M4′ GLM 多模态①② + 票据 26 ③：AI 增强（真实调用，人工确认后生效） -->
          <div class="panel" style="margin-top: 12px; padding: 12px 14px; background: var(--bg-elevated)">
            <div class="panel-title" style="display: flex; align-items: center; gap: 8px">
              AI 增强 · 语义标注 / 材质参数 / 场景质检
              <span class="tag ai">GLM 多模态①②③</span>
            </div>

            <div v-if="appliedAnnotation" class="status-bar" style="justify-content: flex-start; gap: 16px; margin: 8px 0">
              <div class="status-item">
                <span class="label">已入库标注</span>
                <span class="val">{{ appliedAnnotation.annotation?.scene_type ?? '—' }}</span>
              </div>
              <div class="status-item">
                <span class="label">摘要</span>
                <span class="val">{{ appliedAnnotation.annotation?.summary ?? '—' }}</span>
              </div>
              <div class="status-item">
                <span class="label">入库时间</span>
                <span class="val mono">{{ appliedAnnotation.applied_at?.slice(0, 19).replace('T', ' ') }}</span>
              </div>
            </div>

            <div v-if="appliedQuality" class="status-bar" style="justify-content: flex-start; gap: 16px; margin: 8px 0">
              <div class="status-item">
                <span class="label">已入库质检</span>
                <span class="val">
                  <span class="tag" :class="appliedQuality.report?.overall === 'pass' ? 'done' : appliedQuality.report?.overall === 'fail' ? 'warn' : 'running'">
                    {{ OVERALL_LABEL[appliedQuality.report?.overall ?? ''] ?? appliedQuality.report?.overall }}
                  </span>
                  <span v-if="appliedQuality.report?.score_1to10 != null" class="mono">{{ appliedQuality.report.score_1to10 }}/10</span>
                </span>
              </div>
              <div class="status-item">
                <span class="label">入库时间</span>
                <span class="val mono">{{ appliedQuality.applied_at?.slice(0, 19).replace('T', ' ') }}</span>
              </div>
            </div>

            <div style="display: flex; gap: 8px; margin: 8px 0; flex-wrap: wrap">
              <button class="btn btn-primary" :disabled="aiBusy !== ''" @click="runAnnotate">
                {{ aiBusy === 'annotate' ? '标注中…' : '① 语义标注（截取当前 3D 预览）' }}
              </button>
              <button class="btn" :disabled="aiBusy !== ''" @click="runMaterial">
                {{ aiBusy === 'material' ? '识别中…' : '② 材质 → 物理参数建议' }}
              </button>
              <button class="btn" :disabled="aiBusy !== ''" @click="runQuality">
                {{ aiBusy === 'quality' ? '质检中…' : '③ 场景质检（几何指标 + GLM 解读）' }}
              </button>
            </div>

            <!-- ①标注草稿：人工确认入库 -->
            <div v-if="annotationDraft" class="ai-draft">
              <div class="ai-draft-head">标注草稿 · {{ annotationDraft.model }} · 人工确认后写入场景资产</div>
              <div class="status-bar" style="justify-content: flex-start; gap: 16px">
                <div class="status-item"><span class="label">场景类型</span><span class="val">{{ annotationDraft.annotation.scene_type ?? '—' }}</span></div>
                <div class="status-item"><span class="label">概述</span><span class="val">{{ annotationDraft.annotation.summary ?? '—' }}</span></div>
                <div class="status-item"><span class="label">要素</span><span class="val">{{ annotationDraft.annotation.elements?.length ?? 0 }}</span></div>
              </div>
              <table v-if="annotationDraft.annotation.elements?.length" class="data-table" style="margin: 8px 0">
                <thead><tr><th>要素</th><th style="width: 50px">数量</th><th>方位</th><th>巡检要点</th></tr></thead>
                <tbody>
                  <tr v-for="(el, i) in annotationDraft.annotation.elements" :key="i">
                    <td>{{ el.label }}</td>
                    <td class="mono">{{ el.count ?? '—' }}</td>
                    <td>{{ el.location ?? '—' }}</td>
                    <td class="stat-sub">{{ el.inspection_hint ?? '—' }}</td>
                  </tr>
                </tbody>
              </table>
              <div v-if="annotationDraft.annotation.inspection_suggestions?.length" class="stat-sub">
                巡检建议：{{ annotationDraft.annotation.inspection_suggestions.join('；') }}
              </div>
              <div v-if="annotationDraft.annotation.risks?.length" class="stat-sub" style="color: var(--warning)">
                风险提示：{{ annotationDraft.annotation.risks.join('；') }}
              </div>
              <div class="btn-group" style="margin-top: 10px">
                <button class="btn btn-primary" @click="applyAnnotation">确认入库</button>
                <button class="btn" @click="annotationDraft = null">放弃</button>
              </div>
            </div>

            <!-- ②材质建议草稿：勾选后人工确认绑定 -->
            <div v-if="materialDraft" class="ai-draft">
              <div class="ai-draft-head">材质识别 · {{ materialDraft.model }} · 勾选后确认绑定（本地材质表匹配）</div>
              <table class="data-table" style="margin: 8px 0">
                <thead>
                  <tr><th style="width: 40px">绑</th><th>识别材质</th><th>位置</th><th>匹配</th><th>摩擦 / 恢复 / 密度 / 粗糙度</th></tr>
                </thead>
                <tbody>
                  <tr v-for="(s, i) in materialDraft.suggestions" :key="i">
                    <td><input v-model="pickedBindings" type="checkbox" :value="i" :disabled="!s.matched" /></td>
                    <td>{{ s.identified ?? '—' }}</td>
                    <td class="stat-sub">{{ s.where || '—' }}</td>
                    <td><span v-if="s.matched" class="tag done">{{ s.matched }}</span><span v-else class="stat-sub">未收录</span></td>
                    <td class="mono">
                      <template v-if="s.physics">{{ s.physics.friction }} / {{ s.physics.restitution }} / {{ s.physics.density }} / {{ s.physics.roughness }}</template>
                      <template v-else>—</template>
                    </td>
                  </tr>
                </tbody>
              </table>
              <div class="stat-sub">参数为标准手册量级值（示意口径：学习项目非实测标定）；材质表见 backend/app/services/materials.json。</div>
              <div class="btn-group" style="margin-top: 10px">
                <button class="btn btn-primary" @click="applyBindings">确认绑定（{{ pickedBindings.size }}）</button>
                <button class="btn" @click="materialDraft = null">放弃</button>
              </div>
            </div>

            <!-- ③质检草稿：人工确认入库（票据 26） -->
            <div v-if="qualityDraft" class="ai-draft">
              <div class="ai-draft-head">场景质检 · {{ qualityDraft.model }} · 几何指标算数 + GLM 解读 · 人工确认后写入场景资产</div>
              <div class="status-bar" style="justify-content: flex-start; gap: 16px; margin: 8px 0">
                <div class="status-item">
                  <span class="label">结论</span>
                  <span class="val">
                    <span class="tag" :class="qualityDraft.report.overall === 'pass' ? 'done' : qualityDraft.report.overall === 'fail' ? 'warn' : 'running'">
                      {{ OVERALL_LABEL[qualityDraft.report.overall] ?? qualityDraft.report.overall }}
                    </span>
                    <span v-if="qualityDraft.report.score_1to10 != null" class="mono">{{ qualityDraft.report.score_1to10 }}/10</span>
                  </span>
                </div>
                <div class="status-item">
                  <span class="label">指标通道</span>
                  <span class="val mono">{{ Object.keys(qualityDraft.metrics).length }} 项实算</span>
                </div>
              </div>
              <table v-if="qualityDraft.report.findings?.length" class="data-table" style="margin: 8px 0">
                <thead><tr><th>指标</th><th style="width: 110px">值</th><th>解读</th></tr></thead>
                <tbody>
                  <tr v-for="(f, i) in qualityDraft.report.findings" :key="i">
                    <td>{{ f.metric }}</td>
                    <td class="mono">{{ f.value }}</td>
                    <td class="stat-sub">{{ f.comment }}</td>
                  </tr>
                </tbody>
              </table>
              <div v-if="qualityDraft.report.risks?.length" class="stat-sub" style="color: var(--warning)">
                风险提示：{{ qualityDraft.report.risks.join('；') }}
              </div>
              <div v-if="qualityDraft.report.suggestions?.length" class="stat-sub" style="margin-top: 4px">
                建议：{{ qualityDraft.report.suggestions.join('；') }}
              </div>
              <div class="btn-group" style="margin-top: 10px">
                <button class="btn btn-primary" @click="applyQuality">确认入库</button>
                <button class="btn" @click="qualityDraft = null">放弃</button>
              </div>
            </div>

            <div class="stat-sub" style="margin-top: 8px">
              ③质检 = 平台实算几何指标（面数/减面率/碰撞凸包/包围盒，scene_import 产物）+ 预览截图同传 GLM 解读；入库走人工确认。
            </div>
          </div>
        </div>
        <div v-else class="panel">
          <div class="panel-title">场景详情</div>
          <div class="stat-sub" style="padding: 20px 0">点击左侧场景卡片查看详情与 3D 预览</div>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.scenes-layout {
  display: grid;
  grid-template-columns: 1.2fr 1fr;
  gap: 16px;
  align-items: start;
  margin-top: 14px;
}
/* 票105 修:栅格 item 放开 min-content 托底——退出全屏瞬间 canvas 仍持全屏 px 内联宽,
   min-width:auto 会把右列托底在全屏宽上,stage 永不缩回→ResizeObserver 死锁(画布永不缩回)。 */
.scenes-layout > div {
  min-width: 0;
}
.scene-cards {
  display: grid;
  grid-template-columns: repeat(auto-fill, minmax(200px, 1fr));
  gap: 12px;
}
.scene-card {
  text-align: left;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 12px 14px;
  cursor: pointer;
  color: var(--text-secondary);
}
.scene-card:hover {
  border-color: var(--accent-dim);
}
.scene-card.selected {
  border-color: var(--accent);
  box-shadow: inset 0 0 0 1px var(--accent);
}
.scene-card-name {
  color: var(--text-primary);
  font-size: 13px;
  font-weight: 600;
  margin-bottom: 4px;
}
.scene-card-meta {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
}
.wizard-steps {
  display: flex;
  gap: 8px;
  margin: 10px 0 12px;
}
.wizard-step {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: var(--text-secondary);
  border: 1px solid var(--border);
  padding: 5px 12px;
}
.wizard-step.active {
  color: var(--text-primary);
  border-color: var(--accent-dim);
}
.step-num {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
}
.wizard-step.active .step-num {
  color: var(--accent-text);
}
.wizard-option {
  display: flex;
  gap: 10px;
  border: 1px solid var(--border);
  padding: 10px 12px;
  margin-bottom: 8px;
  cursor: pointer;
}
.wizard-option.disabled {
  opacity: 0.55;
  cursor: not-allowed;
}
.wizard-option.selected {
  border-color: var(--accent-dim);
  background: rgba(61, 158, 142, 0.05);
}
.wizard-option-radio {
  width: 12px;
  height: 12px;
  border-radius: 50%;
  border: 1px solid var(--text-secondary);
  margin-top: 3px;
  flex: none;
}
.wizard-option.selected .wizard-option-radio {
  border-color: var(--accent);
  background: radial-gradient(circle, var(--accent) 0 40%, transparent 45%);
}
.wizard-option-title {
  font-size: 13px;
  color: var(--text-primary);
}
.wizard-option-desc {
  font-size: 12px;
  color: var(--text-secondary);
  margin-top: 3px;
  line-height: 1.7;
}
.preview-stage {
  position: relative;
  height: 320px;
  border: 1px solid var(--border);
  overflow: hidden;
  background: var(--bg-diagram);
}
/* 票97 追加:3D 舞台全屏 */
.preview-stage:fullscreen {
  width: 100vw;
  height: 100vh;
  background: var(--bg-fullscreen);
}
/* 【原型·票105】与监控页同款：CSS 后处理档 + 青绿网格暗角 */
.preview-stage.proto-filter :deep(canvas) {
  filter: saturate(0.45) brightness(0.5) contrast(1.18);
}
.proto-grid-overlay {
  position: absolute;
  inset: 0;
  z-index: 4;
  pointer-events: none;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.1) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.1) 1px, transparent 1px);
  background-size: 48px 48px;
}
.proto-grid-overlay::after {
  content: '';
  position: absolute;
  inset: 0;
  background: radial-gradient(circle at 50% 45%, transparent 32%, rgba(4, 7, 9, 0.6) 100%);
}
.preview-stage .stage-fs-btn {
  position: absolute;
  top: 12px;
  right: 12px;
  z-index: 7;
  padding: 1px 10px;
  font-size: 12px;
}
.preview-placeholder {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  z-index: 4;
  pointer-events: none;
}
.placeholder-text {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
}
.pane-tag {
  position: absolute;
  z-index: 5;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 1px;
  text-transform: uppercase;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 3px 8px;
  pointer-events: none;
}
/* 票84:观察点列表(舞台左上,pane-tag 下方;按钮可点,提示文字只读) */
.vp-list {
  position: absolute;
  left: 12px;
  top: 36px;
  z-index: 5;
  display: flex;
  flex-direction: column;
  align-items: flex-start;
  gap: 4px;
  pointer-events: none;
}
.vp-hint {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 2px 8px;
}

/* —— 票 183:口径注记块(形态移植自 DogReplayView 183 刀;右上全屏钮下方) —— */
.notes-panel {
  position: absolute;
  top: 44px;
  right: 12px;
  width: 252px;
  background: rgba(13, 15, 18, 0.72);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  z-index: 26;
}

.notes-head {
  display: flex;
  align-items: center;
  gap: 6px;
  width: 100%;
  background: transparent;
  border: none;
  color: var(--text-secondary);
  font-size: 12px;
  padding: 4px 8px;
  cursor: pointer;
  text-align: left;
}

.notes-fold {
  margin-left: auto;
  color: var(--text-muted);
}

.notes-body {
  margin: 0;
  padding: 2px 10px 6px 12px;
  list-style: none;
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.7;
}


/* 票189:卡片内 onboarding 预检钮(tag 复用样式,可点态) */
.tag-btn {
  cursor: pointer;
  user-select: none;
}
.tag-btn:hover {
  border-color: var(--accent-dim);
  color: var(--accent-text);
}
.tag-btn.busy {
  opacity: 0.6;
  cursor: wait;
}
</style>

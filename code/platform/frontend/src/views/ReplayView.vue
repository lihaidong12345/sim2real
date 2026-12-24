<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type SceneAssetDTO, type TaskDTO, type TelemetryReplay } from '@/api/client'
import Icon from '@/components/Icon.vue'
import PalantirFrame from '@/components/PalantirFrame.vue'
import MissionBriefing from '@/components/MissionBriefing.vue'
import PresentBar from '@/components/PresentBar.vue'
import { usePresentationStore } from '@/stores/presentation'
import { installShellDebug, protoShellRequested } from '@/three/protoShell'
import { useDroneScene, type DroneSceneMode } from '@/three/composables/useDroneScene'
import { sceneOptions, taskSceneOption, FLIGHT_TASK_KINDS } from '@/three/sceneOptions'
import {
  applyViewFeel,
  isSplatPresenting,
  MESH_VIEW_FEEL,
} from '@/three/scenes/replica'
import { useStageFullscreen } from '@/three/useStageFullscreen'
import { presentMode, wireVariant, type PresentMode } from '@/three/scenes/presentMode'
import { createClimbSuppress } from '@/three/climbSuppress'
import { createDefectDecalLayer, type DefectDecalLayer } from '@/three/defectDecals'
import { spawnOffsetFrom, withSpawnOffset, type SpawnOffset } from '@/three/telemetry'
import { makeCameraTween, relaxOrbitRange, viewpointFlyPose, type SceneViewpoint } from '@/three/sceneViewpoints'
import { heightLegendGradient } from '@/three/roofReference'
import { ElMessage } from 'element-plus'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const router = useRouter()
/* —— 【原型·票121】外壳 / 简报 / 演示模式（query 门控，生产零改动） —— */
const presentation = usePresentationStore()
const chromeOn = computed(() => presentation.chrome)
const presenting = computed(() => presentation.presenting)
const briefThumb = ref<string | null>(null)
const briefTask = computed(() => tasks.value.find((t) => t.id === selected.value) ?? null)
const replayReadout = computed(() => {
  const c = cur.value
  if (!c) return 'NO SAMPLE · 等待回放数据'
  return `E ${c.pos.e.toFixed(1)} · N ${c.pos.n.toFixed(1)} · U ${c.pos.u.toFixed(1)}m · ` +
    `${c.phase} · T+${curT.value.toFixed(1)}s`
})

function enterBriefing() {
  presentation.closeBriefing()
}
function skipBriefing() {
  presentation.skipBriefing()
}
function openBriefMonitor() {
  const id = selected.value
  const chrome = presentation.chrome
  presentation.closeBriefing()
  if (id) void router.push({ path: '/monitor', query: { task: id, ...(chrome ? { proto: 'chrome' } : {}) } })
}
function captureReplayStill(): string | null {
  const r = view.renderer.value
  const cam = view.camera.value
  const sc = mode.value === 'replica' ? replicaHandle.value?.scene : view.scene.value
  if (!r || !cam || !sc) return null
  r.render(sc, cam)
  return r.domElement.toDataURL('image/png')
}

const container = ref<HTMLElement | null>(null)
const mode = ref<DroneSceneMode>('corridor')
// 票97 追加:3D 舞台全屏
const { fsActive, toggleFs } = useStageFullscreen(container)
const { view, replicaOk, fps, follow, pushSample, resetTrails, selectReplica, replicaHandle, roofInfo } = useDroneScene(container, mode)
const roofLegendGradient = heightLegendGradient() // 票64:色标图例渐变(与 3D 色带同源)

const tasks = ref<TaskDTO[]>([])
const selected = ref('')
const replay = ref<TelemetryReplay | null>(null)
const idx = ref(0)
const playing = ref(false)
const speed = ref(2)
const loading = ref(false)

// —— 票67：本地系轨迹出生平移（m2b/m3 trace 原点=出生点；回放载荷带 spawn_enu=
// 拼接帧原点段的世界系 ENU）——样本进场景前加此平移，走廊/世界系载荷为 null 零补偿。
// 状态与平移实现在 three/telemetry.ts 单源（MonitorView 同款）。
let spawnOff: SpawnOffset = null
// —— 票68 续（2026-09-28 拍板）：交棒后的落地爬升段显示层抑制——机体保持上段末巡航点,
// 爬升收敛后 snap 到位并出「交棒·落地重生(爬升已省略)」标注;真值样本流不动(timeline 照走)。
const relaySuppress = createClimbSuppress()
const relayLabel = ref('')
let relayLabelTimer: number | undefined
function showRelayLabel(text: string) {
  relayLabel.value = text
  window.clearTimeout(relayLabelTimer)
  relayLabelTimer = window.setTimeout(() => (relayLabel.value = ''), 6000)
}
function pushSceneSample(pos: { e: number; n: number; u: number }, t: number,
                         segBreak?: boolean) {
  const sup = relaySuppress.feed({ t, pos, seg_break: segBreak })
  if (!sup.pass) return
  // snap=爬升完成点:按 seg_break 语义入(轨迹断线+机体 snap+航向重锚);
  // snapAfterGap=省略段虚线直连(snap 点与上段末点水平空隙实测可达 101m)
  pushSample(withSpawnOffset(pos, spawnOff), t, { segBreak: segBreak || sup.snap, snapAfterGap: sup.snap })
  if (sup.relay) {
    // 序号按样本数组数出(状态机计数会随重放累计,不可用):当前 idx 前 break 数-任务起始
    let n = 0
    const arr = replay.value?.samples ?? []
    for (let i = 0; i <= idx.value && i < arr.length; i++) if (arr[i].seg_break) n++
    showRelayLabel(`第 ${Math.max(n - 1, 1)} 次交棒·落地重生（爬升已省略）`)
  }
}

/* —— 票据 29/40：场景-任务级联。sceneFilter 为一级过滤（''=全部场景），任务确定后 3D 锁定归属场景。 —— */
const scenes = ref<SceneAssetDTO[]>([])
const sceneOpts = computed(() => sceneOptions(scenes.value))
const sceneFilter = ref('')

const boundOpt = computed(() => {
  const task = tasks.value.find((t) => t.id === selected.value) ?? null
  return taskSceneOption(task, sceneOpts.value)
})
const sceneLabel = computed(() => boundOpt.value?.name ?? '—')
// 票51:显式场景筛选优先于任务级联;3D 装载与角标按生效场景(纯 splat 新场景无任务也下拉即所见)
const activeOpt = computed(
  () => (sceneFilter.value ? sceneOpts.value.find((o) => o.name === sceneFilter.value) : null) ?? boundOpt.value,
)
const viewLabel = computed(() => activeOpt.value?.name ?? '—')

/** 场景落地：corridor 直切；replica 按 glb 换景（watch(mode) 重置轨迹）。 */
async function applyScene() {
  const opt = activeOpt.value
  if (!opt) return
  if (opt.renderer === 'corridor') {
    mode.value = 'corridor'
    return
  }
  if (!opt.glb && !opt.splat) return // 票51:纯 splat 场景无 glb 也可装载
  mode.value = 'replica'
  // 票64:roof 参照随场景携带(sceneOptions 从 meta.physics.obb 提取),useDroneScene 挂参考面+染色
  await selectReplica(opt.glb ?? '', opt.splat, opt.mesh, opt.roof ?? null, opt.groundZ ?? null, opt.ground ?? null) // 票131:视觉地基
  // 票95 刀1:贴花层随场景重建(实例绑定场景);开关保持,新场景自动重拉实例清单
  decalLayer?.dispose()
  decalLayer = createDefectDecalLayer(replicaHandle.value!.scene, opt.name)
  if (decalsOn.value) void decalLayer.show().catch(() => { decalsOn.value = false })
  splatHas.value = !!opt.splat
  meshHas.value = !!opt.glb
  // 票49：装载完成应用会话呈现模式（残留 splat 未就绪时补载）；票51/58:splat 默认档场景
  // （meshless 或 meta.mesh 声明,如 mill19）在 mesh 档自动进 splat,mesh 档按需手切
  const splatDefault = !opt.glb || opt.mesh?.present?.default === 'splat'
  // 票73:纯 mesh 场景(无 splat 资产)把全局残留的 'splat' 档收敛回 mesh——渲染端
  // replica 内部已按能力兜底,这里同步全局单例保呈现 chip 与实际渲染一致
  if (presentMode.value === 'splat' && !opt.splat) presentMode.value = 'mesh'
  if (opt.splat && (presentMode.value === 'splat' || (splatDefault && presentMode.value === 'mesh')))
    void setPresentMode('splat')
}

/* —— 票95 刀1：缺陷贴花开关（回放视图=三视图之一；真实缺陷长相）。按需加载,换景重建。 —— */
const decalsOn = ref(false)
let decalLayer: DefectDecalLayer | null = null
async function toggleDecals() {
  decalsOn.value = !decalsOn.value
  if (!decalLayer || !decalsOn.value) {
    decalLayer?.hide()
    return
  }
  try {
    const n = await decalLayer.show()
    if (n === 0) decalsOn.value = false
  } catch (e) {
    console.warn('[replay] 贴花层加载失败:', e)
    decalsOn.value = false
  }
}

/* —— 票49/58：呈现切换（mesh|splat|wireframe）。失败自动回退 mesh 并提示。 —— */
const splatHas = ref(false)
const meshHas = ref(false)
const splatReadyUi = ref(false)
/** 票58：wireframe 档变体名（meta.mesh.variants；无 mesh 信息时前端兜底序列）。 */
const wireVariantNames = computed(() => {
  const names = activeOpt.value?.mesh?.variants
  return names?.length ? names : ['variant_coarse', 'variant_mid', 'variant_fine']
})
const WIRE_LABELS = ['粗', '中', '细']

async function setPresentMode(m: PresentMode) {
  presentMode.value = m
  if (m === 'mesh') {
    // 票58:mesh 档手感(outdoor 场景 bbox 派生,室内常量 60m 帽会把相机拽进楼里);不打扰视野位
    if (replicaHandle.value && view.camera.value && view.controls.value)
      applyViewFeel(view.camera.value, view.controls.value, replicaHandle.value.meshViewFeel)
    return
  }
  if (!replicaHandle.value) return
  // 票58：splat/线框档都依赖 splat 就绪（线框=网格三角线叠 splat），失败回退 mesh
  if ((m === 'splat' || m === 'wireframe') && !replicaHandle.value.splatReady) {
    const ok = await replicaHandle.value.loadSplat()
    splatReadyUi.value = ok
    if (!ok) {
      presentMode.value = 'mesh'
      ElMessage.warning('splat 呈现加载失败，已回退 mesh')
    }
  } else {
    splatReadyUi.value = true
  }
  // 票49/58 相机配方：进入 splat 切楼心 eye-level 预设+照片感手感；线框保留视野只切手感；
  // 跟随自动关闭（每帧拽回机体旁覆盖楼心取景，与监控同口径）
  if (m === 'splat' || m === 'wireframe') follow.value = false
  const handle = replicaHandle.value
  if (handle && (presentMode.value === 'splat' || presentMode.value === 'wireframe')) {
    applyViewFeel(view.camera.value!, view.controls.value!, isSplatPresenting(handle) ? handle.viewFeel : MESH_VIEW_FEEL)
    // 票58:线框检查档放宽近距(同监控;50m 视距判据可达)
    if (view.controls.value && presentMode.value === 'wireframe') view.controls.value.minDistance = Math.min(view.controls.value.minDistance, 30)
  }
  const preset = replicaHandle.value?.splatViewPreset
  const cam = view.camera.value
  const ctl = view.controls.value
  if (presentMode.value === 'splat' && preset && cam && ctl) {
    ctl.target.copy(preset.target)
    cam.position.copy(preset.position)
  }
}

/** 票58：三档循环 splat→mesh→线框（只提供场景支持的档：splat 需 splat 资产，线框需 glb）。 */
function togglePresent() {
  const order: PresentMode[] = ['splat', 'mesh']
  if (meshHas.value) order.push('wireframe')
  const next = order[(order.indexOf(presentMode.value) + 1) % order.length] ?? 'splat'
  void setPresentMode(next)
}

/** 票58：wireframe 档粗/中/细变体切换（重应用可见性即可，无需重载）。 */
function onWireVariant(i: number) {
  wireVariant.value = i
  replicaHandle.value?.setPresent(presentMode.value)
}

/** 票84：观察点跳转视角（场景包 meta.viewpoints,隧道内段检查）——orbit target 移到视点,
 *  机位沿当前视线方位保留;跟随机体自动关闭(每帧拽回会覆盖视点取景,与监控同口径)。 */
const tweenCamera = makeCameraTween(view)
function flyToViewpoint(v: SceneViewpoint) {
  const rep = replicaHandle.value
  const cam = view.camera.value
  const ctl = view.controls.value
  if (!rep || !cam || !ctl) return
  follow.value = false
  const dist = Math.min(30, Math.max(5, cam.position.distanceTo(ctl.target)))
  const pose = viewpointFlyPose(v, rep.modelMatrix, cam.position, ctl.target, dist)
  relaxOrbitRange(ctl, pose) // 原位自转 pivot≈机位:放宽 min/max 距离界(防弹回/拉回)
  tweenCamera(pose.target, pose.position)
}

/** 场景过滤（票据 40 级联一级）：过滤任务列表并自动选中该场景下最新任务。 */
async function onSceneFilter(name: string) {
  sceneFilter.value = name
  const first = visibleTasks.value[0]
  if (first) {
    if (first.id !== selected.value) await onSelect(first.id)
    return
  }
  // 票51:该场景无已完成任务——清任务态停回放,装载所选场景本身(同监控「下拉即所见」)
  selected.value = ''
  stopTimer()
  replay.value = null
  idx.value = 0
  resetTrails()
  await applyScene()
}

let timer: number | undefined

const doneTasks = computed(() =>
  // 票据 40：只列有 ENU 飞行遥测的链路（m4/scene_import 无轨迹，选中只见场景不见轨迹）。
  // 日期制(2026-10-04)：failed 纳入——停滞/failsafe 提前收尾的任务证据已回拷、trace 完整
  // （t62-demo 实飞失败实勘：replay API 200 全程样本），用户最需要回看的就是失败飞行；
  // 无 trace 的 failed 由 getTelemetry 404 走 ui.push 报错，不再静默不可见。
  tasks.value.filter(
    (t) => (t.status === 'done' || t.status === 'failed') && (FLIGHT_TASK_KINDS as readonly string[]).includes(t.kind),
  ),
)
/** 级联过滤后的可见任务（''=全部场景）。 */
const visibleTasks = computed(() =>
  doneTasks.value.filter((t) => !sceneFilter.value || taskSceneOption(t, sceneOpts.value)?.name === sceneFilter.value),
)
const taskLabel = (t: TaskDTO) =>
  `${t.name}（${t.kind}${t.status === 'failed' ? ' · 失败' : ''} · ${(t.finished_at ?? t.created_at ?? '').slice(0, 16).replace('T', ' ')}）`

const total = computed(() => replay.value?.samples.length ?? 0)
const cur = computed(() => replay.value?.samples[idx.value] ?? null)
const durationS = computed(() => {
  const s = replay.value?.samples
  if (!s || s.length < 2) return 0
  return s[s.length - 1].t - s[0].t
})
const curT = computed(() => {
  const s = replay.value?.samples
  if (!s || !s.length) return 0
  return cur.value ? cur.value.t - s[0].t : 0
})

/* 演示模式控制条：任务/场景/播放/跟随。进入演示只切布局，回放 idx 与计时器不重建。 */
watch(
  [() => briefTask.value?.name, viewLabel, playing, follow, total],
  () => {
    presentation.setPresentBar({
      task: briefTask.value?.name ?? '',
      scene: viewLabel.value,
      playing: playing.value,
      hasPlayback: total.value > 0,
      follow: follow.value,
      hasFollow: true,
    })
  },
  { immediate: true },
)

function stopTimer() {
  if (timer) {
    window.clearInterval(timer)
    timer = undefined
  }
  playing.value = false
}

function tick() {
  if (!replay.value) return
  if (idx.value >= total.value - 1) {
    stopTimer()
    idx.value = total.value - 1
    return
  }
  idx.value += 1
  const s = replay.value.samples[idx.value]
  pushSceneSample(s.pos, s.t, s.seg_break)
}

function play() {
  if (!replay.value || !total.value) return
  // 票 220：播完再按播放=从头重播，走与拖回第 0 个样本相同的任务起始路径（机体 snap 回出生点、
  // 轨迹断线）；原先只把序号置 0 不重推首样本，轨迹上会多一条终点连回出生点的直线
  if (idx.value >= total.value - 1) scrub(0)
  stopTimer()
  playing.value = true
  timer = window.setInterval(tick, Math.max(8, 40 / speed.value))
}

function pause() {
  stopTimer()
}

function scrub(i: number) {
  idx.value = i
  // 票68 续:scrub 跳段后解除抑制态,逐样本直显直到下一交棒。
  // 票 220:拖回第 0 个样本=回到任务起始,须整体清场让首个 seg_break 重新按「起飞段」认——
  // invalidate 保留任务起始标志,会把它误判成交棒,此后样本被吞到 60s 失效保护才放行
  if (i === 0) relaySuppress.reset()
  else relaySuppress.invalidate()
  const s = replay.value?.samples[i]
  if (s) pushSceneSample(s.pos, s.t, s.seg_break)
}

function onSpeedChange(v: number) {
  speed.value = v
  if (playing.value) play()
}

async function onSelect(taskId: string) {
  selected.value = taskId
  stopTimer()
  replay.value = null
  spawnOff = null // 票67：换任务清出生平移，待新载荷重设
  idx.value = 0
  resetTrails()
  relaySuppress.reset() // 票68 续：抑制态随任务清场
  await applyScene() // 票据 29：场景跟随任务（手动覆盖时按覆盖项）
  loading.value = true
  try {
    replay.value = await api.getTelemetry(taskId)
    spawnOff = spawnOffsetFrom(replay.value.spawn_enu) // 票67：整轨出生平移随载荷切换
    if (replay.value.samples.length) {
      const first = replay.value.samples[0]
      pushSceneSample(first.pos, first.t, first.seg_break)
      play()
    } else {
      ui.push('err', '该任务没有可回放的遥测样本')
    }
  } catch (e) {
    ui.push('err', `回放数据加载失败：${(e as Error).message}`)
  } finally {
    loading.value = false
  }
}

watch(mode, () => {
  resetTrails()
  relaySuppress.invalidate() // 票68 续：换景清抑制态（轨迹已清场，持续抑制会丢段）
})

onMounted(async () => {
  // SPA 内从任务中心/监控进入时，query 才是简报/外壳的唯一真源
  presentation.syncFromQuery()
  const all = await api.listTasks(200).catch(() => [])
  // 日期制(2026-10-04)：failed 与 done 同列（有 trace 即可回放，见 doneTasks 注释）
  tasks.value = all.filter((t) => t.status === 'done' || t.status === 'failed')
  scenes.value = await api.listSceneAssets().catch(() => [])
  // ?task=<id> 直达（任务中心「查看回放」/监控简报次按钮）
  const wanted = new URLSearchParams(window.location.search).get('task')
  const target = wanted ? visibleTasks.value.find((t) => t.id === wanted) : null
  const first = target ?? visibleTasks.value[0]

  if (import.meta.env.DEV || protoShellRequested()) {
    installShellDebug(
      () => ({ scene: mode.value === 'replica' ? replicaHandle.value?.scene : view.scene.value, renderer: view.renderer.value }),
      () => ({ present: presentation.presenting, chrome: presentation.chrome, briefOpen: presentation.briefOpen }),
    )
  }
  // 简报先盖上，回放/场景在背后加载（overlay 不是路由门）
  if (first) selected.value = first.id
  if (presentation.requestBriefing()) {
    for (const ms of [2500, 5000, 8000]) {
      window.setTimeout(() => {
        if (presentation.briefOpen) briefThumb.value = captureReplayStill()
      }, ms)
    }
  }
  if (first) await onSelect(first.id)
})

onBeforeUnmount(stopTimer)
</script>

<template>
  <div>
    <div v-if="!presenting" class="view-head">
      <h1>仿真回放</h1>
      <span class="view-sub">M3′ · 已完成任务轨迹回放（trace 全量抽稀 → 时间轴/倍速播放）· 3D 场景跟随任务（票据 29）</span>
      <button class="btn" style="margin-left: auto" @click="$router.push('/drone-teleop')">手柄遥操作（无人机）</button>
    </div>

    <div v-if="!presenting" class="status-bar" style="margin-bottom: 14px; justify-content: flex-start; gap: 20px; flex-wrap: wrap">
      <div class="status-item">
        <button
          class="btn"
          :class="decalsOn ? 'btn-primary' : ''"
          style="padding: 2px 10px"
          data-test="decals-toggle"
          title="票95：合成缺陷贴花（meta.defects 实例,与 YOLO 训练渲染同口径纹理）"
          @click="toggleDecals"
        >
          缺陷贴花：{{ decalsOn ? '开' : '关' }}
        </button>
      </div>
      <div class="status-item">
        <span class="label">已完成任务</span>
        <select class="form-input" style="width: 460px" aria-label="任务" :value="selected" @change="onSelect(($event.target as HTMLSelectElement).value)">
          <option value="" disabled>选择任务…</option>
          <option v-for="t in visibleTasks" :key="t.id" :value="t.id">{{ taskLabel(t) }}</option>
        </select>
      </div>
      <div class="status-item">
        <span class="label">机体</span><span class="val">x500（真模型 · 轨迹航向/爬升俯仰推算）</span>
      </div>
      <div class="status-item">
        <button class="btn" :class="follow ? 'btn-primary' : ''" style="padding: 2px 10px" @click="follow = !follow">
          跟随机体：{{ follow ? '开' : '关' }}
        </button>
      </div>
      <div class="status-item">
        <span class="label">场景</span>
        <select class="form-input" style="width: 230px" aria-label="场景过滤" :value="sceneFilter" @change="onSceneFilter(($event.target as HTMLSelectElement).value)">
          <option value="">全部场景（过滤任务）</option>
          <option v-for="o in sceneOpts" :key="o.name" :value="o.name">{{ o.name }}{{ o.renderer === 'replica' ? ' · 实景' : '' }}</option>
        </select>
        <button
          v-if="splatHas || meshHas"
          class="btn"
          :class="presentMode !== 'mesh' ? 'btn-primary' : ''"
          style="padding: 2px 10px"
          :disabled="mode !== 'replica'"
          title="splat=3DGS 照片级呈现（票49）；mesh=Poisson 网格（票58）；线框=网格三角线叠 splat（collider-forge 风格，票58）"
          @click="togglePresent"
        >
          呈现：{{ presentMode === 'wireframe' ? '线框' : presentMode }}{{ (presentMode === 'splat' || presentMode === 'wireframe') && !splatReadyUi ? '（加载中…）' : '' }}
        </button>
        <template v-if="presentMode === 'wireframe' && meshHas">
          <div class="seg-switch" style="margin-left: 8px">
            <button
              v-for="(nm, i) in wireVariantNames.slice(0, 3)"
              :key="nm"
              :class="{ active: wireVariant === i }"
              :title="nm"
              @click="onWireVariant(i)"
            >{{ WIRE_LABELS[i] ?? nm }}</button>
          </div>
        </template>
        <span class="val">任务场景：{{ sceneLabel }}</span>
        <template v-if="mode === 'replica' && activeOpt?.viewpoints?.length">
          <span class="label">观察点</span>
          <button
            v-for="(v, i) in activeOpt.viewpoints"
            :key="v.name + i"
            class="vp-btn"
            :title="v.note ? `${v.name} · ${v.note}` : v.name"
            @click="flyToViewpoint(v)"
          ><span class="num">{{ i + 1 }}</span>{{ v.name }}</button>
        </template>
        <span v-if="mode === 'replica' && replicaOk === false" class="tag warn">glb 加载失败</span>
      </div>
      <div class="status-item"><span class="label">样本</span><span class="val">{{ total ? `${idx + 1}/${total}` : '—' }}</span></div>
      <div class="status-item"><span class="label">FPS</span><span class="val">{{ fps }}</span></div>
    </div>

    <div ref="container" class="panel stage" :class="{ 'stage-present': presenting }">
      <!-- 【原型·票121】原色场景 + Palantir 外壳（四角框线/刻度/HUD，不加 filter） -->
      <PalantirFrame
        :active="chromeOn"
        label="REPLAY // SCENE ORIGINAL COLOR"
        :readout="replayReadout"
        readout-position="top"
        :readout-top-offset="42"
        live
      />
      <!-- 票97 追加:3D 舞台全屏 -->
      <button
        class="btn stage-fs-btn"
        data-test="stage-fullscreen"
        :title="fsActive ? '退出全屏(Esc)' : '3D 窗口全屏'"
        @click="toggleFs"
      >{{ fsActive ? '退出全屏' : '全屏' }}</button>
      <div class="pane-tag" style="left: 12px; top: 12px">3D 回放 · {{ viewLabel }}</div>
      <div v-if="relayLabel" class="relay-chip"><Icon name="swap" class="inline" />{{ relayLabel }}</div>
      <!-- 票64:高度色标图例(roof 场景激活时;0..2×roof 与 3D 色带同源,刻度顶=最高) -->
      <div v-if="roofInfo" class="roof-legend" :title="`轨迹按高度染色：0→${(roofInfo.roofM * 2).toFixed(0)} m（屋顶包络 ${roofInfo.roofM.toFixed(1)} m = 黄红分界）`">
        <div class="roof-legend-bar" :style="{ background: roofLegendGradient }"></div>
        <div class="roof-legend-ticks">
          <span>{{ (roofInfo.roofM * 2).toFixed(0) }}</span>
          <span>{{ roofInfo.roofM.toFixed(0) }}(顶)</span>
          <span>0</span>
        </div>
      </div>
      <div class="overlay-hint">轨道相机：拖拽旋转 / 滚轮前进·后退 · 青绿轨迹 = 历史航迹 · 交棒爬升段已省略（落地重生为既定接力形态）</div>
    </div>

    <!-- 播放器控制条 -->
    <div v-if="!presenting" class="panel player">
      <div class="player-row">
        <button class="btn btn-primary" style="padding: 4px 16px" :disabled="!total" @click="playing ? pause() : play()">
          {{ playing ? '暂停' : '播放' }}
        </button>
        <div class="seg-switch">
          <button v-for="s in [0.5, 1, 2, 4]" :key="s" :class="{ active: speed === s }" @click="onSpeedChange(s)">{{ s }}x</button>
        </div>
        <input
          class="timeline"
          type="range"
          min="0"
          :max="Math.max(total - 1, 0)"
          :value="idx"
          :disabled="!total"
          @input="scrub(Number(($event.target as HTMLInputElement).value))"
        />
        <span class="mono time-label">T+{{ curT.toFixed(1) }}s / {{ durationS.toFixed(1) }}s</span>
      </div>
      <div v-if="cur" class="status-bar" style="justify-content: flex-start; gap: 18px; margin-top: 8px">
        <div class="status-item"><span class="label">相位</span><span class="val">{{ cur.phase }}</span></div>
        <div class="status-item"><span class="label">ENU 东</span><span class="val">{{ cur.pos.e.toFixed(1) }} m</span></div>
        <div class="status-item"><span class="label">ENU 北</span><span class="val">{{ cur.pos.n.toFixed(1) }} m</span></div>
        <div class="status-item">
          <span class="label">相对高度</span>
          <span
            class="val"
            :style="roofInfo && cur.pos.u > roofInfo.roofM ? 'color: var(--status-error); font-weight: 600' : ''"
          >{{ cur.pos.u.toFixed(1) }} m</span>
          <span v-if="roofInfo" class="label" style="color: var(--text-secondary)">
            / 屋顶 {{ roofInfo.roofM.toFixed(1) }} m{{ cur.pos.u > roofInfo.roofM ? ' · 已越顶' : '' }}
          </span>
        </div>
        <div v-if="loading" class="status-item"><span class="val">加载中…</span></div>
      </div>
    </div>

    <!-- 【原型·票121】演示模式浮层控制条（播放/暂停、跟随、全屏、退出；不重建回放状态） -->
    <PresentBar
      v-if="presenting"
      :task="presentation.present.task"
      :scene="presentation.present.scene"
      :playing="presentation.present.playing"
      :has-playback="presentation.present.hasPlayback"
      :follow="presentation.present.follow"
      :has-follow="presentation.present.hasFollow"
      :fullscreen="fsActive"
      @toggle-play="playing ? pause() : play()"
      @toggle-follow="follow = !follow"
      @toggle-fullscreen="toggleFs"
      @exit="presentation.exitPresentation()"
    />

    <!-- 【原型·票121】任务简报 overlay（目标页已在背后加载） -->
    <MissionBriefing
      :open="presentation.briefOpen"
      :task="briefTask"
      :scene="viewLabel"
      :thumbnail="briefThumb"
      mode="replay"
      @enter="enterBriefing"
      @skip="skipBriefing"
      @open-monitor="openBriefMonitor"
      @open-replay="enterBriefing"
    />
  </div>
</template>

<style scoped>
.stage {
  padding: 0;
  height: 560px;
  position: relative;
  overflow: hidden;
}
/* 【原型·票121】演示模式：stage 铺满应用内视口 */
.stage.stage-present {
  height: 100dvh;
  border: 0;
}
/* 票97 追加:3D 舞台全屏 */
.stage:fullscreen {
  width: 100vw;
  height: 100vh;
  background: var(--bg-fullscreen);
}
.stage-fs-btn {
  position: absolute;
  top: 12px;
  right: 12px;
  z-index: 7;
  padding: 2px 10px;
  font-size: 12px;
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
/* 票68 续：接力交棒标注 chip（显示层爬升省略提示，6s 自动消退） */
.relay-chip {
  position: absolute;
  left: 50%;
  top: 16px;
  transform: translateX(-50%);
  z-index: 6;
  font-size: 12px;
  color: var(--relay);
  background: rgba(34, 211, 238, 0.08);
  border: 1px solid rgba(34, 211, 238, 0.45);
  padding: 4px 12px;
  pointer-events: none;
}
/* 票64:高度色标图例(左下角,轨迹染色激活时显示) */
.roof-legend {
  position: absolute;
  left: 12px;
  bottom: 40px;
  z-index: 5;
  display: flex;
  gap: 6px;
  pointer-events: none;
}
.roof-legend-bar {
  width: 10px;
  height: 96px;
  border: 1px solid var(--border);
  border-radius: 2px;
}
.roof-legend-ticks {
  display: flex;
  flex-direction: column;
  justify-content: space-between;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  text-shadow: 0 1px 2px rgba(0, 0, 0, 0.6);
}
.overlay-hint {
  position: absolute;
  bottom: 10px;
  left: 14px;
  font-size: 12px;
  font-family: var(--mono);
  color: var(--text-secondary);
  z-index: 5;
  pointer-events: none;
}
.player {
  margin-top: 12px;
  padding: 12px 16px;
}
.player-row {
  display: flex;
  align-items: center;
  gap: 14px;
}
.timeline {
  flex: 1;
  accent-color: var(--accent);
}
.time-label {
  font-size: 12px;
  color: var(--text-secondary);
  white-space: nowrap;
}
</style>

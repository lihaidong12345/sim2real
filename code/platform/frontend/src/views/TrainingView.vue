<script setup lang="ts">
import { computed, onMounted, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type DeviceDTO, type SceneAssetDTO, type WaypointFileDTO } from '@/api/client'
import { useScenePreview, type PreviewMode } from '@/three/composables/useScenePreview'
import { palantirDarken, palantirExposure, proto3dMode, shouldDarken } from '@/three/proto3d'
import { installShellDebug, protoShellRequested } from '@/three/protoShell'
import { defaultReplicaOption, sceneOptions, type SceneOption } from '@/three/sceneOptions'
import PalantirFrame from '@/components/PalantirFrame.vue'
import { missionBriefingQuery, usePresentationStore } from '@/stores/presentation'
import { useUiStore } from '@/stores/ui'

const router = useRouter()
const ui = useUiStore()
/* —— 【原型·票121】原色场景 + Palantir 外壳（?proto=chrome） —— */
const presentation = usePresentationStore()
const chromeOn = computed(() => presentation.chrome)
const trainingReadout = computed(() => `${previewSceneName.value || '走廊'} · FPS ${fps.value}`)

/* —— 3D 预览（票据 14 静态场景组件 + 票据 29 场景下拉驱动：全部 ready 场景可选）—— */
const previewEl = ref<HTMLElement | null>(null)
const previewMode = ref<PreviewMode>('corridor')
/* 【原型·票105】3D 预览暗色化：?proto3d=scene|filter（与监控页同参数） */
const proto = proto3dMode()
const protoDark = proto === 'scene' || proto === 'full'
const protoFilter = proto === 'filter'
const { replicaOk, fps, selectReplica, view, getActiveScene } = useScenePreview(previewEl, previewMode)

/* —— 场景资产（/api/scene-assets，真数据）—— */
const scenes = ref<SceneAssetDTO[]>([])
const readyScenes = computed(() => scenes.value.filter((s) => s.status === 'ready'))
const sceneOpts = computed(() => sceneOptions(scenes.value))
const previewSceneName = ref('')

const previewScene = computed(() => {
  const opt = sceneOpts.value.find((o) => o.name === previewSceneName.value)
  if (!opt) return '电力走廊（程序化 · M2a/M2b/M4F 训练场景）'
  const desc =
    opt.renderer === 'corridor'
      ? '程序化 · M2a/M2b/M4F 训练场景'
      : opt.source === 'reconstructed'
        ? '平台重建 · CoACD 碰撞'
        : '实景'
  return `${opt.name}（${desc}）`
})

async function applyPreviewOption(opt: SceneOption) {
  if (opt.renderer === 'corridor') {
    previewMode.value = 'corridor'
  } else if (opt.glb || opt.splat) {
    // 票56:守卫补 opt.splat——纯 splat 场景(glb=null)此前直接跳过,预览停在旧场景
    previewMode.value = 'replica'
    await selectReplica(opt.glb ?? '', opt.splat, opt.mesh, opt.groundZ ?? null, opt.ground ?? null) // 票76续:地面基准声明透传 // 票49;票51:glb 可空;票58:mesh 透传 // 票131:视觉地基
  }
}

/** 预览场景下拉（票据 29）：飞行链路选中重建实景反向联动执行场景（m3=任务场景，m2a/m2b/m4f=执行场景）。 */
async function pickPreview(name: string) {
  const opt = sceneOpts.value.find((o) => o.name === name)
  if (!opt) return
  previewSceneName.value = name
  await applyPreviewOption(opt)
  if (opt.renderer === 'replica' && opt.source === 'reconstructed' && kind.value === 'm3') {
    p.value.scene = opt.name
  } else if (opt.renderer === 'replica' && (kind.value === 'm2a' || kind.value === 'm2b' || kind.value === 'm4f')) {
    p.value.scene = opt.name
  }
}

/* —— 航线（m2b 参数，真数据）—— */
const waypointFiles = ref<WaypointFileDTO[]>([])
/* —— 票据 43 帧一致性（防误飞）：M2b 航线坐标系声明必须等于执行场景 —— */
const CORRIDOR_SCENE = '电力走廊（程序化）'
const wpScene = computed(() => waypointFiles.value.find((w) => w.name === p.value.waypoints)?.scene ?? null)
const wpSceneName = computed(() => wpScene.value ?? CORRIDOR_SCENE)
const execSceneName = computed(() => p.value.scene || CORRIDOR_SCENE)
const wpMismatch = computed(() => kind.value === 'm2b' && wpSceneName.value !== execSceneName.value)

/* —— 链路定义（runners 与后端注册一一对应）—— */
type Kind = 'm2a' | 'm2b' | 'm3' | 'm4f' | 'm4' | 'yolo_finetune'
interface ChainDef {
  /** 按钮显示名(票105:按训练类型命名,不带阶段代号) */
  label: string
  /** 任务默认名前缀(阶段代号,如 M2a——与 label 分离,改按钮名不动任务命名习惯) */
  prefix: string
  cat: 'drone' | 'dog'
  tokens: string[]
  desc: string
}
const CHAINS: Record<Kind, ChainDef> = {
  m2a: {
    label: '航线闭环优化',
    prefix: 'M2a',
    cat: 'drone',
    tokens: ['gz-14540'],
    desc: 'N 轮「航线优化 → SITL 下发执行 → 轨迹回流 → 指标 → 参数修正」；走廊=塔巡检候选搜索（v1），场景=环航策略档位搜索（票43）',
  },
  m2b: {
    label: '避障强化',
    prefix: 'M2b',
    cat: 'drone',
    tokens: ['gz-14540'],
    desc: 'ego-planner 避障 + PX4 SITL 闭环，指定航线执行；走廊=平台修正链路（票42），场景=世界参数化泛化（票43）',
  },
  m3: {
    label: 'Real2Sim 环飞',
    prefix: 'M3',
    cat: 'drone',
    tokens: ['gz-14540'],
    desc: '重建/Replica 场景 → Gazebo(dartsim+CoACD 碰撞) → x500 OFFBOARD 环飞 + gz 真值评估（票据 21）',
  },
  m4f: {
    label: '故障注入',
    prefix: 'M4F',
    cat: 'drone',
    tokens: ['gz-14540'],
    desc: 'GPS/电机失效注入飞行 → ulog/trace 回收 → 指标；走廊=空世界方形航线（v1 基线），场景=场景世界环航航线（票43）',
  },
  m4: {
    label: '机器狗训练',
    prefix: 'M4',
    cat: 'dog',
    tokens: ['gpu'],
    desc: 'MuJoCo + PPO：default=v1 步态训练闭环 / velocity=速度跟踪指令化（票据22，B2/Go2 双机器人）',
  },
  yolo_finetune: {
    label: '缺陷分割微调',
    prefix: 'YOLO',
    cat: 'drone',
    tokens: ['gpu'],
    desc: 'YOLO11-seg 在合成缺陷渲染数据集上微调（票90 刀2：defect_render 生成 → YOLO seg 格式），产出 best.pt 供检出报告',
  },
}

/* 票35：链路组按顶栏品类过滤（无人机=m2a/m2b/m3/m4f，机器狗=m4） */
watch(() => ui.category, (c) => {
  if (CHAINS[kind.value].cat !== c) selectKind(DEFAULT_KIND[c]) // 过滤+自动选中（切票拍板）
})
const chainsToShow = computed(() => (Object.entries(CHAINS) as [Kind, ChainDef][]).filter(([, d]) => d.cat === ui.category))
const DEFAULT_KIND: Record<'dog' | 'drone', Kind> = { dog: 'm4', drone: 'm2a' }

const trainMode = ref<'rl' | 'wm'>('rl')
const kind = ref<Kind>('m2a')
const name = ref('')
const submitting = ref(false)
const lastTaskId = ref('')

/* —— 执行设备（票据 30）：按品类自动分配空闲机器人设备，可改选指定 —— */
const devices = ref<DeviceDTO[]>([])
const robotPool = computed(() =>
  devices.value.filter((d) => d.type === 'robot' && d.kind === (CHAINS[kind.value].cat === 'dog' ? 'quadruped' : 'drone')),
)

/* 每链路参数 */
const p = ref({
  iterations: 1,
  waypoints: '',
  duration_s: 240,
  no_depth: false,
  one_way: false,
  steps: 400_000,
  workers: 8,
  skip_train: false,
  case: 'gps' as 'gps' | 'motor' | 'all',
  scene: '',
  profile: 'default' as 'default' | 'velocity',
  robot: 'b2' as 'b2' | 'go2',
  device: '',
  epochs: 40,
  dataset: 'code/yolo/datasets/defects_v1',
  // 票 111：velocity 训练配置面（默认值/区间与后端 m4_platform/train_cfg.py 单一权威对齐）
  seed: 0,
  learning_rate: 0.0003,
  terrain: { flat: 1.2, ramp: 1.0, stairs: 1.2, rough: 1.2, mixed: 0.6, narrow: 0.8 } as Record<string, number>,
  reward: { w_track_lin: 1.0, w_track_ang: 0.5, w_upright: 0.3, w_slip: 0.05, w_torque: 0.002, tracking_sigma2: 0.25 } as Record<string, number>,
  dr: {
    friction: { on: true, lo: 0.5, hi: 1.25 },
    mass: { on: true, lo: 0.95, hi: 1.05 },
    pd: { on: true, lo: 0.9, hi: 1.1 },
    torque: { on: true, lo: 0.85, hi: 1.0 },
  } as Record<'friction' | 'mass' | 'pd' | 'torque', { on: boolean; lo: number; hi: number }>,
})

/* —— 票 111：velocity 训练配置面常量（越界区间与 train_cfg.py REWARD_LIMITS/DR_LIMITS 一致）—— */
const TERRAIN_KINDS = ['flat', 'ramp', 'stairs', 'rough', 'mixed', 'narrow'] as const
const TERRAIN_PRESETS: Record<string, Record<string, number>> = {
  均衡: { flat: 1.2, ramp: 1.0, stairs: 1.2, rough: 1.2, mixed: 0.6, narrow: 0.8 },
  台阶强化: { flat: 0.8, ramp: 1.0, stairs: 2.4, rough: 1.2, mixed: 0.6, narrow: 0.8 },
  窄梁强化: { flat: 0.8, ramp: 0.8, stairs: 0.8, rough: 1.0, mixed: 0.6, narrow: 2.4 },
  纯平地基线: { flat: 1.0 },
}
const TERRAIN_PRESET_NAMES = Object.keys(TERRAIN_PRESETS)
const REWARD_FIELDS = [
  { key: 'w_track_lin', label: '线速度跟踪', min: 0, max: 5, step: 0.1 },
  { key: 'w_track_ang', label: '角速度跟踪', min: 0, max: 5, step: 0.1 },
  { key: 'w_upright', label: '姿态直立', min: 0, max: 5, step: 0.05 },
  { key: 'w_slip', label: '打滑惩罚', min: 0, max: 1, step: 0.01 },
  { key: 'w_torque', label: '力矩惩罚', min: 0, max: 0.1, step: 0.001 },
  { key: 'tracking_sigma2', label: '跟踪σ²', min: 0.01, max: 4, step: 0.05 },
] as const
const REWARD_DEFAULTS: Record<string, number> = {
  w_track_lin: 1.0, w_track_ang: 0.5, w_upright: 0.3, w_slip: 0.05, w_torque: 0.002, tracking_sigma2: 0.25,
}
const DR_GROUPS = [
  { key: 'friction', label: '摩擦系数', min: 0.05, max: 2.5, step: 0.05, def: [0.5, 1.25] },
  { key: 'mass', label: '质量扰动', min: 0.8, max: 1.2, step: 0.01, def: [0.95, 1.05] },
  { key: 'pd', label: 'PD 增益', min: 0.7, max: 1.3, step: 0.05, def: [0.9, 1.1] },
  { key: 'torque', label: '力矩强度', min: 0.5, max: 1.0, step: 0.01, def: [0.85, 1.0] },
] as const

const terrainPreset = computed(() => {
  for (const [preset, probs] of Object.entries(TERRAIN_PRESETS)) {
    const keys = Object.keys(probs)
    if (keys.length === TERRAIN_KINDS.filter((k) => (p.value.terrain[k] ?? 0) > 0).length
        && keys.every((k) => p.value.terrain[k] === probs[k])) return preset
  }
  return 'custom'
})
function applyTerrainPreset(preset: string) {
  if (preset === 'custom' || !TERRAIN_PRESETS[preset]) return
  // 预设未含的地形类归 0（不出现），保证 6 格输入与预设语义一致
  const next: Record<string, number> = {}
  for (const k of TERRAIN_KINDS) next[k] = TERRAIN_PRESETS[preset][k] ?? 0
  p.value.terrain = next
}
function restoreReward() {
  p.value.reward = { ...REWARD_DEFAULTS }
}
function restoreDr() {
  for (const g of DR_GROUPS) p.value.dr[g.key] = { on: true, lo: g.def[0], hi: g.def[1] }
}
function drAllOff() {
  for (const g of DR_GROUPS) p.value.dr[g.key].on = false
}
/* 提交载荷：地形 0 概率类剔除（后端语义 0 非法，等价删类）；DR 关组传 null */
function terrainPayload(): Record<string, number> {
  const out: Record<string, number> = {}
  for (const k of TERRAIN_KINDS) if ((p.value.terrain[k] ?? 0) > 0) out[k] = p.value.terrain[k]
  return out
}
function drPayload(): Record<string, [number, number] | null> {
  const out: Record<string, [number, number] | null> = {}
  for (const g of DR_GROUPS) {
    const d = p.value.dr[g.key]
    out[g.key] = d.on ? [d.lo, d.hi] : null
  }
  return out
}
/* 提交前镜像校验（权威在后端 train_cfg.py，此处提前拦截给出可读提示） */
function cfgValidationError(): string | null {
  if (kind.value !== 'm4' || p.value.profile !== 'velocity') return null
  if (!(Number.isInteger(p.value.seed) && p.value.seed >= 0)) return 'seed 须为非负整数'
  if (!(p.value.learning_rate >= 1e-5 && p.value.learning_rate <= 1e-2)) return '学习率须在 1e-5 ~ 1e-2'
  if (!TERRAIN_KINDS.some((k) => (p.value.terrain[k] ?? 0) > 0)) return '地形分布至少保留一类（概率 > 0）'
  for (const k of TERRAIN_KINDS) {
    const v = p.value.terrain[k] ?? 0
    if (v < 0 || v > 10) return `地形概率 ${k} 须在 0 ~ 10`
  }
  for (const f of REWARD_FIELDS) {
    const v = p.value.reward[f.key]
    if (!(v >= f.min && v <= f.max)) return `reward · ${f.label} 须在 ${f.min} ~ ${f.max}`
  }
  if (p.value.reward.w_track_lin === 0 && p.value.reward.w_track_ang === 0)
    return '线速度/角速度跟踪权重不得同时为 0（奖励无跟踪目标，训练必发散）'
  for (const g of DR_GROUPS) {
    const d = p.value.dr[g.key]
    if (d.on && !(d.lo <= d.hi && d.lo >= g.min && d.hi <= g.max))
      return `DR · ${g.label} 范围非法（${g.min} ~ ${g.max}，且下限 ≤ 上限）`
  }
  return null
}

/* —— M3 场景选择（票据 21/29）：'' = v1 默认 Replica office_0；其余 = scene_import 入库的重建场景。
 * 选择与左侧预览双向联动。 */
const reconScenes = computed(() =>
  scenes.value.filter((s) => s.source === 'reconstructed' && s.status === 'ready'),
)
async function pickM3Scene(name: string) {
  p.value.scene = name
  const opt = name ? sceneOpts.value.find((o) => o.name === name) : defaultReplicaOption(sceneOpts.value)
  if (!opt) return
  previewSceneName.value = opt.name
  await applyPreviewOption(opt)
}

/* —— 执行场景选择（票据 43 泛化）：m2a/m2b/m4f 可选任意 ready 实景场景执行，
 * '' = 电力走廊（默认）。与预览双向联动。 */
const execScenes = computed(() =>
  sceneOpts.value.filter((o) => o.renderer === 'replica' && o.name !== CORRIDOR_SCENE),
)
async function pickExecScene(name: string) {
  p.value.scene = name
  const opt = name
    ? sceneOpts.value.find((o) => o.name === name)
    : sceneOpts.value.find((o) => o.renderer === 'corridor')
  if (!opt) return
  previewSceneName.value = opt.name
  await applyPreviewOption(opt)
}

const active = computed(() => CHAINS[kind.value])

function defaultName(): string {
  const d = new Date()
  const pad = (n: number) => String(n).padStart(2, '0')
  return `${active.value.prefix}-${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
}

function selectKind(k: Kind) {
  kind.value = k
  if (CHAINS[k].cat !== ui.category) ui.setCategory(CHAINS[k].cat) // 票35：反向同步顶栏品类
  name.value = defaultName()
  // 票据 29/43：预览跟随链路场景——m3 → 任务场景/默认实景；m2a/m2b/m4f → 执行场景（缺省走廊）
  if (k === 'm3') {
    const opt = (p.value.scene ? sceneOpts.value.find((o) => o.name === p.value.scene) : null) ?? defaultReplicaOption(sceneOpts.value)
    if (opt) {
      previewSceneName.value = opt.name
      void applyPreviewOption(opt)
    }
  } else if (k !== 'm4') {
    const opt = (p.value.scene ? sceneOpts.value.find((o) => o.name === p.value.scene) : null)
      ?? sceneOpts.value.find((o) => o.renderer === 'corridor')
    if (opt) {
      previewSceneName.value = opt.name
      void applyPreviewOption(opt)
    }
  }
}

/* —— 预估（经验公式，示意数据标注）—— */
const estimate = computed(() => {
  let time = '—'
  let vram = '—'
  if (kind.value === 'm2a') time = `≈ ${7 * p.value.iterations} min（${p.value.iterations} 轮）`
  else if (kind.value === 'm2b') time = `≈ ${Math.round((p.value.duration_s * 2) / 60) + 3} min`
  else if (kind.value === 'm3') time = `≈ ${Math.round((p.value.duration_s * 1.5) / 60) + 2} min`
  else if (kind.value === 'm4f') time = p.value.case === 'all' ? '≈ 18 min（双用例）' : '≈ 8 min'
  else if (kind.value === 'yolo_finetune') time = `≈ ${Math.max(2, Math.round((p.value.epochs * 144 * 0.08) / 60))} min（epochs=${p.value.epochs} · 144 图实测外推）`
  // 实测吞吐：v1 闭环 3370 步/s（m4_dog_v1 train_meta）；velocity 闭环 ~2900 步/s（票据22 批1 实测）+ 评估/网关开销
  else if (kind.value === 'm4' && p.value.profile === 'velocity')
    time = `≈ ${Math.max(3, Math.round(p.value.steps / 2900 / 60) + 3)} min（steps=${p.value.steps} robot=${p.value.robot}）`
  else time = `≈ ${Math.max(3, Math.round(p.value.steps / 3370 / 60) + 3)} min（steps=${p.value.steps}）`
  vram = kind.value === 'm4' ? '≈ 6 GB / RTX 4070 Ti SUPER（经验估算）' : kind.value === 'yolo_finetune' ? '≈ 4-6 GB / RTX 4070 Ti SUPER（YOLO11s-seg @640）' : '≈ 2 GB（SITL 轻载 · 经验估算）'
  return { time: `${time} · 示意数据`, vram }
})

async function submitTask() {
  if (wpMismatch.value) {
    ui.push('err', `航线坐标系（${wpSceneName.value}）与执行场景（${execSceneName.value}）不一致（防误飞拦截），请改选匹配航线或切换执行场景`)
    return
  }
  const cfgErr = cfgValidationError()
  if (cfgErr) {
    ui.push('err', `训练配置未通过校验：${cfgErr}`)
    return
  }
  submitting.value = true
  try {
    const sceneParam = p.value.scene ? { scene: p.value.scene } : {}
    const params: Record<string, unknown> =
      kind.value === 'm2a'
        ? { iterations: p.value.iterations, ...sceneParam }
        : kind.value === 'm2b'
          ? {
              waypoints: p.value.waypoints,
              duration_s: p.value.duration_s,
              no_depth: p.value.no_depth,
              one_way: p.value.one_way,
              ...sceneParam,
            }
          : kind.value === 'm3'
            ? p.value.scene
              ? { duration_s: p.value.duration_s, scene: p.value.scene }
              : { duration_s: p.value.duration_s }
            : kind.value === 'm4f'
              ? { case: p.value.case, ...sceneParam }
            : kind.value === 'm4' && p.value.profile === 'velocity'
              ? {
                  profile: 'velocity', robot: p.value.robot, steps: p.value.steps,
                  workers: p.value.workers, skip_train: p.value.skip_train,
                  // 票 111：训练配置面显式随任务落库（params 即记录，后端 train_cfg.py 复核）
                  seed: p.value.seed, learning_rate: p.value.learning_rate,
                  feature_probs: terrainPayload(), reward: { ...p.value.reward }, dr: drPayload(),
                }
              : kind.value === 'yolo_finetune'
                ? { epochs: p.value.epochs, dataset: p.value.dataset }
                : { profile: 'default', steps: p.value.steps, workers: p.value.workers, skip_train: p.value.skip_train }
    const task = await api.createTask({ kind: kind.value, name: name.value, params, tokens: active.value.tokens, device_id: p.value.device || null })
    lastTaskId.value = task.id
    ui.push('ok', `任务已提交：${task.name}（${task.id.slice(0, 8)}）`)
  } catch (e) {
    ui.push('err', `提交失败：${(e as Error).message}`)
  } finally {
    submitting.value = false
  }
}

function gotoMonitor() {
  if (!lastTaskId.value) return
  const id = lastTaskId.value
  void router.push({
    path: '/monitor',
    query: missionBriefingQuery(id, presentation.chrome),
  })
}

onMounted(async () => {
  if (import.meta.env.DEV || protoShellRequested()) {
    installShellDebug(
      () => ({ scene: getActiveScene(), renderer: view.renderer.value }),
      () => ({ present: presentation.presenting, chrome: presentation.chrome, briefOpen: presentation.briefOpen }),
    )
  }
  if (protoDark) {
    // 预览随链路/场景下拉重建，逐帧幂等补暗色
    view.onFrame(() => {
      const sc = getActiveScene()
      if (!sc || !shouldDarken(sc)) return
      palantirDarken(sc)
      if (view.renderer.value) palantirExposure(view.renderer.value)
    })
  }
  // 票35：挂载时品类收敛——sessionStorage 恢复的品类可能与初始链路品类不一致（watch 只管后续切换）
  if (CHAINS[kind.value].cat !== ui.category) selectKind(DEFAULT_KIND[ui.category])
  name.value = defaultName()
  scenes.value = await api.listSceneAssets().catch(() => [])
  waypointFiles.value = await api.listWaypointFiles().catch(() => [])
  devices.value = await api.listDevices().catch(() => [])
  if (waypointFiles.value.length) p.value.waypoints = waypointFiles.value[0].name
  // 初始预览 = 走廊（m2a 默认场景）
  previewSceneName.value = sceneOptions(scenes.value).find((o) => o.renderer === 'corridor')?.name ?? ''
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>作业仿真配置</h1>
      <span class="view-sub">M3′ · 2 条训练链 + 4 条工程验证链（训练：M4 / YOLO；验证：M2a / M2b / M3 / M4F）· 参数即 v1 链路脚本实参</span>
    </div>

    <div class="train-layout layout-collapse">
      <!-- 左：3D 场景预览 -->
      <div>
        <div ref="previewEl" class="panel stage" :class="{ 'proto-filter': protoFilter }">
          <!-- 【原型·票121】原色场景 + Palantir 外壳（四角框线/刻度/HUD，不加 filter） -->
          <PalantirFrame :active="chromeOn" label="TRAINING // ORIGINAL COLOR" :readout="trainingReadout" readout-position="top" :readout-top-offset="42" label-position="bottom-right" />
          <div v-if="protoDark || protoFilter" class="proto-grid-overlay"></div>
          <div class="pane-tag" style="left: 12px; top: 12px">{{ previewScene }}</div>
          <div class="overlay-hint">轨道相机：拖拽旋转 / 滚轮前进·后退 · 青绿杆塔为巡检目标</div>
        </div>
        <div class="status-bar" style="margin-top: 10px; justify-content: flex-start; gap: 16px">
          <div class="status-item">
            <span class="label">预览场景</span>
            <select class="form-input" style="width: 250px" aria-label="预览场景" :value="previewSceneName" @change="pickPreview(($event.target as HTMLSelectElement).value)">
              <option v-for="o in sceneOpts" :key="o.name" :value="o.name">{{ o.name }}{{ o.renderer === 'replica' ? ' · 实景' : '' }}</option>
            </select>
            <span v-if="previewMode === 'replica' && replicaOk === false" class="tag warn">glb 加载失败</span>
          </div>
          <div class="status-item"><span class="label">FPS</span><span class="val">{{ fps }}</span></div>
          <div class="status-item"><span class="label">场景资产</span><span class="val">{{ readyScenes.length }} 个可用</span></div>
        </div>
      </div>

      <!-- 右：配置表单 -->
      <div class="panel config-panel">
        <div class="config-section">
          <div class="config-section-title">训练模式</div>
          <!-- 票105:改独立按钮+间距(seg-switch 无 gap 实锤) -->
          <div class="mode-row">
            <button class="btn" :class="{ 'btn-primary': trainMode === 'rl' }" @click="trainMode = 'rl'">经典强化学习</button>
            <button class="btn" :class="{ 'btn-primary': trainMode === 'wm' }" @click="trainMode = 'wm'">世界模型（前沿探索 · 待验证）</button>
          </div>
          <div v-if="trainMode === 'wm'" class="stat-sub" style="color: var(--warning)">
            世界模型管线（DreamerV3 / SkyJEPA 类）为前沿探索项：论文已证实、工程化落地待验证。本平台 P0 不实现，
            策略产出将标注「零样本级 · 待验证」（示意数据）。
          </div>
        </div>

        <div class="config-section">
          <div class="config-section-title">链路选择（品类：{{ active.cat === 'drone' ? '无人机' : '机器狗' }}）</div>
          <!-- 票105:3 列栅格=5 链路排 2 行,按钮名不换行 -->
          <div class="checkbox-group chain-grid">
            <label v-for="[k, def] in chainsToShow" :key="k" class="checkbox-item">
              <input type="radio" :value="k" :checked="kind === k" @change="selectKind(k as Kind)" />
              {{ def.label }}
            </label>
          </div>
          <div class="stat-sub" style="margin-top: 6px">{{ active.desc }}</div>
        </div>

        <div class="config-section">
          <div class="config-section-title">基础信息</div>
          <div class="form-row">
            <label class="form-label" for="al-tr-1">任务名称</label>
            <input id="al-tr-1" v-model="name" class="form-input" />
          </div>
          <div class="form-row">
            <span class="form-label">资源令牌（自动，互斥）</span>
            <div style="display: flex; gap: 6px">
              <span v-for="t in active.tokens" :key="t" class="tag running">{{ t }}</span>
            </div>
          </div>
          <div class="form-row">
            <label class="form-label" for="al-tr-2">执行设备（{{ active.cat === 'dog' ? '机器狗' : '无人机' }}池 · 默认自动分配空闲）</label>
            <select id="al-tr-2" v-model="p.device" class="form-input">
              <option value="">自动分配（推荐）</option>
              <option v-for="d in robotPool" :key="d.id" :value="d.id" :disabled="d.status !== 'online'">
                {{ d.name }}（{{ (d.model ?? '—').toUpperCase() }} · {{ d.status === 'online' ? '在线' : d.status === 'busy' ? '忙碌' : '已禁用' }}）
              </option>
              <option v-if="!robotPool.length" disabled>设备池为空——设备管理页可添加模拟设备</option>
            </select>
          </div>
        </div>

        <div class="config-section">
          <div class="config-section-title">链路参数</div>
          <!-- 票据 43：m2a/m2b/m4f 执行场景可选（''=走廊默认），m4 无 3D 场景 -->
          <div class="form-row" v-if="kind === 'm4'">
            <span class="form-label">执行场景</span>
            <div class="stat-sub">MuJoCo 训练 · 无 3D 场景（监控以走廊呈现）</div>
          </div>
          <div class="form-row" v-else-if="kind !== 'm3'">
            <label class="form-label" for="al-tr-3">执行场景（走廊默认；实景场景 = 链路世界参数化执行，票43）</label>
            <select id="al-tr-3" v-model="p.scene" class="form-input" @change="pickExecScene(($event.target as HTMLSelectElement).value)">
              <option value="">电力走廊（程序化 · 默认）</option>
              <option v-for="o in execScenes" :key="o.name" :value="o.name">{{ o.name }}（重建/实景 · CoACD 碰撞）</option>
            </select>
          </div>
          <template v-if="kind === 'm2a'">
            <div class="form-row">
              <label class="form-label" for="al-tr-4">迭代轮数（每轮 = 优化→执行→回流→修正）</label>
              <input id="al-tr-4" v-model.number="p.iterations" type="number" min="1" max="5" class="form-input" />
            </div>
          </template>
          <template v-else-if="kind === 'm2b'">
            <div class="form-row">
              <label class="form-label" for="al-tr-5">航线（航线编辑器或 v1 基线 · 括号内为坐标系场景）</label>
              <select id="al-tr-5" v-model="p.waypoints" class="form-input">
                <option value="" disabled>选择航线…</option>
                <option v-for="w in waypointFiles" :key="w.name" :value="w.name">
                  {{ w.name }}{{ w.scene && w.scene !== CORRIDOR_SCENE ? `（${w.scene}）` : '' }}
                </option>
              </select>
            </div>
            <div v-if="wpMismatch" class="stat-sub" style="color: var(--warning)">
              航线坐标系声明为「{{ wpSceneName }}」，与执行场景「{{ execSceneName }}」不一致——M2b 按执行世界解算航线坐标，错配会造成轨迹错位（防误飞拦截），请改选匹配航线或切换执行场景
            </div>
            <div class="form-row">
              <label class="form-label" for="al-tr-6">运行时长（s）</label>
              <input id="al-tr-6" v-model.number="p.duration_s" type="number" min="60" max="1800" step="30" class="form-input" />
            </div>
            <div class="form-row switch-row">
              <span class="toggle-switch" :class="{ on: p.no_depth }" role="switch" :aria-checked="p.no_depth" tabindex="0" @click="p.no_depth = !p.no_depth" @keydown.enter.prevent="p.no_depth = !p.no_depth"></span>
              <span class="toggle-label">无深度相机模式（M2B_NO_DEPTH，规避 C14 渲染泄漏）</span>
            </div>
            <div class="form-row switch-row">
              <span class="toggle-switch" :class="{ on: p.one_way }" role="switch" :aria-checked="p.one_way" tabindex="0" @click="p.one_way = !p.one_way" @keydown.enter.prevent="p.one_way = !p.one_way"></span>
              <span class="toggle-label">单程模式（飞到末航点即任务完成，不循环返回起点——循环回程直线弦可能穿山，票66-A 单程交棒）</span>
            </div>
          </template>
          <template v-else-if="kind === 'm3'">
            <div class="form-row">
              <label class="form-label" for="al-tr-7">场景（与左侧预览联动；默认 v1 office_0，重建场景含 CoACD 碰撞）</label>
              <select id="al-tr-7" v-model="p.scene" class="form-input" @change="pickM3Scene(($event.target as HTMLSelectElement).value)">
                <option value="">默认 · v1 Replica office_0（监控以重建 office 呈现）</option>
                <option v-for="s in reconScenes" :key="s.name" :value="s.name">{{ s.name }}（重建场景 · CoACD 碰撞）</option>
              </select>
            </div>
            <div class="form-row">
              <label class="form-label" for="al-tr-8">环飞总时长（s）</label>
              <input id="al-tr-8" v-model.number="p.duration_s" type="number" min="60" max="1200" step="30" class="form-input" />
            </div>
          </template>
          <template v-else-if="kind === 'm4f'">
            <div class="form-row">
              <span class="form-label">故障用例</span>
              <div class="checkbox-group" role="group" aria-label="故障用例">
                <label class="checkbox-item"><input type="radio" value="gps" v-model="p.case" /> GPS 信号丢失</label>
                <label class="checkbox-item"><input type="radio" value="motor" v-model="p.case" /> 电机失效</label>
                <label class="checkbox-item"><input type="radio" value="all" v-model="p.case" /> 全部（gps + motor）</label>
              </div>
            </div>
          </template>
          <template v-else-if="kind === 'm4'">
            <div class="form-row">
              <span class="form-label">训练形态（票据 22）</span>
              <div class="checkbox-group" role="group" aria-label="训练形态（票据 22）">
                <label class="checkbox-item"><input type="radio" value="default" v-model="p.profile" /> default · v1 步态训练闭环（run_m4.ps1）</label>
                <label class="checkbox-item"><input type="radio" value="velocity" v-model="p.profile" /> velocity · 速度跟踪指令化（三维指令 exp 奖励 + 窄梁/低摩擦档）</label>
              </div>
            </div>
            <div class="form-row" v-if="p.profile === 'velocity'">
              <span class="form-label">机器人（同一套奖励/指令域，参数差异见票据 04）</span>
              <div class="checkbox-group" role="group" aria-label="机器人">
                <label class="checkbox-item"><input type="radio" value="b2" v-model="p.robot" /> Unitree B2（v1 同款模型）</label>
                <label class="checkbox-item"><input type="radio" value="go2" v-model="p.robot" /> Unitree Go2（对照机型）</label>
              </div>
            </div>
            <!-- 票 111：velocity 训练配置面（seed/地形/reward/DR/学习率；默认值即既有行为，越界由后端 train_cfg.py 复核） -->
            <template v-if="p.profile === 'velocity'">
              <div class="form-row">
                <label class="form-label" for="al-tr-9">随机种子 seed（同 seed + 同配置两次训练指标可复现，写入 train_meta）</label>
                <input id="al-tr-9" v-model.number="p.seed" type="number" min="0" step="1" class="form-input" />
              </div>
              <div class="form-row">
                <label class="form-label" for="al-tr-10">地形分布 feature_probs（6 类采样概率 · 0 = 该类不出现 · 预设一键填充）</label>
                <select id="al-tr-10" class="form-input" style="width: 160px; margin-bottom: 6px" :value="terrainPreset" @change="applyTerrainPreset(($event.target as HTMLSelectElement).value)">
                  <option v-for="preset in TERRAIN_PRESET_NAMES" :key="preset" :value="preset">{{ preset }}</option>
                  <option value="custom">自定义</option>
                </select>
                <div class="knob-grid">
                  <label v-for="k in TERRAIN_KINDS" :key="k" class="knob-cell">
                    <span class="knob-name">{{ k }}</span>
                    <input v-model.number="p.terrain[k]" type="number" min="0" max="10" step="0.1" class="form-input" />
                  </label>
                </div>
              </div>
              <div class="form-row">
                <span class="form-label">Reward 权重（负权重 / 双零跟踪 / σ²≤0 会被后端拒绝）
                  <button class="btn btn-mini" type="button" @click="restoreReward">恢复默认</button>
                </span>
                <div class="knob-grid">
                  <label v-for="f in REWARD_FIELDS" :key="f.key" class="knob-cell">
                    <span class="knob-name">{{ f.label }}（{{ f.min }}~{{ f.max }}）</span>
                    <input v-model.number="p.reward[f.key]" type="number" :min="f.min" :max="f.max" :step="f.step" class="form-input" />
                  </label>
                </div>
              </div>
              <div class="form-row">
                <span class="form-label">域随机化 DR（关组 = 回名义值；全关可做消融）
                  <button class="btn btn-mini" type="button" @click="drAllOff">全关（消融）</button>
                  <button class="btn btn-mini" type="button" @click="restoreDr">恢复默认</button>
                </span>
                <div v-for="g in DR_GROUPS" :key="g.key" class="dr-row">
                  <span class="toggle-switch" :class="{ on: p.dr[g.key].on }" role="switch" :aria-checked="p.dr[g.key].on" tabindex="0" @click="p.dr[g.key].on = !p.dr[g.key].on" @keydown.enter.prevent="p.dr[g.key].on = !p.dr[g.key].on"></span>
                  <span class="dr-name">{{ g.label }}</span>
                  <input v-model.number="p.dr[g.key].lo" type="number" :min="g.min" :max="g.max" :step="g.step" class="form-input" :disabled="!p.dr[g.key].on" />
                  <span class="dr-sep">~</span>
                  <input v-model.number="p.dr[g.key].hi" type="number" :min="g.min" :max="g.max" :step="g.step" class="form-input" :disabled="!p.dr[g.key].on" />
                </div>
              </div>
              <div class="form-row">
                <label class="form-label" for="al-tr-11">学习率（SB3 PPO · 1e-5~1e-2 · 默认 3e-4；网络结构固定 [64,64]——npz 导出/网关前向按此写死，不开放）</label>
                <input id="al-tr-11" v-model.number="p.learning_rate" type="number" min="0.00001" max="0.01" step="0.0001" class="form-input" />
              </div>
            </template>
            <div class="form-row">
              <label class="form-label" for="al-tr-12">训练步数（5 万-420 万）</label>
              <input id="al-tr-12" v-model.number="p.steps" type="number" min="50000" max="4200000" step="50000" class="form-input" />
            </div>
            <div class="form-row">
              <label class="form-label" for="al-tr-13">并行环境数（1-16）</label>
              <input id="al-tr-13" v-model.number="p.workers" type="number" min="1" max="16" class="form-input" />
            </div>
            <div class="form-row switch-row">
              <span class="toggle-switch" :class="{ on: p.skip_train }" role="switch" :aria-checked="p.skip_train" tabindex="0" @click="p.skip_train = !p.skip_train" @keydown.enter.prevent="p.skip_train = !p.skip_train"></span>
              <span class="toggle-label">{{ p.profile === 'velocity' ? `跳过训练，复用 runs/m4_vel_${p.robot}_v1 已训策略（仅评估+网关闭环）` : '跳过训练，复用 runs/m4_ppo_v1 已训模型（仅评估+网关闭环）' }}</span>
            </div>
          </template>
          <template v-else-if="kind === 'yolo_finetune'">
            <div class="form-row">
              <label class="form-label" for="al-tr-14">数据集目录（合成缺陷 YOLO seg 格式，defect_render 产出）</label>
              <input id="al-tr-14" v-model="p.dataset" class="form-input" />
            </div>
            <div class="form-row">
              <label class="form-label" for="al-tr-15">微调轮数（5-300）</label>
              <input id="al-tr-15" v-model.number="p.epochs" type="number" min="5" max="300" class="form-input" />
            </div>
            <div class="stat-sub">裂缝 / 剥落 / 渗水三类实例分割；曲线落 progress.csv，仿真监控按 m4stats 口径展示（票90 刀2）</div>
          </template>
        </div>

        <div class="estimate-bar">
          <span class="label">预估耗时</span>
          <span class="val">{{ estimate.time }}</span>
        </div>
        <div class="estimate-bar" style="margin-top: 4px">
          <span class="label">显存占用</span>
          <span class="val">{{ estimate.vram }}</span>
        </div>

        <div class="btn-group" style="margin-top: 12px">
          <button class="btn btn-primary" :disabled="submitting" @click="submitTask">发起任务</button>
          <button v-if="lastTaskId" class="btn" @click="gotoMonitor">前往监控 →</button>
        </div>
        <div class="stat-sub" style="margin-top: 8px">
          任务进入全局队列（资源令牌互斥错峰）；执行细节见「任务中心」，3D 实时驱动见「仿真监控」。
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.train-layout {
  display: grid;
  grid-template-columns: 1.35fr 1fr;
  gap: 16px;
  align-items: start;
}
/* 票105 修:同 ScenesView/航线编辑器——防 canvas 旧 px 内联宽经 min-width:auto 托底列宽 */
.train-layout > div {
  min-width: 0;
}
/* 票105:训练模式按钮行(独立按钮+间距) */
.mode-row {
  display: flex;
  gap: 10px;
  flex-wrap: wrap;
  margin-bottom: 10px;
}
/* 票105:训练链路 3 列栅格=5 链路 2 行,按钮名不换行 */
.chain-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px 10px;
}
.chain-grid .checkbox-item {
  white-space: nowrap;
}
/* 票111:velocity 训练配置面——小旋钮栅格 / DR 开关行 / 迷你按钮 */
.btn-mini {
  font-size: 11px;
  padding: 2px 8px;
  margin-left: 6px;
}
.knob-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px 10px;
}
.knob-cell {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}
.knob-name {
  font-size: 11px;
  color: var(--text-secondary);
  font-family: var(--mono);
}
.dr-row {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-bottom: 6px;
}
.dr-name {
  width: 64px;
  font-size: 12px;
  color: var(--text-secondary);
}
.dr-sep {
  color: var(--text-secondary);
}
.dr-row .form-input {
  width: 90px;
}
.stage {
  padding: 0;
  height: 460px;
  position: relative;
  overflow: hidden;
}
/* 【原型·票105】与监控页同款：CSS 后处理档 + 青绿网格暗角 */
.stage.proto-filter :deep(canvas) {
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
.config-panel {
  max-height: 640px;
  overflow-y: auto;
}
.config-section {
  margin-bottom: 16px;
  padding-bottom: 12px;
  border-bottom: 1px solid var(--border-subtle);
}
.config-section-title {
  font-size: 12px;
  font-family: var(--mono);
  text-transform: uppercase;
  letter-spacing: 1px;
  color: var(--text-secondary);
  margin-bottom: 8px;
}
.estimate-bar {
  display: flex;
  justify-content: space-between;
  align-items: center;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  padding: 7px 12px;
  font-size: 12px;
}
.estimate-bar .label {
  font-size: 12px;
  font-family: var(--mono);
  text-transform: uppercase;
  letter-spacing: 1px;
  color: var(--text-secondary);
}
.estimate-bar .val {
  font-family: var(--mono);
  color: var(--accent-text);
}
</style>

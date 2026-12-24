<script setup lang="ts">
/**
 * 狗训练回放（票88 刀3/刀4）：并排双窗（主+对比）+ 右侧常驻曲线分栏（seek 双向联动）
 * + 全功能运输条（播放/倍速/单帧步进/拖动/T+ 显示/跌倒旗标）+ 呈现三档 L1/L2/L3。
 * 数据 = /api/m4（ckpt 采集 rollout + 网关任务产物通用回放，刀4）；票86 react 定案布局。
 */
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type M4RolloutDetail, type M4RolloutSummary, type M4RunProgress, type M4RunSummary } from '@/api/client'
import { createDogActor, type DogActor, type DogTier } from '@/three/dogActor'
import { buildGridStage } from '@/three/gridStage'
import * as THREE from 'three'
import { useUiStore } from '@/stores/ui'
import LineChart, { type ChartBand, type ChartMark, type ChartSeries } from '@/components/dog/LineChart.vue'
import Icon from '@/components/Icon.vue'
import { cssVar } from '@/lib/theme'

const router = useRouter()
const ui = useUiStore()

/* —— 数据 —— */
const rollouts = ref<M4RolloutSummary[]>([])
const runs = ref<M4RunSummary[]>([])
const runName = ref('')
const runProgress = ref<M4RunProgress | null>(null)
const mainId = ref('')
/** 票 112.2.2：对比窗从 1 路扩到 N 路（slots = [主, 对比…]；上限含主窗共 MAX_WINDOWS）。 */
const cmpIds = ref<string[]>([])
const MAX_WINDOWS = 6
const loading = ref(true)

const detailCache = new Map<string, M4RolloutDetail>()
const detailVer = ref(0) // 缓存填充触发器（Map 非响应式，computed 依赖此版本号）
const slotIds = computed(() => [mainId.value, ...cmpIds.value].filter(Boolean))
const slotDetails = computed<(M4RolloutDetail | null)[]>(() => {
  detailVer.value // 缓存填充触发器（Map 非响应式；票171：112.2.2 泛化漏读此触发器→detail 就绪后不重算=初始黑窗）
  return slotIds.value.map((id) => detailCache.get(id) ?? null)
})
const mainDetail = computed(() => slotDetails.value[0] ?? null)

/* 票104：分类色板取 --viz-*（禁紫；原紫色序位已换中性灰蓝） */
const CKPT_COLORS = ['--viz-4', '--viz-7', '--viz-2', '--viz-8', '--viz-5', '--viz-1', '--viz-3', '--viz-6'].map((t) =>
  cssVar(t),
)
function rolloutColor(r: M4RolloutSummary, all: M4RolloutSummary[]): string {
  const ckpts = all.filter((x) => x.run !== '_gateway')
  const i = ckpts.indexOf(r)
  return i >= 0 ? CKPT_COLORS[i % CKPT_COLORS.length] : cssVar('--text-secondary', '#8a8f98')
}
function rolloutLabel(r: M4RolloutSummary): string {
  if (r.run === '_gateway') return `${r.ckpt}（网关任务）`
  const wan = r.steps ? `${(r.steps / 10_000).toFixed(0)}万步` : ''
  return `${r.ckpt.replace('ckpt_', '')}·${wan}`
}
const ckptRollouts = computed(() => rollouts.value.filter((r) => r.run !== '_gateway'))

async function loadRollouts() {
  rollouts.value = (await api.listM4Rollouts().catch(() => [])) as M4RolloutSummary[]
  if (!mainId.value) {
    const ck = ckptRollouts.value
    // 默认：主=末 ckpt（最稳），对比=首 ckpt（最烂）——票86「早期烂后期稳」叙事
    mainId.value = ck[ck.length - 1]?.id ?? rollouts.value[0]?.id ?? ''
    if (ck.length > 1) cmpIds.value = [ck[0].id]
  }
}
async function loadRuns() {
  runs.value = (await api.listM4Runs().catch(() => [])) as M4RunSummary[]
  if (!runName.value) runName.value = runs.value.find((r) => r.source === 'v1')?.name ?? runs.value[0]?.name ?? ''
}
watch(runName, async (n) => {
  runProgress.value = n ? await api.getM4RunProgress(n).catch(() => null) : null
})

/* —— 票 112.2.1 实验管理：检索 + 命名/标签/备注编辑（run_notes.json 边车经 PUT /api/m4/runs/{n}/notes）—— */
const runsQ = ref('')
const filteredRuns = computed(() => {
  const q = runsQ.value.trim().toLowerCase()
  if (!q) return runs.value
  return runs.value.filter((r) =>
    [r.name, r.label ?? '', r.robot, r.profile, r.tags.join(' '), r.note ?? '']
      .join(' ')
      .toLowerCase()
      .includes(q),
  )
})
const editingNotes = ref<{ name: string; label: string; tags: string; note: string } | null>(null)
const savingNotes = ref(false)
function editNotes(r: M4RunSummary) {
  editingNotes.value = { name: r.name, label: r.label ?? '', tags: r.tags.join(', '), note: r.note ?? '' }
}
async function saveNotes() {
  const e = editingNotes.value
  if (!e) return
  savingNotes.value = true
  try {
    await api.putRunNotes(e.name, {
      label: e.label,
      tags: e.tags.split(/[,，]/).map((t) => t.trim()).filter(Boolean),
      note: e.note,
    })
    ui.push('ok', `${e.name} 备注已保存`)
    editingNotes.value = null
    await loadRuns()
  } catch (err) {
    ui.push('err', `保存失败：${(err as Error).message}`)
  } finally {
    savingNotes.value = false
  }
}
function lastSuccess(r: M4RunSummary): string {
  const v = r.last?.success_rate
  return v == null ? '—' : `${Math.round(v * 100)}%`
}

async function ensureDetail(id: string): Promise<M4RolloutDetail | null> {
  if (!id) return null
  if (detailCache.has(id)) return detailCache.get(id)!
  const [run, ckpt] = id.split('/')
  const d = await api.getM4Rollout(run, ckpt).catch(() => null)
  if (d) {
    detailCache.set(id, d)
    detailVer.value++
  }
  return d
}
watch(mainId, async (id) => {
  await ensureDetail(id)
  frame.value = 0
  trailReset()
})
watch(cmpIds, async () => {
  await Promise.all(slotIds.value.map((id) => ensureDetail(id)))
  trailReset()
}, { deep: true })
/** 票 112.2.2：加一路对比（上限 MAX_WINDOWS；默认选当前未用的首个 rollout）。 */
function addCmp() {
  if (slotIds.value.length >= MAX_WINDOWS) return
  const used = new Set(slotIds.value)
  const next = rollouts.value.find((r) => !used.has(r.id))
  if (next) cmpIds.value.push(next.id)
}
function removeCmp(i: number) {
  cmpIds.value.splice(i, 1)
}
function setCmp(i: number, id: string) {
  cmpIds.value[i] = id
}

/* —— 列索引（按名解析，兼容旧/新 schema）—— */
function colIdx(cols: string[]): Record<string, number> {
  const m: Record<string, number> = {}
  cols.forEach((c, i) => (m[c] = i))
  return m
}
const slotIdx = computed(() => slotDetails.value.map((d) => (d ? colIdx(d.cols) : {})))
const maxFrames = computed(() =>
  Math.max(1, ...slotDetails.value.map((d) => d?.rows.length ?? 1)),
)

/* —— 时间轴/播放 —— */
const frame = ref(0)
const playing = ref(false)
const speed = ref(1)
const SPEEDS = [0.5, 1, 2, 4]
const tPlus = computed(() => `T+${((frame.value * 0.02) % 3600).toFixed(1)}s`)
function seek(f: number) {
  frame.value = Math.max(0, Math.min(maxFrames.value - 1, Math.round(f)))
}
function stepFrame(d: number) {
  playing.value = false
  seek(frame.value + d)
}
watch(maxFrames, (m) => {
  if (frame.value > m - 1) frame.value = m - 1
})

/* —— 呈现三档（票86 Q3：L1 静态+拖尾 / L2 +足接触 / L3 +真关节驱动）—— */
const tier = ref<DogTier>('L3')
const TIERS: Array<{ k: DogTier; label: string }> = [
  { k: 'L1', label: 'L1 静态+拖尾' },
  { k: 'L2', label: 'L2 +足接触' },
  { k: 'L3', label: 'L3 真关节' },
]
watch(tier, (t) => {
  wins.forEach((w) => w.actor.setTier(t))
})

/* —— 3D 窗（每窗独立 renderer/scene/相机跟随；票 112.2.2 从双窗泛化为 N 窗动态增删）—— */
const stageEls = ref<Array<HTMLElement | null>>([])
function setStageEl(i: number, el: unknown) {
  const next = (el as HTMLElement | null) ?? null
  // 票 221：ref 回调在渲染 effect 的 patch 窗口内被调用——元素没变就不写。原先每次重渲染都把
  // stageEls 换成新数组，而渲染 effect 恰好又依赖它，于是自触发到 Vue 的递归上限报错。
  if (stageEls.value[i] === next) return
  stageEls.value[i] = next
  stageEls.value = [...stageEls.value]
}
interface Win {
  renderer: THREE.WebGLRenderer
  scene: THREE.Scene
  camera: THREE.PerspectiveCamera
  actor: DogActor
  canvas: HTMLCanvasElement
  container: HTMLElement
  grid: THREE.GridHelper
  finish: THREE.Line
  /* 票 183:自由档环绕状态(每窗独立;az/el/dist 缺省=third 档既有偏移 (2.0,1.5,2.0)) */
  az: number
  el: number
  dist: number
  freeLook: THREE.Vector3
  freeLookInit: boolean
}
const wins: Win[] = []
let raf = 0
let lastT = -1 // 哨兵：循环首次回调没有上一帧，dt 取 0（票 222）
let unmounted = false

function buildStage(el: HTMLElement | null): Win | null {
  if (!el) return null
  const canvas = el.querySelector('canvas')
  if (!canvas) return null
  // 纯网格舞台(灯光/网格/相机)在 three/gridStage.ts(项6/S5 自本视图与 DogTeleopView 同形段提取)
  const st = buildGridStage(canvas, el.clientWidth, el.clientHeight, { cameraPos: [2.4, 1.9, 2.4] })
  const actor = createDogActor(st.scene, 'b2')
  actor.setTier(tier.value)
  return {
    renderer: st.renderer, scene: st.scene, camera: st.camera, actor, canvas, container: el,
    grid: st.grid, finish: null as unknown as THREE.Line,
    az: Math.PI / 4, el: Math.asin(1.5 / Math.hypot(2.0, 1.5, 2.0)), dist: Math.hypot(2.0, 1.5, 2.0),
    freeLook: new THREE.Vector3(0, 0.25, 0), freeLookInit: false,
  }
}

/** 终点旗（x_finish 绿线）：x_finish 每回合固定 10m（v1 env 口径） */
function buildFinish(win: Win) {
  const mat = new THREE.LineBasicMaterial({ color: 0x46d97a })
  const g = new THREE.BufferGeometry().setFromPoints([
    new THREE.Vector3(10, 0.001, 1.2),
    new THREE.Vector3(10, 0.001, -1.2),
  ])
  const line = new THREE.Line(g, mat)
  win.scene.add(line)
  win.finish = line
}

/** 窗口数组与 slots 对齐：按容器元素匹配复用（中途移除一路时幸存窗不换绑 canvas），
 * 新 el 建窗、消失 el 销毁其窗。 */
function syncWins() {
  const els = stageEls.value.filter(Boolean) as HTMLElement[]
  const alive = new Set(els)
  for (let i = wins.length - 1; i >= 0; i--) {
    if (!alive.has(wins[i].container)) {
      const w = wins.splice(i, 1)[0]
      w.actor.dispose()
      w.renderer.dispose()
    }
  }
  const order: Win[] = []
  els.forEach((el) => {
    let w: Win | undefined = wins.find((x) => x.container === el)
    if (!w) {
      const built = buildStage(el)
      if (built) {
        buildFinish(built)
        w = built
      }
    }
    if (w) order.push(w)
  })
  wins.length = 0
  wins.push(...order)
  applyLayers() // 票 183:重建窗后按图层开关可见性
}
watch([slotIds, stageEls], () => {
  requestAnimationFrame(syncWins)
}, { deep: true })

function trailReset() {
  wins.forEach((w) => w.actor.resetTrail())
}

/* —— 票 183:参考件四件推广(复用 DogPatrolView 实现形态,页面语义逐页改写非照搬;
      相机预设/状态脚注条/口径注记块/图层开关;缺省=既有行为零回退) —— */
type CamMode = 'third' | 'free' | 'first'
const camMode = ref<CamMode>('third')
/** 「回到狗」:每窗注视点回各自 actor 位(自由档跳转不恢复跟随;N 窗同语义)。 */
function focusDog(): void {
  wins.forEach((w) => {
    const p = w.actor.position()
    w.freeLook.set(p.x, p.y + 0.25, p.z)
    w.freeLookInit = true
  })
}
function onCamMode(m: CamMode): void {
  camMode.value = m
  if (m === 'free') focusDog() // 切自由档以狗位为初始注视点
}
/* 自由档环绕拖拽/滚轮(canvas 级,窗口级 move/up;拖拽不误触曲线/运输条) */
let dragWin: Win | null = null
let lastPx = 0
let lastPy = 0
function onStagePointerDown(e: PointerEvent): void {
  const canvas = e.currentTarget as HTMLCanvasElement
  dragWin = wins.find((w) => w.canvas === canvas) ?? null
  if (!dragWin) return
  lastPx = e.clientX
  lastPy = e.clientY
}
function onStagePointerMove(e: PointerEvent): void {
  if (!dragWin) return
  dragWin.az -= (e.clientX - lastPx) * 0.006
  dragWin.el = Math.max(0.05, Math.min(1.45, dragWin.el + (e.clientY - lastPy) * 0.005))
  lastPx = e.clientX
  lastPy = e.clientY
}
function onStagePointerUp(): void {
  dragWin = null
}
function onStageWheel(e: WheelEvent): void {
  const canvas = e.currentTarget as HTMLCanvasElement
  const w = wins.find((x) => x.canvas === canvas)
  if (w) w.dist = Math.max(0.8, Math.min(30, w.dist + e.deltaY * 0.01))
}
/* 图层开关组(缺省全开=零回退):网格/终点旗/尾迹 */
const layers = reactive([
  { key: 'grid', label: '网格', on: true },
  { key: 'finish', label: '终点旗', on: true },
  { key: 'trail', label: '尾迹', on: true },
])
watch(layers, () => {
  wins.forEach((w) => {
    w.grid.visible = layers[0].on
    if (w.finish) w.finish.visible = layers[1].on
    w.actor.setTrailVisible(layers[2].on)
  })
})
function applyLayers(): void {
  wins.forEach((w) => {
    w.grid.visible = layers[0].on
    if (w.finish) w.finish.visible = layers[1].on
    w.actor.setTrailVisible(layers[2].on)
  })
}
/* 状态脚注条(回放时间轴口径):主窗 ckpt · T+ · 帧 · fps · 播放态 */
let fpsEma = 0
let fpsTickAt = 0
const fpsVal = ref(0)
const footCkpt = computed(() => (mainId.value.split('/')[1] ?? '—'))
const footFrames = computed(() => Math.max(0, maxFrames.value - 1))
/* 口径注记块(右上可折叠;回放页语义逐页改写非照搬) */
const notesOpen = ref(true)

onMounted(async () => {
  await loadRollouts()
  await loadRuns()
  if (unmounted) return
  loading.value = false
  await Promise.resolve()
  await Promise.all(slotIds.value.map((id) => ensureDetail(id)))
  if (unmounted) return
  syncWins()
  applyLayers() // 票 183:图层开关状态落到初建窗
  window.addEventListener('pointermove', onStagePointerMove)
  window.addEventListener('pointerup', onStagePointerUp)
  lastT = -1
  raf = requestAnimationFrame(loop)
})
onBeforeUnmount(() => {
  unmounted = true
  cancelAnimationFrame(raf)
  window.removeEventListener('pointermove', onStagePointerMove)
  window.removeEventListener('pointerup', onStagePointerUp)
  while (wins.length) {
    const w = wins.pop()
    w?.actor.dispose()
    w?.renderer.dispose()
  }
})

const _look = new THREE.Vector3()
const _want = new THREE.Vector3()
function loop(now: number) {
  if (unmounted) return
  // 票 222：先续排下一帧再干活，任何一帧的异常都不再让整个循环停摆（同 DogPatrolReplayView 的写法）
  raf = requestAnimationFrame(loop)
  // 票 222：dt 只取非负值。原先 lastT 初值取 performance.now()，而 rAF 时间戳是帧起点、可能更早，
  // 首帧 dt 为负；加载中点的播放让 playing 在循环启动前就为 true，首帧就把帧号推成负数
  const dt = lastT < 0 ? 0 : Math.max(0, Math.min(0.1, (now - lastT) / 1000))
  lastT = now
  // 票 183:脚注条帧率(EMA 平滑,0.5s 节流回填 reactive;180 同口径)
  if (dt > 0) fpsEma = fpsEma > 0 ? fpsEma * 0.92 + (1 / dt) * 0.08 : 1 / dt
  if (now - fpsTickAt > 500) {
    fpsTickAt = now
    fpsVal.value = Math.round(fpsEma)
  }
  if (playing.value) {
    const f = frame.value + (dt * speed.value) / 0.02
    if (f >= maxFrames.value - 1) {
      frame.value = maxFrames.value - 1
      playing.value = false
    } else frame.value = f
  }
  wins.forEach((w, i) => drawWin(w, slotDetails.value[i] ?? null, slotIdx.value[i] ?? {}))
}

const DOG_Q = Array.from({ length: 12 }, (_, i) => `q${i}`)

function drawWin(win: Win | null, detail: M4RolloutDetail | null, idx: Record<string, number>) {
  if (!win || !detail) return
  const rows = detail.rows
  if (!rows.length) return
  const f = Math.max(0, Math.min(Math.floor(frame.value) || 0, rows.length - 1))
  const r = rows[f]
  const gx = r[idx.base_x ?? -1]
  const gy = r[idx.base_y ?? -1]
  const gz = r[idx.base_z ?? -1]
  const qw = r[idx.quat_w ?? -1]
  const qxyz = qw != null ? [qw, r[idx.quat_x ?? -1], r[idx.quat_y ?? -1], r[idx.quat_z ?? -1]] : null
  // 旧 schema（无基座位姿列）：基座退化为原地+姿态缺省（曲线仍可用）
  win.actor.setBase(
    gx != null ? gx : 0,
    gy != null ? gy : 0,
    gz != null ? gz : 0.4,
    qxyz && qxyz.every((v) => v != null) ? (qxyz as number[]) : null,
  )
  win.actor.setJoints(DOG_Q.map((c) => r[idx[c] ?? -1] ?? null))
  const fc = idx.fc0 != null ? [r[idx.fc0], r[idx.fc1], r[idx.fc2], r[idx.fc3]].map((v) => v === 1) : null
  win.actor.setContacts(fc)
  win.actor.updateWorld()
  // 相机跟随（世界固定偏移）——票 183 三档:third=既有跟随(零回退)/free=注视点冻结环绕/
  // first=狗眼第一人称(eye=base+0.10m,170B ego 同口径;隐藏自体)
  const p = win.actor.position()
  _look.set(p.x, p.y + 0.25, p.z)
  if (camMode.value === 'first') {
    let yaw = 0
    if (qxyz && qxyz.every((v) => v != null)) {
      const [qw, qx, qy, qz] = qxyz as number[]
      yaw = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)) // ZYX,179 口径
    }
    const fx = Math.cos(yaw)
    const fz = -Math.sin(yaw) // gazebo 前向 (cos,sin) → three (x, 0, -z)
    win.actor.root().visible = false
    win.camera.position.set(p.x, p.y + 0.10, p.z)
    win.camera.lookAt(_want.set(p.x + fx * 2, p.y + 0.10, p.z + fz * 2))
  } else if (camMode.value === 'free') {
    win.actor.root().visible = true
    if (!win.freeLookInit) {
      win.freeLook.copy(_look)
      win.freeLookInit = true
    }
    _want.set(
      win.freeLook.x + win.dist * Math.cos(win.el) * Math.cos(win.az),
      win.freeLook.y + win.dist * Math.sin(win.el),
      win.freeLook.z + win.dist * Math.cos(win.el) * Math.sin(win.az),
    )
    win.camera.position.lerp(_want, 0.25)
    win.camera.lookAt(win.freeLook)
  } else {
    win.actor.root().visible = true
    _want.set(p.x + 2.0, p.y + 1.5, p.z + 2.0)
    win.camera.position.lerp(_want, 0.06)
    win.camera.lookAt(_look)
  }
  win.renderer.render(win.scene, win.camera)
}

/* —— 曲线三块（票86 定案）—— */
// 1) 学习曲线：selected run 的 success/fall/progress(+ep_rew/loss 有值时) vs t_s；ckpt 竖刻度；点选=切主 ckpt
const learnSeries = computed<ChartSeries[]>(() => {
  const p = runProgress.value
  if (!p) return []
  const idx = colIdx(p.cols)
  const take = (c: string): Array<[number, number]> =>
    p.rows.filter((r) => r[idx[c] ?? -1] != null).map((r) => [r[idx.t_s] as number, r[idx[c]] as number])
  const out: ChartSeries[] = [
    { name: '成功率', color: cssVar('--viz-5'), points: take('success_rate') },
    { name: '跌倒率', color: cssVar('--viz-4'), points: take('fall_rate') },
    { name: '进度', color: cssVar('--viz-3'), points: take('mean_progress') },
  ]
  const rew = take('ep_rew_mean')
  const loss = take('loss')
  if (rew.length) out.push({ name: 'ep_rew', color: cssVar('--viz-2'), points: rew, dash: true })
  if (loss.length) out.push({ name: 'loss', color: cssVar('--viz-6'), points: loss, dash: true })
  return out.filter((s) => s.points.length > 1)
})
/** ckpt 刻度 x：steps 线性映射到训练时长（吞吐均匀近似）；仅当前选中 run 的 ckpt
 * （切到 velocity/Go2 run 时无已采集 ckpt → 无刻度，点曲线不误切）。 */
const ckptMarks = computed<ChartMark[]>(() => {
  const p = runProgress.value
  const run = runs.value.find((r) => r.name === runName.value)
  if (!p || !run?.steps) return []
  const idx = colIdx(p.cols)
  const lastT = p.rows.length ? (p.rows[p.rows.length - 1][idx.t_s] as number) : 0
  return ckptRollouts.value
    .filter((r) => r.run === runName.value && r.steps)
    .map((r) => ({ x: ((r.steps as number) / run.steps!) * lastT, color: rolloutColor(r, rollouts.value) }))
})
function pickLearn(x: number) {
  // 点学习曲线 = 切主 ckpt（最近刻度）；同值不重复切/不弹 toast（hover 误触刷屏教训）
  const marks = ckptMarks.value
  if (!marks.length) return
  let best = 0
  let bd = Infinity
  marks.forEach((m, i) => {
    const d = Math.abs(m.x - x)
    if (d < bd) {
      bd = d
      best = i
    }
  })
  const target = ckptRollouts.value.filter((r) => r.run === runName.value)[best]
  if (!target || target.id === mainId.value) return
  mainId.value = target.id
  ui.push('ok', `主 ckpt 切至 ${rolloutLabel(target)}`)
}

// 2) progress(t) 线族：8 ckpt 各一条；点选=seek（奇偶虚线交替区分重叠段——多处 100% 平台期是真数据）
const progSeries = computed<ChartSeries[]>(() => {
  detailVer.value // 依赖：detail 异步入缓存后重算
  return ckptRollouts.value
    .map((r, i) => {
      const d = detailCache.get(r.id)
      const idx = d ? colIdx(d.cols) : {}
      return {
        name: rolloutLabel(r),
        color: rolloutColor(r, rollouts.value),
        points: d ? (d.rows.map((row) => [row[idx.t] as number, row[idx.progress] as number] as [number, number])) : [],
        dash: i % 2 === 1,
      }
    })
    .filter((s) => s.points.length > 0)
})
const progCursor = computed(() => frame.value * 0.02)
function pickSeek(x: number) {
  seek(x / 0.02)
}

// 3) 步态图：主 ckpt 四足接触节律（阶梯线）+ tilt 归一（虚线）+ 跌倒红带；点选=seek
// 票 108 P1-11：图例数据化（label↔series 名映射）+悬停聚焦态
const GAIT_LEGS = [
  { label: 'FR', series: '足1', color: '--viz-4' },
  { label: 'FL', series: '足2', color: '--viz-5' },
  { label: 'RR', series: '足3', color: '--viz-3' },
  { label: 'RL', series: '足4', color: '--viz-2' },
] as const
const gaitFocus = ref('')
const gaitSeries = computed<ChartSeries[]>(() => {
  const d = mainDetail.value
  if (!d) return []
  const idx = colIdx(d.cols)
  const legs = ['fc0', 'fc1', 'fc2', 'fc3']
  const colors = ['--viz-4', '--viz-5', '--viz-3', '--viz-2'].map((t) => cssVar(t))
  const out: ChartSeries[] = []
  legs.forEach((c, i) => {
    if (idx[c] == null) return
    out.push({
      name: `足${i + 1}`,
      color: colors[i],
      points: d.rows.map((row) => [row[idx.t] as number, row[idx[c]] as number] as [number, number]),
      step: true,
      width: 1.2,
    })
  })
  if (idx.tilt_deg != null)
    out.push({
      name: 'tilt/50',
      color: cssVar('--viz-6'),
      points: d.rows.map((row) => [row[idx.t] as number, (row[idx.tilt_deg] as number) / 50] as [number, number]),
      dash: true,
      width: 1,
    })
  return out
})
const gaitBands = computed<ChartBand[]>(() => {
  const d = mainDetail.value
  if (!d || d.meta?.result !== 'fall') return []
  const idx = colIdx(d.cols)
  const tEnd = d.rows.length ? (d.rows[d.rows.length - 1][idx.t] as number) : 0
  return [{ x0: Math.max(0, tEnd - 1), x1: tEnd, color: cssVar('--viz-4'), opacity: 0.25 }]
})
const tiltSeries = computed<ChartSeries[]>(() => {
  const d = mainDetail.value
  if (!d || idxMissingTilt(d)) return []
  const idx = colIdx(d.cols)
  return [
    {
      name: 'tilt°',
      color: cssVar('--viz-6'),
      points: d.rows.map((row) => [row[idx.t] as number, row[idx.tilt_deg] as number] as [number, number]),
    },
  ]
})
function idxMissingTilt(d: M4RolloutDetail): boolean {
  return d.cols.indexOf('tilt_deg') < 0
}

/* —— 票 112.2.2：N 路超参表对照（rollout → 所属 run → hyper/label）—— */
function rolloutRunName(r: M4RolloutSummary | undefined): string | null {
  if (!r) return null
  if (r.run !== '_gateway') return r.run
  // 网关 meta.policy 两种形态：runs/<name>/policy.npz（平台 velocity）或 <run>/ckpt_N（v1）
  const p = typeof r.policy === 'string' ? r.policy : ''
  const m = p.match(/runs\/([^/]+)\//)
  if (m) return m[1]
  const seg = p.split('/')[0]
  return seg && runs.value.some((x) => x.name === seg) ? seg : null
}
interface HyperRow {
  key: string
  label: string
  cells: string[]
}
function fmtNum(v: unknown): string {
  return typeof v === 'number' ? String(v) : v == null ? '—' : String(v)
}
const hyperRows = computed<HyperRow[]>(() => {
  const row = (key: string, label: string, cells: string[]): HyperRow => ({ key, label, cells })
  const rs = slotIds.value.map((id) => {
    const r = rollouts.value.find((x) => x.id === id)
    const rn = rolloutRunName(r)
    return runs.value.find((x) => x.name === rn) ?? null
  })
  const cell = (f: (r: M4RunSummary) => string) => rs.map((r) => (r ? f(r) : '—'))
  const reward = rs.map((r) => (r?.hyper.reward ?? null) as Record<string, unknown> | null)
  const rcell = (k: string) => reward.map((w) => (w ? fmtNum(w[k]) : '—'))
  const feats = rs.map((r) => {
    const fp = r?.hyper.feature_probs
    if (!fp) return '—'
    return Object.entries(fp)
      .sort((a, b) => b[1] - a[1])
      .slice(0, 3)
      .map(([k, v]) => `${k}:${v}`)
      .join(' ')
  })
  const drs = rs.map((r) => {
    const dr = (r?.hyper.dr ?? null) as Record<string, unknown> | null
    if (!dr) return '—'
    const on = Object.entries(dr).filter(([, v]) => v != null).map(([k]) => k)
    return on.length ? on.join('+') : '全关'
  })
  return [
    row('run', 'run', cell((r) => r.label || r.name)),
    row('robot', 'robot / steps', cell((r) => `${r.robot} · ${r.steps ? `${(r.steps / 10_000).toFixed(0)}万` : '—'}`)),
    row('seed', 'seed / lr', cell((r) => `${fmtNum(r.hyper.seed)} / ${r.hyper.learning_rate ?? '—'}`)),
    row('lin_frame', 'lin_frame', rcell('lin_frame')),
    row('w_lin', 'w_lin / w_ang', reward.map((w) => (w ? `${fmtNum(w.w_track_lin)} / ${fmtNum(w.w_track_ang)}` : '—'))),
    row('sigma2', 'σ² / ep_steps', reward.map((w) => (w ? `${fmtNum(w.tracking_sigma2)} / ${fmtNum(w.max_ep_steps)}` : '—'))),
    row('wyaw0', 'wyaw 零质量', rcell('cmd_wyaw_zero_p')),
    row('feats', '地形 top3', feats),
    row('dr', 'DR 组', drs),
  ]
})
const hyperCols = computed(() => slotIds.value.map((id, i) => (i === 0 ? `主 ${id.split('/').pop() ?? ''}` : `对比${i}`)))
interface Flag {
  at: number
  color: string
  title: string
}
const flags = computed<Flag[]>(() => {
  const out: Flag[] = []
  slotIds.value.forEach((id, i) => {
    const d = slotDetails.value[i]
    if (!d || !d.rows.length) return
    const res = d.meta?.result
    if (res === 'fall' || res === 'timeout')
      out.push({
        at: d.rows.length - 1,
        color: res === 'fall' ? cssVar('--viz-4') : cssVar('--text-secondary'),
        title: `窗${i} ${id}: ${res}`,
      })
  })
  return out
})

/* —— 窗格 stats 行 —— */
function statsLine(d: M4RolloutDetail | null): string {
  if (!d) return '加载中…'
  const res = d.meta?.result ?? '—'
  const prog = Math.round(((d.meta?.progress as number) ?? 0) * 100)
  const rows = d.rows.length
  return `${d.ckpt} · ${res} · 进度 ${prog}% · ${rows} 帧 @50Hz`
}

/* —— 刀4：在线采集 + 通用回放 —— */
const collecting = ref(false)
async function startCollect() {
  if (collecting.value) return
  collecting.value = true
  try {
    const task = await api.createTask({
      kind: 'm4_collect',
      name: `8ckpt 采集 ${new Date().toLocaleTimeString()}`,
      params: { run: 'runs/m4_ppo_v1', rt_factor: 8, duration_s: 20 },
      tokens: ['gpu'],
      device_id: null,
    })
    ui.push('ok', `采集任务已提交（${task.id.slice(0, 8)}），完成后自动刷新`)
    const deadline = Date.now() + 600_000
    while (Date.now() < deadline) {
      await new Promise((r) => setTimeout(r, 2500))
      const t = await api.getTask(task.id).catch(() => null)
      if (!t || t.status === 'done' || t.status === 'failed' || t.status === 'cancelled') {
        if (t?.status !== 'done') ui.push('err', `采集任务结束：${t?.status ?? '未知'}`)
        break
      }
    }
    detailCache.clear()
    mainId.value = ''
    await loadRollouts()
    await Promise.all(slotIds.value.map((id) => ensureDetail(id)))
  } catch (e) {
    ui.push('err', `采集提交失败：${(e as Error).message}`)
  } finally {
    collecting.value = false
  }
}
async function refreshAll() {
  detailCache.clear()
  mainId.value = ''
  await loadRollouts()
  await loadRuns()
  await Promise.all(slotIds.value.map((id) => ensureDetail(id)))
}
function swapWindows() {
  if (!cmpIds.value.length) return
  const m = mainId.value
  mainId.value = cmpIds.value[0]
  cmpIds.value[0] = m
}

/* —— probe88 排查钩子 —— */
declare global {
  interface Window {
    __p88?: {
      frame: number
      playing: boolean
      speed: number
      tier: DogTier
      mainId: string
      seek: (f: number) => void
      setMain: (id: string) => void
      pickLearn: (x: number) => void
    windows: () => number[]
    canvasCss: () => Array<{ w: number; h: number; cw: number; ch: number }>
    /** 主窗狗调试：关节 i 四元数 + 机体 up 的世界 y 分量（probe88 关节动画/站立断言）。 */
    dogDebug: () => { joint: number[] | null; upY: number }
    /** 票 183:参考件走查面(相机三档/图层/注记/脚注 fps)。 */
    camMode: 'third' | 'free' | 'first'
    focusDog: () => void
    layers: () => Array<{ key: string; on: boolean }>
    notesOpen: boolean
    fps: number
  }
}
}
window.__p88 = {
  get frame() {
    return Math.round(frame.value)
  },
  get playing() {
    return playing.value
  },
  get speed() {
    return speed.value
  },
  get tier() {
    return tier.value
  },
  get mainId() {
    return mainId.value
  },
  seek,
  setMain: (id: string) => {
    mainId.value = id
  },
  pickLearn,
  windows: () => slotDetails.value.map((d) => d?.rows.length ?? 0),
  canvasCss: () =>
    stageEls.value.filter(Boolean).map((el) => {
      const c = el!.querySelector('canvas')!
      return { w: c.clientWidth, h: c.clientHeight, cw: el!.clientWidth, ch: el!.clientHeight }
    }),
  dogDebug: () => {
    const a = wins[0]?.actor
    return { joint: a ? a.debugJoint(4) : null, upY: a ? a.debugUpY() : -1 } // joint 4=FL_thigh(摆动最明显)
  },
  /* 票 183:参考件走查面(相机三档/图层/注记/脚注) */
  get camMode() {
    return camMode.value
  },
  focusDog,
  layers: () => layers.map((l) => ({ key: l.key, on: l.on })),
  get notesOpen() {
    return notesOpen.value
  },
  get fps() {
    return fpsVal.value
  },
}
</script>

<template>
  <div>
    <div class="view-head">
      <h1>机器狗训练回放</h1>
      <span class="view-sub">票88 · ckpt rollout 回放 + 网关任务通用回放 · 并排双窗 + 曲线联动（票86 定案）</span>
      <span style="flex: 1"></span>
      <button class="btn" :disabled="loading" @click="refreshAll">刷新</button>
      <button class="btn" @click="router.push('/dog-teleop')" title="狗端手柄真链路遥操作(票89)">手柄遥操作</button>
      <button class="btn btn-primary" :disabled="collecting" @click="startCollect">
        {{ collecting ? '采集中…' : '跑 8 ckpt 采集' }}
      </button>
    </div>

    <div class="replay-layout layout-collapse">
      <!-- 左：3D N 窗（票 112.2.2 从双窗扩 N 路）+ 运输条 -->
      <div class="replay-left">
        <!-- 票 183:参考件工具行(相机预设+图层开关;页面级 in-flow,非 overlay——N 窗布局无单视口锚点) -->
        <div class="ref-toolbar">
          <span class="rt-group">
            <span class="dim">相机</span>
            <button class="btn-mini" :class="{ on: camMode === 'third' }" @click="onCamMode('third')">跟随</button>
            <button class="btn-mini" :class="{ on: camMode === 'free' }" @click="onCamMode('free')">自由</button>
            <button class="btn-mini" :class="{ on: camMode === 'first' }" @click="onCamMode('first')">第一人称</button>
            <button class="btn-mini" title="注视点回到狗位(自由档跳转不恢复跟随)" @click="focusDog">回到狗</button>
          </span>
          <span class="rt-group">
            <span class="dim">图层</span>
            <label v-for="l in layers" :key="l.key" class="layer-item">
              <input type="checkbox" v-model="l.on" />{{ l.label }}
            </label>
          </span>
        </div>
        <div class="stage-row" :class="{ dense: slotIds.length > 2 }">
          <div v-for="(id, i) in slotIds" :key="id" class="stage-wrap">
            <div :ref="(el) => setStageEl(i, el)" class="stage-box">
              <canvas @pointerdown="onStagePointerDown" @wheel="onStageWheel"></canvas>
              <div class="pane-tag">{{ i === 0 ? `主 · ${id.split('/')[1]}` : `对比${i} · ${id.split('/')[1]}` }}</div>
              <div class="stats-line">{{ statsLine(slotDetails[i]) }}</div>
              <div v-if="i === 0 && tier === 'L3'" class="tilt-overlay">
                <LineChart :series="tiltSeries" :cursor="progCursor" :height="64" x-label="tilt°" />
              </div>
            </div>
          </div>
          <!-- 票 183:口径注记块(右上角可折叠;回放页诚实口径) -->
          <div class="notes-panel" :class="{ collapsed: !notesOpen }" @pointerdown.stop @click.stop @wheel.stop>
            <button class="notes-head" @click="notesOpen = !notesOpen">
              <span>口径注记</span>
              <span class="tag">如实</span>
              <span class="notes-fold">{{ notesOpen ? '▾' : '▸' }}</span>
            </button>
            <ul v-show="notesOpen" class="notes-body">
              <li>数据源=ckpt 采集 rollout + 网关任务产物通用回放(票 88)</li>
              <li>时间轴 0.02s/帧(CTRL_DT 同口径);拖动/单帧步进/倍速</li>
              <li>呈现三档:L1 素体 · L2 +关节 · L3 +接触+tilt 曲线(票 86)</li>
              <li>曲线联动:学习曲线点选=切主 ckpt;progress/步态点选=seek</li>
              <li>跌倒旗标=fall 帧;终点旗 x=10m(v1 env 口径)</li>
            </ul>
          </div>
          <!-- 呈现三档切换器：stage 左下（票86 定案位） -->
          <div class="tier-switch">
            <button
              v-for="t in TIERS"
              :key="t.k"
              :class="{ active: tier === t.k }"
              :title="t.label"
              @click="tier = t.k"
            >
              {{ t.k }}
            </button>
          </div>
        </div>

        <div class="panel transport">
          <div class="tp-row">
            <button class="btn btn-primary tp-play" @click="playing = !playing" :title="playing ? '暂停' : '播放'"><Icon :name="playing ? 'pause' : 'play'" /></button>
            <div class="seg-switch tp-speed">
              <button
                v-for="s in SPEEDS"
                :key="s"
                :class="{ active: speed === s }"
                @click="speed = s"
              >
                {{ s }}x
              </button>
            </div>
            <button class="btn" title="单帧步进 -1" @click="stepFrame(-1)"><Icon name="step-back" /></button>
            <button class="btn" title="单帧步进 +1" @click="stepFrame(1)"><Icon name="step-forward" /></button>
            <span class="tp-time">{{ tPlus }}</span>
            <div class="tp-slider-wrap">
              <input
                class="tp-slider"
                type="range"
                min="0"
                :max="Math.max(0, maxFrames - 1)"
                step="1"
                :value="Math.round(frame)"
                @input="seek(Number(($event.target as HTMLInputElement).value))"
              />
              <span
                v-for="(f, i) in flags"
                :key="i"
                class="tp-flag"
                :style="{ left: `${(f.at / Math.max(1, maxFrames - 1)) * 100}%`, background: f.color }"
                :title="f.title"
              ></span>
            </div>
            <button class="btn" title="主/对比互换" @click="swapWindows"><Icon name="swap" /></button>
          </div>
          <div class="tp-row tp-second">
            <span class="tp-label">主</span>
            <select v-model="mainId" class="form-input tp-select">
              <option v-for="r in rollouts" :key="r.id" :value="r.id">{{ rolloutLabel(r) }}</option>
            </select>
            <div class="ckpt-chips">
              <button
                v-for="r in ckptRollouts"
                :key="r.id"
                :class="{ active: mainId === r.id }"
                :style="mainId === r.id ? { borderColor: rolloutColor(r, rollouts) } : {}"
                @click="mainId = r.id"
              >
                {{ r.ckpt.replace('ckpt_', '').replace(/^0+/, '') || '0' }}
              </button>
            </div>
          </div>
          <div class="tp-row tp-second" v-for="(cid, i) in cmpIds" :key="cid">
            <span class="tp-label">对比{{ i + 1 }}</span>
            <select :value="cid" class="form-input tp-select" @change="setCmp(i, ($event.target as HTMLSelectElement).value)">
              <option v-for="r in rollouts" :key="r.id" :value="r.id">{{ rolloutLabel(r) }}</option>
            </select>
            <button class="btn btn-mini" title="移除此路" @click="removeCmp(i)">×</button>
          </div>
          <div class="tp-row tp-second">
            <button
              class="btn btn-mini"
              :disabled="slotIds.length >= MAX_WINDOWS"
              title="加一路对比窗（最多 6 路）"
              @click="addCmp"
            >
              + 加一路对比
            </button>
            <span class="stat-sub">任何网关任务 run 可回放（刀4 通用）· ckpt chips=快捷切主窗</span>
          </div>
        </div>

        <!-- 票 183:状态脚注条(回放时间轴口径:主窗 ckpt · T+ · 帧 · fps · 播放态;180 形态移植) -->
        <div class="status-strip">
          <span class="chip-ok">主 {{ footCkpt }}</span>
          <span>{{ tPlus }}</span>
          <span>帧 {{ Math.round(frame) }}/{{ footFrames }}</span>
          <span>{{ fpsVal }} fps</span>
          <span :class="playing ? 'chip-ok' : 'dim'">{{ playing ? '播放中' : '已停' }}</span>
          <span class="dim" v-if="camMode !== 'third'">相机={{ camMode === 'free' ? '自由' : '第一人称' }}</span>
        </div>
      </div>

      <!-- 右：常驻曲线分栏（seek 双向联动） -->
      <div class="panel curves-panel">
        <div class="curve-block">
          <div class="curve-title">
            实验管理
            <span class="stat-sub">{{ runs.length }} 个 run · 命名/标签/备注随 run 持久化</span>
          </div>
          <input
            v-model="runsQ"
            class="form-input exp-search"
            placeholder="检索：名称 / 标签 / 备注 / robot / profile…"
          />
          <div class="exp-list">
            <div v-for="r in filteredRuns" :key="`${r.source}/${r.name}`" class="exp-row">
              <div class="exp-main">
                <span class="exp-name mono" :title="r.name">{{ r.label || r.name }}</span>
                <span v-if="r.label" class="stat-sub mono" :title="r.name">{{ r.name }}</span>
                <span class="exp-meta">{{ r.profile }}/{{ r.robot }} · {{ r.steps ? `${(r.steps / 10_000).toFixed(0)}万步` : '—' }} · succ {{ lastSuccess(r) }}</span>
              </div>
              <div class="exp-side">
                <span v-for="t in r.tags" :key="t" class="exp-tag mono">{{ t }}</span>
                <button class="btn btn-mini" title="编辑命名/标签/备注" @click="editNotes(r)">
                  <Icon name="config" />
                </button>
              </div>
              <div v-if="r.note" class="exp-note stat-sub" :title="r.note">{{ r.note }}</div>
              <div v-if="editingNotes?.name === r.name" class="exp-edit">
                <input v-model="editingNotes.label" class="form-input" aria-label="run 命名" placeholder="命名（≤64 字符）" />
                <input v-model="editingNotes.tags" class="form-input" aria-label="run 标签" placeholder="标签（逗号分隔，≤8 个）" />
                <textarea v-model="editingNotes.note" class="form-input exp-note-input" rows="2" aria-label="run 备注" placeholder="备注（≤2000 字符）"></textarea>
                <div class="exp-edit-actions">
                  <button class="btn btn-mini" @click="editingNotes = null">取消</button>
                  <button class="btn btn-mini btn-primary" :disabled="savingNotes" @click="saveNotes">
                    {{ savingNotes ? '保存中…' : '保存' }}
                  </button>
                </div>
              </div>
            </div>
            <div v-if="!filteredRuns.length" class="stat-sub exp-empty">无匹配 run</div>
          </div>
        </div>

        <div class="curve-block">
          <div class="curve-title">
            学习曲线
            <select v-model="runName" class="form-input curve-run">
              <option v-for="r in runs" :key="r.name" :value="r.name">
                {{ r.name }}（{{ r.profile }}/{{ r.robot }}）
              </option>
            </select>
          </div>
          <div class="legend">
            <span><i style="background: var(--viz-5)"></i>成功率</span>
            <span><i style="background: var(--viz-4)"></i>跌倒率</span>
            <span><i style="background: var(--viz-3)"></i>进度</span>
            <span class="stat-sub">点曲线切主 ckpt（竖刻度=ckpt）</span>
          </div>
          <LineChart :series="learnSeries" :marks="ckptMarks" :height="130" x-label="训练 t/s" @pick="pickLearn" />
        </div>

        <div class="curve-block">
          <div class="curve-title">
            超参对照 · {{ slotIds.length }} 路
            <span class="stat-sub">train_meta.json 权威来源（票 111）</span>
          </div>
          <div class="hyper-table-wrap">
            <table class="hyper-table mono">
              <thead>
                <tr>
                  <th></th>
                  <th v-for="(c, i) in hyperCols" :key="i">{{ c }}</th>
                </tr>
              </thead>
              <tbody>
                <tr v-for="row in hyperRows" :key="row.key">
                  <td class="hyper-key">{{ row.label }}</td>
                  <td v-for="(cell, i) in row.cells" :key="i">{{ cell }}</td>
                </tr>
              </tbody>
            </table>
          </div>
        </div>

        <div class="curve-block">
          <div class="curve-title">progress(t) 线族 · 8 ckpt</div>
          <div class="legend">
            <span v-for="r in ckptRollouts" :key="r.id">
              <i :style="{ background: rolloutColor(r, rollouts) }"></i>{{ r.ckpt.replace('ckpt_', '').replace(/^0+/, '') }}
            </span>
            <span class="stat-sub">点选=回放 seek · 虚实线交替（重叠段=同值 100%）</span>
          </div>
          <LineChart :series="progSeries" :cursor="progCursor" :height="120" :y-min="0" :y-max="1" x-label="t/s" @pick="pickSeek" />
        </div>

        <div class="curve-block">
          <div class="curve-title">步态图 · 主窗四足接触节律</div>
          <div class="legend">
            <!-- 票 108 P1-11：图例悬停=聚焦对应足（非聚焦线降透明） -->
            <span
              v-for="leg in GAIT_LEGS"
              :key="leg.label"
              class="legend-toggle"
              :class="{ on: gaitFocus === leg.series }"
              @mouseenter="gaitFocus = leg.series"
              @mouseleave="gaitFocus = ''"
            ><i :style="{ background: `var(${leg.color})` }"></i>{{ leg.label }}</span>
            <span class="stat-sub">悬停图例=高亮该足 · 滚轮缩放/双击复位 · 悬停读数 · 点选=seek · 跌倒红带</span>
          </div>
          <LineChart
            :series="gaitSeries"
            :bands="gaitBands"
            :cursor="progCursor"
            :height="96"
            :y-min="-0.1"
            :y-max="1.1"
            x-label="t/s"
            zoom
            tooltip
            :focus="gaitFocus || null"
            @pick="pickSeek"
          />
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.replay-layout {
  display: grid;
  grid-template-columns: 1fr 400px;
  gap: 16px;
  align-items: start;
}
.stage-row {
  position: relative;
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 10px;
}
/* 票 112.2.2：>2 路时窗高收紧（两列布局不变，行数=ceil(N/2)） */
.stage-row.dense .stage-box {
  height: 280px;
}
.stage-wrap {
  position: relative;
}
.stage-box {
  position: relative;
  height: 400px;
  border: 1px solid var(--border);
  background: var(--bg-canvas);
  overflow: hidden;
}
.stage-box canvas {
  display: block;
  width: 100%;
  height: 100%;
}
.pane-tag {
  position: absolute;
  left: 10px;
  top: 10px;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  background: var(--overlay);
  border: 1px solid var(--border);
  padding: 2px 8px;
  pointer-events: none;
}
.stats-line {
  position: absolute;
  left: 10px;
  top: 36px;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  pointer-events: none;
}
.tier-switch {
  position: absolute;
  left: 10px;
  bottom: 10px;
  display: flex;
  gap: 4px;
  z-index: 5;
}
.tier-switch button {
  background: var(--overlay);
  border: 1px solid var(--border);
  color: var(--text-secondary);
  font-family: var(--mono);
  font-size: 12px;
  padding: 3px 8px;
  cursor: pointer;
}
.tier-switch button.active {
  color: var(--accent-text);
  border-color: var(--accent-text);
}
.tilt-overlay {
  position: absolute;
  right: 8px;
  bottom: 8px;
  width: 180px;
  background: rgba(16, 20, 24, 0.72);
  border: 1px solid var(--border);
  pointer-events: none;
}
.transport {
  margin-top: 10px;
  padding: 10px 12px;
}
.tp-row {
  display: flex;
  align-items: center;
  gap: 8px;
}
.tp-row + .tp-row {
  margin-top: 8px;
}
.tp-play {
  min-width: 40px;
}
.tp-speed {
  display: flex;
}
.tp-speed button {
  background: transparent;
  border: 1px solid var(--border);
  color: var(--text-secondary);
  font-size: 12px;
  font-family: var(--mono);
  padding: 3px 7px;
  cursor: pointer;
}
.tp-speed button.active {
  color: var(--accent-text);
  border-color: var(--accent-text);
}
.tp-time {
  font-family: var(--mono);
  font-size: 14px;
  color: var(--accent-text);
  min-width: 70px;
  text-align: center;
}
.tp-slider-wrap {
  position: relative;
  flex: 1;
  display: flex;
  align-items: center;
}
.tp-slider {
  width: 100%;
  accent-color: var(--accent-text);
}
.tp-flag {
  position: absolute;
  top: -4px;
  width: 4px;
  height: 6px;
  transform: translateX(-2px);
  pointer-events: auto;
}
.tp-label {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  width: 28px;
}
.tp-select {
  width: 200px;
  font-size: 12px;
}
.ckpt-chips {
  display: flex;
  gap: 4px;
  flex-wrap: wrap;
}
.ckpt-chips button {
  background: transparent;
  border: 1px solid var(--border);
  color: var(--text-secondary);
  font-family: var(--mono);
  font-size: 12px;
  padding: 2px 7px;
  cursor: pointer;
}
.ckpt-chips button.active {
  color: var(--accent-text);
}
.curves-panel {
  padding: 12px;
  max-height: 640px;
  overflow-y: auto;
}
.curve-block {
  margin-bottom: 14px;
  padding-bottom: 10px;
  border-bottom: 1px solid var(--border-subtle);
}
.curve-block:last-child {
  border-bottom: none;
}
.curve-title {
  font-size: 12px;
  font-family: var(--mono);
  text-transform: uppercase;
  letter-spacing: 1px;
  color: var(--text-secondary);
  margin-bottom: 6px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.curve-run {
  width: 210px;
  font-size: 12px;
}
.legend {
  display: flex;
  gap: 10px;
  align-items: center;
  flex-wrap: wrap;
  margin-bottom: 4px;
  font-size: 12px;
  color: var(--text-secondary);
}
.legend i {
  display: inline-block;
  width: 8px;
  height: 8px;
  margin-right: 3px;
}
/* 票 108 P1-11：步态图图例悬停态（聚焦该足时强调色点亮） */
.legend-toggle { cursor: default; border-bottom: 1px dashed transparent; }
.legend-toggle.on { color: var(--text-primary); border-bottom-color: currentColor; }
.legend-toggle.on i { outline: 1px solid var(--border-strong); }
/* 票 112.2.1 实验管理 */
.btn-mini {
  font-size: 11px;
  padding: 2px 7px;
}
.exp-search {
  width: 100%;
  font-size: 12px;
  margin-bottom: 8px;
}
.exp-list {
  max-height: 220px;
  overflow-y: auto;
}
.exp-row {
  padding: 5px 6px;
  border: 1px solid var(--border-subtle);
  margin-bottom: 4px;
}
.exp-main {
  display: flex;
  align-items: baseline;
  gap: 8px;
  flex-wrap: wrap;
}
.exp-name {
  color: var(--accent-text);
  font-size: 12px;
}
.exp-meta {
  font-size: 11px;
  color: var(--text-secondary);
  font-family: var(--mono);
}
.exp-side {
  display: flex;
  align-items: center;
  gap: 4px;
  margin-top: 2px;
}
.exp-tag {
  font-size: 10px;
  color: var(--text-secondary);
  border: 1px solid var(--border);
  padding: 0 5px;
}
.exp-note {
  margin-top: 2px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  font-size: 11px;
}
.exp-edit {
  display: flex;
  flex-direction: column;
  gap: 4px;
  margin-top: 6px;
}
.exp-edit .form-input {
  font-size: 12px;
}
.exp-note-input {
  resize: vertical;
}
.exp-edit-actions {
  display: flex;
  justify-content: flex-end;
  gap: 6px;
}
.exp-empty {
  padding: 8px;
  text-align: center;
}
/* 票 112.2.2 超参对照表 */
.hyper-table-wrap {
  overflow-x: auto;
}
.hyper-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 11px;
}
.hyper-table th,
.hyper-table td {
  border: 1px solid var(--border-subtle);
  padding: 3px 6px;
  text-align: left;
  white-space: nowrap;
}
.hyper-table th {
  color: var(--accent-text);
  font-weight: 400;
}
.hyper-key {
  color: var(--text-secondary);
}

/* —— 票 183:参考件四件(形态移植自 DogPatrolView 180 刀 2;页面语义逐页改写) —— */
.ref-toolbar {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px 16px;
  padding: 4px 10px;
  margin-bottom: 6px;
  background: rgba(13, 15, 18, 0.55);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
  font-size: 11px;
  color: var(--text-secondary);
}

.rt-group {
  display: flex;
  align-items: center;
  gap: 5px;
}

.rt-group .dim {
  color: var(--text-muted);
}

.btn-mini {
  background: transparent;
  border: 1px solid var(--line-soft);
  color: var(--text-secondary);
  font-size: 11px;
  padding: 2px 8px;
  cursor: pointer;
  white-space: nowrap;
}

.btn-mini.on {
  color: var(--warn, #e8b74a);
  border-color: currentColor;
}

.layer-item {
  display: flex;
  align-items: center;
  gap: 3px;
  cursor: pointer;
  user-select: none;
}

.layer-item input {
  accent-color: var(--warn, #e8b74a);
}

.stage-row {
  position: relative;
}

.notes-panel {
  position: absolute;
  top: 10px;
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

.status-strip {
  display: flex;
  align-items: center;
  gap: 14px;
  padding: 3px 12px;
  margin-top: 6px;
  font-size: 11px;
  font-family: var(--mono, monospace);
  color: var(--text-secondary);
  background: rgba(13, 15, 18, 0.82);
  border: 1px solid var(--line-soft);
  border-radius: 2px;
}

.status-strip .chip-ok {
  color: #7ee2a8;
}
</style>

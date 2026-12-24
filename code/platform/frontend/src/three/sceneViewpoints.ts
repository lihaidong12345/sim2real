import * as THREE from 'three'
import { TOKEN } from '@/three/palette'

/**
 * 场景观察点（scene viewpoint，票84）：场景级静态视点标注（meta.viewpoints），
 * 供预览/回放/监控节点导航与双击聚焦。与航线拍摄点（route viewpoint）同族分立——
 * 前者属于场景资产（本模块），后者属于航线任务。
 * position_enu = 场景局部系（x=east / y=north / z=up，米，同 flight_plan 口径）；
 * 平台系为 y-up，落位经场景装载矩阵（RotX(−90°) 居中落地链）变换。
 * v1.2（用户 Sketchfab 截图对质）：可选 camera_enu/target_enu 显式机位——命中则
 * fly-to 直取该机位（target_enu 为 orbit 中心），缺省回退「视点+当前视线方位退距」。
 */

export interface SceneViewpoint {
  name: string
  position: [number, number, number]
  camera?: [number, number, number]
  target?: [number, number, number]
  note?: string
}

type Enu = [number, number, number]

/** meta 里可选 ENU 三元组字段校验（缺/形状不符返回 undefined）。 */
function optEnu(o: Record<string, unknown>, key: string): Enu | undefined {
  const p = o[key]
  if (!Array.isArray(p) || p.length !== 3) return undefined
  if (p.some((n) => typeof n !== 'number' || !Number.isFinite(n))) return undefined
  return [p[0], p[1], p[2]]
}

/** meta.viewpoints → 观察点列表（缺字段/形状不符返回空，自产场景零波及）。 */
export function viewpointsFromMeta(meta: unknown): SceneViewpoint[] {
  const raw = (meta as { viewpoints?: unknown } | null | undefined)?.viewpoints
  if (!Array.isArray(raw)) return []
  const out: SceneViewpoint[] = []
  for (const v of raw) {
    if (!v || typeof v !== 'object') continue
    const o = v as Record<string, unknown>
    if (typeof o.name !== 'string' || !Array.isArray(o.position_enu)) continue
    const p = o.position_enu
    if (p.length !== 3 || p.some((n) => typeof n !== 'number' || !Number.isFinite(n))) continue
    // 显式机位:两个都合法才生效(单缺=回退旧行为,防半套数据)
    const camera = optEnu(o, 'camera_enu')
    const target = camera ? optEnu(o, 'target_enu') : undefined
    out.push({
      name: o.name,
      position: [p[0], p[1], p[2]],
      camera,
      target,
      note: typeof o.note === 'string' ? o.note : undefined,
    })
  }
  return out
}

/** 场景系点(ENU z-up)→ 平台系世界点。模型装载矩阵(RotX(−90°)立起+居中落地)本身就
 *  是「场景系→平台系」的变换,ENU 原值入矩阵即可;**勿再手动换轴**(双改=RotX 翻转两次,
 *  实锤:y 落到 −z_enu 地下,probe84d 数值对质抓出)。无矩阵时(未装载)手动换轴兜底。 */
export function enuToWorld(p: Enu, modelMatrix: THREE.Matrix4 | null | undefined): THREE.Vector3 {
  const v = new THREE.Vector3(p[0], p[1], p[2])
  if (modelMatrix) {
    v.applyMatrix4(modelMatrix)
  } else {
    v.set(v.x, v.z, -v.y)
  }
  return v
}

export function viewpointWorld(v: SceneViewpoint, modelMatrix: THREE.Matrix4 | null | undefined): THREE.Vector3 {
  return enuToWorld(v.position, modelMatrix)
}

/** 编号圆点 sprite 画布（节点上屏标注;Sketchfab 风格:深色圆+白环+白号码,拾取用 userData.index）。 */
function markerTexture(index: number, name: string): THREE.CanvasTexture {
  const S = 128
  const cv = document.createElement('canvas')
  cv.width = cv.height = S
  const g = cv.getContext('2d')!
  g.beginPath()
  g.arc(S / 2, S / 2, 40, 0, Math.PI * 2)
  g.fillStyle = 'rgba(32, 32, 32, 0.88)'
  g.fill()
  g.lineWidth = 5
  g.strokeStyle = 'rgba(255, 255, 255, 0.85)'
  g.stroke()
  g.fillStyle = TOKEN.textOnAccent
  g.font = 'bold 46px sans-serif'
  g.textAlign = 'center'
  g.textBaseline = 'middle'
  g.fillText(String(index + 1), S / 2, S / 2 + 2)
  const tex = new THREE.CanvasTexture(cv)
  tex.colorSpace = THREE.SRGBColorSpace
  tex.name = name
  return tex
}

/** 观察点节点组（编号 sprite,恒朝相机;userData.index 供画布拾取→fly-to）。 */
export function buildViewpointMarkers(
  vps: SceneViewpoint[],
  modelMatrix: THREE.Matrix4 | null | undefined,
): THREE.Group {
  const group = new THREE.Group()
  group.name = 'scene_viewpoints'
  vps.forEach((v, i) => {
    const sp = new THREE.Sprite(
      new THREE.SpriteMaterial({ map: markerTexture(i, v.name), depthTest: false, transparent: true }),
    )
    sp.position.copy(viewpointWorld(v, modelMatrix))
    const scale = 1.6
    sp.scale.set(scale, scale, 1)
    sp.renderOrder = 10
    sp.userData.viewpointIndex = i
    sp.name = `viewpoint_${i}`
    group.add(sp)
  })
  return group
}

/** 票84 v1.2:节点 sprite 屏幕等比缩放(Sketchfab 手感)——世界尺寸随视距走,
 *  近看≈0.8m 不挡视线,全景 100m+ 仍可点。每帧由视图层调用(节点仅 5 个,开销可忽略)。
 *  票92:opts 可调档——编辑器(kannonzaki 等大场景全景视距 ~250m,0.032 系数下编号牌
 *  直径 8m 遮航线)传小档,监控/回放缺省维持原手感。 */
export interface MarkerScaleOpts {
  coef: number
  min: number
  max: number
}

const DEFAULT_MARKER_SCALE: MarkerScaleOpts = { coef: 0.032, min: 0.8, max: 40 }

export function updateMarkerScale(
  group: THREE.Group | null,
  camera: THREE.Camera | null | undefined,
  opts: MarkerScaleOpts = DEFAULT_MARKER_SCALE,
): void {
  if (!group || !camera) return
  for (const child of group.children) {
    const dist = camera.position.distanceTo(child.position)
    const s = THREE.MathUtils.clamp(dist * opts.coef, opts.min, opts.max)
    child.scale.set(s, s, 1)
  }
}

/** 原位自转 pivot 前探距离(米):orbit 中心=机位沿视线前探 ε,旋转半径≈0——
 *  Sketchfab 手感:到达点位后拖拽=原地转视角,位置不动(ε 过大=绕远点大幅平移,
 *  隧道内会甩出模型;用户 2026-10-01 实测反馈)。ε 同时是滚轮向前的余量下界。 */
const VIEWPOINT_PIVOT_EPS_M = 0.4

/** 票84:fly-to 机位。显式机位(camera_enu+target_enu,v1.2)=直取该 pose;orbit 中心=
 *  机位沿视线前探 ε(原位自转,target_enu 只定视线方向)——用户截图对质:隧道内/洞内
 *  视角必须落在模型内部,按当前视线退距会飞到模型外;旋转绕远点会甩出模型。
 *  缺省回退:target=视点;方位保留用户视线方位,俯仰钳到 [25°,60°]
 *  (缺省陡俯视 preset 原样保留俯仰会得到「正下方草地」,斜视结构才可读)。
 *  dist 由调用方给(预览=按 bbox span,回放/监控=按当前视距,统一钳外层)。 */
export function viewpointFlyPose(
  v: SceneViewpoint,
  modelMatrix: THREE.Matrix4 | null | undefined,
  camPos: THREE.Vector3,
  camTarget: THREE.Vector3,
  dist: number,
): { target: THREE.Vector3; position: THREE.Vector3 } {
  if (v.camera && v.target) {
    const position = enuToWorld(v.camera, modelMatrix)
    const aim = enuToWorld(v.target, modelMatrix)
    const fwd = aim.sub(position)
    if (fwd.lengthSq() < 1e-9) fwd.set(1, 0, 0)
    fwd.normalize()
    return { target: position.clone().addScaledVector(fwd, VIEWPOINT_PIVOT_EPS_M), position }
  }
  const target = viewpointWorld(v, modelMatrix)
  const dir = camPos.clone().sub(camTarget)
  if (dir.lengthSq() < 1e-6) dir.set(1, 0.6, 1)
  const horiz = Math.max(Math.hypot(dir.x, dir.z), 1e-6)
  const el = Math.atan2(dir.y, horiz)
  const el2 = THREE.MathUtils.clamp(el, (25 * Math.PI) / 180, (50 * Math.PI) / 180)
  const dir2 = new THREE.Vector3(
    (dir.x / horiz) * Math.cos(el2),
    Math.sin(el2),
    (dir.z / horiz) * Math.cos(el2),
  ).normalize()
  return { target, position: target.clone().addScaledVector(dir2, dist) }
}

/** 原位自转 pivot(≈机位)半径小于手感 minDistance:放宽下限防 OrbitControls.update
 *  把机位弹回 minDistance 外(落地瞬间跳位);maxDistance 维持防拉回(全景视距可超帽)。
 *  fly-to 调用点统一接。 */
export function relaxOrbitRange(
  ctl: { minDistance: number; maxDistance: number } | null | undefined,
  pose: { target: THREE.Vector3; position: THREE.Vector3 },
): void {
  if (!ctl) return
  const d = pose.position.distanceTo(pose.target)
  if (d < 2) ctl.minDistance = Math.min(ctl.minDistance, Math.max(0.15, d * 0.3))
  ctl.maxDistance = Math.max(ctl.maxDistance, d * 1.25)
}

export interface TravelScrollState {
  camera: THREE.PerspectiveCamera
  controls: { target: THREE.Vector3; minDistance: number; maxDistance: number }
  /** 场景包围盒(平台系):行程步长自适应基准;null=无(恒定下限步长)。 */
  bounds: THREE.Box3 | null
}

/** 行程步长:0.15×(到场景包围盒距离),钳 [0.9,60]——贴近结构=步行,远景=飞跃;
 *  包围盒内(贴着结构)取下限。 */
function travelStep(pos: THREE.Vector3, bounds: THREE.Box3 | null): number {
  if (!bounds) return 0.9
  const cp = new THREE.Vector3(
    THREE.MathUtils.clamp(pos.x, bounds.min.x, bounds.max.x),
    THREE.MathUtils.clamp(pos.y, bounds.min.y, bounds.max.y),
    THREE.MathUtils.clamp(pos.z, bounds.min.z, bounds.max.z),
  )
  return THREE.MathUtils.clamp(cp.distanceTo(pos) * 0.15, 0.9, 60)
}

/** 票84b:行程滚轮(Sketchfab 手感,replica/走廊视图共用)。原位自转 pivot(≈机位)下
 *  OrbitControls dolly 只能改「到 pivot 的半径」:前进被 minDistance 顶死、步长按半径
 *  比例(0.4m 半径≈2cm/格)形同停摆(用户实测:炮台院滚不进去且速度慢)。滚轮改为:
 *  - 远场(半径>阈值):朝 target 定比 dolly(每格 ±8%,受 min/max 钳)——保留逼近主体手感;
 *  - 近场/原位:**沿视线平移**(相机+orbit 中心同移,穿墙允许,与 Sketchfab 同)。
 *  get() 每次滚轮现取状态,返回 null=本事件不处理。安装即禁用原生 zoom(触摸双指缩放
 *  随之停用);返回解绑函数。 */
export function installTravelScroll(
  dom: HTMLElement,
  controls: { enableZoom: boolean },
  get: () => TravelScrollState | null,
): () => void {
  controls.enableZoom = false
  const onWheel = (e: WheelEvent) => {
    const st = get()
    if (!st) return
    e.preventDefault()
    // 行程量归一:鼠标一格 ≈100;触控板小增量按比例缩;Firefox 行模式 ×33
    const dy = (e.deltaMode === 1 ? e.deltaY * 33 : e.deltaY) || 0
    const notches = THREE.MathUtils.clamp(Math.abs(dy) / 100, 0.05, 4)
    const fwd = e.deltaY < 0 ? 1 : -1 // 上滚=前进(Sketchfab 同)
    const dir = st.camera.getWorldDirection(new THREE.Vector3())
    const offset = st.camera.position.clone().sub(st.controls.target)
    const radius = offset.length()
    const threshold = Math.max(2, st.controls.minDistance * 1.1)
    if (radius > threshold) {
      // 远场:定比 dolly(逼近主体,半径收敛;钳 min/max)
      const nextR = THREE.MathUtils.clamp(radius * (1 - 0.08 * notches * fwd), st.controls.minDistance, st.controls.maxDistance)
      st.camera.position.copy(st.controls.target).addScaledVector(offset.normalize(), nextR)
      return
    }
    // 近场/原位:行程平移(相机+orbit 中心同移)
    const mv = dir.multiplyScalar(fwd * travelStep(st.camera.position, st.bounds) * notches)
    if (st.bounds) {
      const c = st.bounds.getCenter(new THREE.Vector3())
      const limit = st.bounds.getSize(new THREE.Vector3()).length() * 1.6
      if (st.camera.position.clone().add(mv).distanceTo(c) > limit) return
    }
    st.camera.position.add(mv)
    st.controls.target.add(mv)
  }
  dom.addEventListener('wheel', onWheel, { passive: false })
  return () => dom.removeEventListener('wheel', onWheel)
}

/** 票84：相机 tween（fly-to/双击聚焦共用;smoothstep 缓动,期间每帧覆写 target+position）。
 *  挂到视图帧循环;重复调用以最新意图为准（装载序号语义同视图层）。 */
export function makeCameraTween(view: {
  camera: { value?: { position: THREE.Vector3 } }
  controls: { value?: { target: THREE.Vector3 } }
  onFrame: (cb: (dt: number) => void) => void
}): (toTarget: THREE.Vector3, toPos: THREE.Vector3, dur?: number) => void {
  let st: { t: number; dur: number; ft: THREE.Vector3; tt: THREE.Vector3; fp: THREE.Vector3; tp: THREE.Vector3 } | null = null
  view.onFrame((dt) => {
    if (!st) return
    st.t += dt
    const k = Math.min(1, st.t / st.dur)
    const e = k * k * (3 - 2 * k)
    const ctl = view.controls.value
    const cam = view.camera.value
    if (!ctl || !cam) {
      st = null
      return
    }
    ctl.target.lerpVectors(st.ft, st.tt, e)
    cam.position.lerpVectors(st.fp, st.tp, e)
    if (k >= 1) st = null
  })
  return (toTarget, toPos, dur = 0.9) => {
    const ctl = view.controls.value
    const cam = view.camera.value
    if (!ctl || !cam) return
    st = { t: 0, dur, ft: ctl.target.clone(), tt: toTarget.clone(), fp: cam.position.clone(), tp: toPos.clone() }
  }
}

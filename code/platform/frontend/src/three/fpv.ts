import * as THREE from 'three'

/**
 * 第一人称视角驱动（票据 15，参考 调研7.md「状态驱动数字孪生」路线）。
 * v1 trace 无姿态字段（t_s/phase/lat/lon/rel_alt/mission_seq），朝向由轨迹航向推算，
 * 近似口径：巡航段机身对齐航迹，低速段保持末次航向。
 */

/** 航向推算：平滑水平航向向量 + 俯视偏差的观察目标点。 */
export class TrackHeading {
  private prev: THREE.Vector3 | null = null
  private dir = new THREE.Vector3(0, 0, -1) // 初始朝 -N（走廊巡检主方向）
  private readonly tmp = new THREE.Vector3()
  private pitch = 0 // 平滑爬升角（rad）；票34：机体俯仰呈现与 FPV 航向同源推算
  private static readonly PITCH_MAX = THREE.MathUtils.degToRad(20)

  /** 每个遥测样本调用（scene 坐标）。dt 秒。 */
  push(pos: THREE.Vector3, dt: number) {
    if (this.prev && dt > 1e-4) {
      this.tmp.copy(pos).sub(this.prev)
      const vRate = this.tmp.y / dt
      this.tmp.y = 0
      const speed = this.tmp.length() / dt
      if (speed > 0.25) {
        this.tmp.divideScalar(this.tmp.length())
        // 指数平滑：约 0.3s 收敛，抖动不传到画面
        this.dir.lerp(this.tmp, 1 - Math.exp(-3 * dt)).normalize()
        const p = Math.atan2(vRate, speed)
        this.pitch += (THREE.MathUtils.clamp(p, -TrackHeading.PITCH_MAX, TrackHeading.PITCH_MAX) - this.pitch) * (1 - Math.exp(-3 * dt))
      } else {
        this.pitch *= Math.exp(-3 * dt) // 低速段俯仰回平，与航向保持口径一致
      }
    }
    this.prev = this.prev ? this.prev.copy(pos) : pos.clone()
  }

  reset(pos: THREE.Vector3) {
    this.prev = pos.clone()
    this.pitch = 0
  }

  /** 爬升俯仰（rad，正=机头上仰）；由轨迹垂直/水平速率推算，限 ±20°。 */
  pitchRad(): number {
    return this.pitch
  }

  /** FPV 观察目标点：前方 4m + 随高度的前下俯（看得见地面走廊，不像朝天望）。 */
  lookTarget(pos: THREE.Vector3, out = new THREE.Vector3()): THREE.Vector3 {
    out.copy(pos).addScaledVector(this.dir, 4)
    out.y -= THREE.MathUtils.clamp(pos.y * 0.14, 0.6, 4.5)
    return out
  }

  /** 航向角（deg，0=北=-Z，顺时针），HUD 用。 */
  headingDeg(): number {
    const deg = THREE.MathUtils.radToDeg(Math.atan2(this.dir.x, -this.dir.z))
    return (deg + 360) % 360
  }
}

/**
 * Replica 演示航线：恒速闭环巡航（界面标注"演示"，非真实任务）。
 * 按资产包围盒自动选形态（票54 三档）：小资产=外围绕行；室内/中景=内缩矩形巡航；
 * 户外大场景（span≥80m，mill19 span≈400m）=越顶环航——室内常量在巨场景=贴地 1.7m、
 * 1m/s 爬 400m 长边（手感灾难实测），故高度/速度/半径全按跨度比例。
 */
export class DemoPilot {
  private curve: THREE.CatmullRomCurve3
  private u = 0
  private readonly speed: number
  private readonly length: number
  private readonly lookCenter: THREE.Vector3 | null
  private readonly tmp = new THREE.Vector3()
  private readonly tmpDir = new THREE.Vector3()

  constructor(bbox: THREE.Box3) {
    const size = bbox.getSize(new THREE.Vector3())
    const span = Math.max(size.x, size.z)
    const pts: THREE.Vector3[] = []

    if (span >= 80) {
      // 票54 户外大场景环航：绕 bbox 中心圆环，越楼顶、注视楼体中部
      const cx = (bbox.min.x + bbox.max.x) / 2
      const cz = (bbox.min.z + bbox.max.z) / 2
      const radius = span * 0.33 // 留在 splat 覆盖内（刀3B 覆盖半径 200m）
      const height = THREE.MathUtils.clamp(size.y * 1.1, 20, 45)
      const n = 12
      for (let i = 0; i < n; i++) {
        const a = (i / n) * Math.PI * 2
        pts.push(new THREE.Vector3(cx + Math.cos(a) * radius, height, cz + Math.sin(a) * radius))
      }
      this.speed = THREE.MathUtils.clamp(span / 40, 4, 12) // mill19：10m/s，一圈 ≈83s
      this.lookCenter = new THREE.Vector3(cx, Math.min(size.y * 0.4, 14), cz)
    } else if (span >= 3.5) {
      // 室内矩形软闭环（真实房间即走此模式）：四角 + 四边中点，catmullrom 圆滑转弯
      // 内缩量按跨度自适应：既贴墙留净空，小房间也不缩成一点
      const height = THREE.MathUtils.clamp(size.y * 0.55, 1.2, 1.7)
      const inset = THREE.MathUtils.clamp(span * 0.22, 0.8, 1.5)
      const x0 = bbox.min.x + inset
      const x1 = bbox.max.x - inset
      const z0 = bbox.min.z + inset
      const z1 = bbox.max.z - inset
      const mx = (x0 + x1) / 2
      const mz = (z0 + z1) / 2
      pts.push(
        new THREE.Vector3(x0, height, z0),
        new THREE.Vector3(mx, height, z0),
        new THREE.Vector3(x1, height, z0),
        new THREE.Vector3(x1, height, mz),
        new THREE.Vector3(x1, height, z1),
        new THREE.Vector3(mx, height, z1),
        new THREE.Vector3(x0, height, z1),
        new THREE.Vector3(x0, height, mz),
      )
      this.speed = 1.0
      this.lookCenter = null
    } else {
      // 外围绕行：圆形轨迹，高度取资产中部
      const radius = span / 2 + 1.4
      const height = THREE.MathUtils.clamp(size.y * 0.45, 1.1, 1.8)
      for (let i = 0; i < 10; i++) {
        const a = (i / 10) * Math.PI * 2
        pts.push(new THREE.Vector3(Math.cos(a) * radius, height, Math.sin(a) * radius))
      }
      this.speed = 0.7
      this.lookCenter = new THREE.Vector3(0, height * 0.55, 0)
    }

    this.curve = new THREE.CatmullRomCurve3(pts, true, 'catmullrom', 0.6)
    this.length = this.curve.getLength()
  }

  advance(dt: number) {
    this.u = (this.u + (this.speed * dt) / this.length) % 1
  }

  /** 当前位置（同时用于机体标记与轨迹线）。 */
  position(out = new THREE.Vector3()): THREE.Vector3 {
    return this.curve.getPointAt(this.u, out)
  }

  /** 前向单位向量（样条切线，天然平滑）。 */
  forward(out = new THREE.Vector3()): THREE.Vector3 {
    return this.curve.getTangentAt(this.u, out)
  }

  /** FPV 观察目标点：绕行模式注视资产中部；室内模式前方 + 轻微下俯。 */
  lookTarget(pos: THREE.Vector3, out = new THREE.Vector3()): THREE.Vector3 {
    if (this.lookCenter) return out.copy(this.lookCenter)
    this.forward(this.tmp)
    out.copy(pos).addScaledVector(this.tmp, 3)
    out.y = pos.y - 0.7
    return out
  }

  get speedMps(): number {
    return this.speed
  }

  /** 航向角（deg，0=北=-Z，顺时针），HUD 用；与 TrackHeading.headingDeg 同一口径。 */
  headingDeg(): number {
    this.forward(this.tmpDir)
    const deg = THREE.MathUtils.radToDeg(Math.atan2(this.tmpDir.x, -this.tmpDir.z))
    return (deg + 360) % 360
  }
}

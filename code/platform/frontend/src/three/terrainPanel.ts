/**
 * 票 173 · 巡检雷达页点云三维地形图面板(俯视高程栅格,MVP)。
 * - 数据源=既有 /ws/patrol cloud 帧(b64 int16 cm,世界系 ENU 全量累积快照,1Hz)
 *   ——整帧重建俯视高程栅格,零后端改动;
 * - 高度配色=主视口 pointColor 同一函数(0~3m 青→暖白,单源导出);
 * - 双模式:结构=max-z(DSM,墙体/结构顶)/地面=min-z(DTM,可行走面直觉);
 * - 票 180:呈现升级=自适应对比度(鲁棒 p5~p95)+坡向明暗(hillshade),固定档保留
 *   (主视口 heightColor 不动=票 118 口径;ramp 单源同函数);
 * - 诚实口径:已知位姿建图(非 SLAM);单层 2D 传感器形态,高程带受限
 *   (票 169 Q2:单层 z p5-p95 0.18m/立面格 0%,多线才有最低 3D 表达)。
 */

/** 高度分层配色 ramp:0→1 青→暖白(直觉区分地面杂波与墙体/结构;主视口点云与地形面板共用)。
 *  票 180:ramp 与「z→t 映射」拆分——heightColor 保持固定 0~3m(票 118 主视口口径不变),
 *  地形面板可换自适应映射(鲁棒 p5~p95 拉伸),配色字面同源不双实现。
 *  票 185:2.5D 斜射呈现档(painter 算法高度挤出)复用同一 ramp/明暗/自适应映射。
 *  票 185 余量刀(调研19):地形面板配色拆 terrainRamp 三停地形色带(主视口 118
 *  冻结不动)+精细档(0.10m 格+2 次生效阈值,帽 460)+空格/欠命中格透底。 */
function rampColor(t: number, out: [number, number, number]): void {
  const u = Math.min(1, Math.max(0, t))
  out[0] = 0.35 + 0.55 * u
  out[1] = 0.95 - 0.25 * u
  out[2] = 0.65 - 0.25 * u
}

/** 票 185 余量刀(调研19 一-3):地形面板专用地形色带——三停连续渐变
 *  低=深绿 #1F5F30 → 中=浅绿 #86C97E → 高=暖黄 #E2D38F(替代单停青→暖白,
 *  高度过渡更自然)。主视口 heightColor 保持 rampColor(票 118 冻结口径):
 *  两 ramp 并存=调研19 点名拆分(主视口点云语义≠地形面板地形语义),非重复实现。 */
const TERRAIN_RAMP: Array<[number, number, number]> = [
  [0x1f / 255, 0x5f / 255, 0x30 / 255],
  [0x86 / 255, 0xc9 / 255, 0x7e / 255],
  [0xe2 / 255, 0xd3 / 255, 0x8f / 255],
]

/** 地形面板配色(2D/2.5D 两档共用;分段线性,停点逐位落 TERRAIN_RAMP 字面)。 */
function terrainRamp(t: number, out: [number, number, number]): void {
  const u = Math.min(1, Math.max(0, t)) * (TERRAIN_RAMP.length - 1)
  const i = Math.min(TERRAIN_RAMP.length - 2, Math.floor(u))
  const f = u - i
  const a = TERRAIN_RAMP[i]
  const b = TERRAIN_RAMP[i + 1]
  out[0] = a[0] + (b[0] - a[0]) * f
  out[1] = a[1] + (b[1] - a[1]) * f
  out[2] = a[2] + (b[2] - a[2]) * f
}

/** 高度配色(固定 0~3m;主视口点云用,票 118 口径逐位不变)。 */
export function heightColor(z: number, out: [number, number, number]): void {
  rampColor(z / 3.0, out)
}

export interface TerrainMeta {
  res: number
  x0: number
  y0: number
  nx: number
  ny: number
}

/** 栅格单边帽:范围超出时自动加粗 res(300×0.25m=75m 全幅,大场景不失控)。 */
const CELL_CAP = 300
/** 票 185 余量刀:精细档单边帽(0.10m×460=46m 全幅;常规档帽 300 不动=173 原行为)。 */
const CELL_CAP_FINE = 460

export type TerrainMode = 'top' | 'ground'

/** 最近一次 paint 的实际映射区间(图例如实显示;auto=自适应档是否实际生效)。 */
export interface TerrainStretch {
  mode: TerrainMode
  lo: number
  hi: number
  auto: boolean
}

/** 票 185 · 2.5D 斜射呈现档参数(南向仰角视角;高度夸张/进深/行错切 px 级)。 */
export interface ReliefParams {
  /** 高度夸张:每米高程挤出的像素数(画布装不下时自动收缩,如实收缩不裁切)。 */
  zScale: number
  /** 每行进深(远→近行距)基准 px;实际按画布高自适应。 */
  rowStep: number
  /** 每行水平错切(伪透视)px。 */
  shearK: number
}

/** 2.5D 档缺省参数(小面板观感标定:264×176 画布,0.25m 格)。 */
export const RELIEF_DEFAULT: ReliefParams = { zScale: 26, rowStep: 2.0, shearK: 0.35 }

/** 最近一次 paintRelief 的投影参数(轨迹/位姿叠加同函数落点;null=未画过 2.5D)。 */
export interface ReliefTransform extends ReliefParams {
  cw: number
  ox: number
  oy: number
  capH: number
  lo: number
  nx: number
  ny: number
  res: number
  x0: number
  y0: number
  mode: TerrainMode
}

/** 俯视高程栅格:每次 cloud 帧(全量累积快照)整帧重建,无跨帧状态。
 *  票 180:呈现升级=自适应对比度(有效格鲁棒 p5~p95 拉伸,极差 <2cm 回退 min-max
 *  邻域)+坡向明暗(中央差分梯度·西北光);固定 0~3m 档保留(=票 173 原行为)。
 *  密度/z 带容忍度按 174 离线档冻结参数(48×720@2Hz 12m,z 带 0.39m 级)设计。 */
export class TerrainGrid {
  res = 0.25
  meta: TerrainMeta | null = null
  cellCount = 0
  zTop = 0
  zBottom = 0
  /** 自适应对比度(缺省开=本票升级;关=固定 0~3m,票 173 原行为)。 */
  adaptive = true
  /** 坡向明暗 hillshade(缺省开;关=平面着色)。 */
  shade = true
  /** 票 185 余量刀(调研19 二-1/二-4):精细档=0.15m 格(=单层云 0.15m 去重距,
   *  低于点距无增益——0.10m+2 次阈值真云实证近空图 b02,兜底口径如实证 1);
   *  常规档=0.25m/帽 300(票 173 原行为)。minHits 机制在册:多线密云可启用 2 次。 */
  fine = false
  minHits = 1
  /** 票 186 · 点阵呈现(调研19 一-2 中心点渲染,用户点名问询落地;真=格心单点,
   *  假=整块填充;2D/2.5D 两档正交,配色/明暗/映射与 paint 单源)。 */
  dots = false
  private capCells = CELL_CAP
  private hits = new Uint16Array(0)
  lastStretch: TerrainStretch | null = null
  /** 票 185:最近一次 2.5D 绘制的投影参数(叠加层同函数落点)。 */
  lastRelief: ReliefTransform | null = null
  private top = new Float32Array(0)
  private bot = new Float32Array(0)

  /** 精细档切换(不改 meta;由调用方重喂 rebuild 生效)。 */
  setFine(on: boolean): void {
    this.fine = on
    this.res = on ? 0.15 : 0.25
    this.minHits = 1 // 单层去重云下 2 次阈值不可达(真云 b02 实证),机制保留
    this.capCells = on ? CELL_CAP_FINE : CELL_CAP
  }

  reset(): void {
    this.meta = null
    this.cellCount = 0
    this.zTop = 0
    this.zBottom = 0
    this.lastStretch = null
    this.lastRelief = null
  }

  /** ENU 米制点整帧重建(xyz 连续三元组,前 count 点有效)。 */
  rebuild(pts: Float32Array, count: number): void {
    const n = Math.max(0, Math.floor(count))
    if (n === 0 || pts.length < n * 3) {
      this.reset()
      return
    }
    let minX = Infinity
    let maxX = -Infinity
    let minY = Infinity
    let maxY = -Infinity
    let zTop = -Infinity
    let zBot = Infinity
    for (let i = 0; i < n; i++) {
      const x = pts[i * 3]
      const y = pts[i * 3 + 1]
      const z = pts[i * 3 + 2]
      if (x < minX) minX = x
      if (x > maxX) maxX = x
      if (y < minY) minY = y
      if (y > maxY) maxY = y
      if (z > zTop) zTop = z
      if (z < zBot) zBot = z
    }
    const extX = Math.max(maxX - minX, 0.25)
    const extY = Math.max(maxY - minY, 0.25)
    let res = this.res
    let nx = Math.ceil(extX / res) + 1
    let ny = Math.ceil(extY / res) + 1
    const big = Math.max(nx, ny)
    if (big > this.capCells) {
      res = Math.max(extX, extY) / (this.capCells - 1)
      nx = Math.ceil(extX / res) + 1
      ny = Math.ceil(extY / res) + 1
    }
    if (this.top.length !== nx * ny) {
      this.top = new Float32Array(nx * ny)
      this.bot = new Float32Array(nx * ny)
      this.hits = new Uint16Array(nx * ny)
    }
    this.top.fill(NaN)
    this.bot.fill(NaN)
    this.hits.fill(0)
    let cells = 0
    for (let i = 0; i < n; i++) {
      const x = pts[i * 3]
      const y = pts[i * 3 + 1]
      const z = pts[i * 3 + 2]
      const ix = Math.min(nx - 1, Math.max(0, Math.floor((x - minX) / res)))
      const iy = Math.min(ny - 1, Math.max(0, Math.floor((y - minY) / res)))
      const k = iy * nx + ix
      if (Number.isNaN(this.top[k])) {
        this.top[k] = z
        this.bot[k] = z
      } else {
        if (z > this.top[k]) this.top[k] = z
        if (z < this.bot[k]) this.bot[k] = z
      }
      this.hits[k]++ // 票 185 余量刀:命中计数(生效阈值 minHits 用)
    }
    // 生效格=命中 ≥ minHits(精细档 2 次滤单扫飞点;常规 1 次=全部命中格,173 原行为)
    if (this.minHits > 1) {
      cells = 0
      for (let k = 0; k < nx * ny; k++) if (this.hits[k] >= this.minHits) cells++
    } else {
      for (let k = 0; k < nx * ny; k++) if (this.hits[k] > 0) cells++
    }
    this.res = res
    this.meta = { res, x0: minX, y0: minY, nx, ny }
    this.cellCount = cells
    this.zTop = zTop
    this.zBottom = zBot
  }

  /** 映射区间(mode 挑源;自适应=有效格 p5~p95,极差 <2cm 回退 min-max±1cm,
   *  有效格 <8 退固定档 0~3m)。票 185:自 paint 提取单源,2D/2.5D 两档共用
   *  (算式逐字保形=票 180 零回退锚)。 */
  private stretchFor(src: Float32Array, total: number): { lo: number; hi: number; auto: boolean } {
    let lo = 0
    let hi = 3
    let auto = false
    if (this.adaptive) {
      const vals: number[] = []
      for (let k = 0; k < total; k++) if (!Number.isNaN(src[k])) vals.push(src[k])
      if (vals.length >= 8) {
        vals.sort((a, b) => a - b)
        const pick = (q: number): number =>
          vals[Math.min(vals.length - 1, Math.max(0, Math.round(q * (vals.length - 1))))]
        lo = pick(0.05)
        hi = pick(0.95)
        if (hi - lo < 0.02) {
          lo = vals[0] - 0.01
          hi = vals[vals.length - 1] + 0.01
        }
        auto = true
      }
    }
    return { lo, hi, auto }
  }

  /** 坡向明暗系数(邻格中央差分梯度·西北光,缺邻格按 0 梯度)。
   *  票 185:自 paint 逐字提取(算式同序=2D 输出逐位不变)。 */
  private shadeFactor(src: Float32Array, k: number, meta: TerrainMeta): number {
    if (!this.shade) return 1
    const z = src[k]
    const ix = k % meta.nx
    const iy = (k - ix) / meta.nx
    const l = ix > 0 && !Number.isNaN(src[k - 1]) ? z - src[k - 1] : 0
    const r = ix < meta.nx - 1 && !Number.isNaN(src[k + 1]) ? src[k + 1] - z : 0
    const u = iy > 0 && !Number.isNaN(src[k - meta.nx]) ? z - src[k - meta.nx] : 0
    const dn = iy < meta.ny - 1 && !Number.isNaN(src[k + meta.nx]) ? src[k + meta.nx] - z : 0
    const grad = (r - l + dn - u) * 0.5 // 西北对角合成梯度(格单位)
    return Math.min(1.3, Math.max(0.65, 1 + grad * 1.8))
  }

  /** 栅格→RGBA(mode 挑 max-z/min-z;空格/未达生效阈值 alpha=0=无数据,与 unknown 底色区分)。
   *  票 180:配色映射=自适应(有效格 p5~p95,极差 <2cm 回退 min-max±1cm,有效格
   *  <8 退固定档)或固定 0~3m;坡向明暗=邻格中央差分梯度调制亮度(缺邻格按 0 梯度)。
   *  票 185 余量刀:配色换地形色带(调研19 一-3;映射算式逐字不动=180 零回退锚),
   *  未达 minHits 格按无数据(常规档 1 次=原行为)。 */
  paint(img: ImageData, mode: TerrainMode): void {
    const meta = this.meta
    if (!meta || img.width !== meta.nx || img.height !== meta.ny) return
    const src = mode === 'top' ? this.top : this.bot
    const d = img.data
    const c: [number, number, number] = [0, 0, 0]
    const total = meta.nx * meta.ny
    const { lo, hi, auto } = this.stretchFor(src, total)
    this.lastStretch = { mode, lo, hi, auto }
    for (let k = 0; k < total; k++) {
      const z = src[k]
      const o = k * 4
      if (Number.isNaN(z) || this.hits[k] < this.minHits) {
        d[o + 3] = 0
        continue
      }
      terrainRamp((z - lo) / (hi - lo), c)
      const s = this.shadeFactor(src, k, meta)
      d[o] = Math.min(255, c[0] * 255 * s)
      d[o + 1] = Math.min(255, c[1] * 255 * s)
      d[o + 2] = Math.min(255, c[2] * 255 * s)
      d[o + 3] = 235
    }
  }

  /** 票 186 · 2D 点阵呈现(调研19 一-2 中心点渲染:每有效格一枚格心方点,
   *  边≈格半距;配色/坡向明暗/自适应映射与 paint 同一单源;空格/欠命中不画)。
   *  返回二维投影变换(叠加层 terrainLast 同落点;null=无数据)。 */
  paintDots(ctx: CanvasRenderingContext2D, w: number, h: number, mode: TerrainMode):
    { scale: number; dx: number; dy: number } | null {
    const meta = this.meta
    if (!meta || this.cellCount === 0 || w <= 0 || h <= 0) return null
    const src = mode === 'top' ? this.top : this.bot
    const { nx, ny } = meta
    const { lo, hi, auto } = this.stretchFor(src, nx * ny)
    this.lastStretch = { mode, lo, hi, auto }
    const scale = Math.min(w / nx, h / ny)
    const dx = Math.round((w - nx * scale) / 2)
    const dy = Math.round((h - ny * scale) / 2)
    const dot = Math.max(1.5, scale * 0.45)
    const c: [number, number, number] = [0, 0, 0]
    for (let iy = 0; iy < ny; iy++) {
      for (let ix = 0; ix < nx; ix++) {
        const k = iy * nx + ix
        const z = src[k]
        if (Number.isNaN(z) || this.hits[k] < this.minHits) continue
        terrainRamp((z - lo) / (hi - lo), c)
        const s = this.shadeFactor(src, k, meta)
        ctx.fillStyle = `rgb(${Math.min(255, c[0] * 255 * s) | 0},${Math.min(255, c[1] * 255 * s) | 0},${Math.min(255, c[2] * 255 * s) | 0})`
        ctx.fillRect(dx + (ix + 0.5) * scale - dot / 2, dy + (iy + 0.5) * scale - dot / 2, dot, dot)
      }
    }
    return { scale, dx, dy }
  }

  /** 票 185 · 2.5D 斜射呈现(高度挤出 relief;零后端/零重建,纯呈现档)。
   *  painter 算法远行先画(南向仰角视角):每格=顶面帽(表面)+前立面(挤出,
   *  加深 0.68);配色=地形色带×坡向明暗(与 2D 档同一 stretchFor/shadeFactor 单源,
   *  票 185 余量刀换 terrainRamp=调研19 一-3);空格/未达生效阈值跳过=底色透出
   *  (扫描域轮廓自然成形);投影参数落 lastRelief 供叠加层。
   *  票 186:opts.dots=点阵档(格心单点,无立面/无整帽=点云风格;painter 次序
   *  保留=近点盖远点)。 */
  paintRelief(ctx: CanvasRenderingContext2D, w: number, h: number, mode: TerrainMode,
              opts?: Partial<ReliefParams> & { dots?: boolean }): void {
    const meta = this.meta
    if (!meta || this.cellCount === 0 || w <= 0 || h <= 0) {
      this.lastRelief = null
      return
    }
    const p: ReliefParams = { ...RELIEF_DEFAULT, ...opts }
    const dots = opts?.dots === true // 票 186:点阵档(格心单点,点云风格)
    const src = mode === 'top' ? this.top : this.bot
    const { nx, ny } = meta
    const { lo, hi, auto } = this.stretchFor(src, nx * ny)
    this.lastStretch = { mode, lo, hi, auto }
    // 进深自适应:行距压缩到画布能容纳全部行;帽高=行距(表面连续铺贴)。
    const rowStep = Math.max(0.75, Math.min(p.rowStep, (h - 10) / Math.max(ny, 1)))
    const capH = Math.max(1, rowStep)
    // 高度夸张自适应:最高挤出+进深总高 ≤ 画布(如实收缩,不裁切)。
    const span = Math.max(0.01, this.zTop - lo)
    let zScale = p.zScale
    const roomH = h - 6 - (ny - 1) * rowStep - capH
    if (span * zScale > roomH) zScale = Math.max(2, roomH / span)
    // 横向:列宽+总错切 ≤ 画布宽;整体居中。
    const shearK = p.shearK
    let cw = (w - 10 - (ny - 1) * shearK) / nx
    if (cw < 0.5) cw = 0.5
    const ox = (w - (nx * cw + (ny - 1) * shearK)) / 2
    const oy = h - 5
    this.lastRelief = {
      cw, ox, oy, capH, lo, nx, ny, res: meta.res, x0: meta.x0, y0: meta.y0,
      mode, zScale, rowStep, shearK,
    }
    const c: [number, number, number] = [0, 0, 0]
    const c2: [number, number, number] = [0, 0, 0]
    // 票 185 余量刀修复:painter 次序=远行(iy=0,dRow 最大,画布上部)先画、近行后画
    // ——原实现 iy=ny-1 起循环=近行先画,远行立面(0.68 加深)倒盖近行顶帽,
    // 平顶表面整片发暗(合成台地实测顶面=0.68×全色、全画布 0 个全色顶帽像素)。
    for (let iy = 0; iy < ny; iy++) {
      const dRow = ny - 1 - iy // ny-1=最近(南缘,画布下部)——近行后画盖远行
      const syBase = oy - dRow * rowStep
      const shift = dRow * shearK
      for (let ix = 0; ix < nx; ix++) {
        const k = iy * nx + ix
        const z = src[k]
        if (Number.isNaN(z) || this.hits[k] < this.minHits) continue
        terrainRamp((z - lo) / (hi - lo), c)
        const s = this.shadeFactor(src, k, meta)
        const hPx = Math.max(0, (z - lo) * zScale)
        const sx = ox + ix * cw + shift
        const syTop = syBase - hPx
        if (dots) {
          // 票 186 点阵档:格心单点(边≈列宽 0.45;painter 次序保留=近点盖远点)
          const ds = Math.max(1.5, cw * 0.45)
          ctx.fillStyle = `rgb(${Math.min(255, c[0] * 255 * s) | 0},${Math.min(255, c[1] * 255 * s) | 0},${Math.min(255, c[2] * 255 * s) | 0})`
          ctx.fillRect(sx + (cw - ds) / 2, syTop - capH / 2 - ds / 2, ds, ds)
          continue
        }
        if (hPx > 0.5) {
          // 前立面(挤出体侧;加深=受光面/背光面分离)
          c2[0] = c[0] * s * 0.68
          c2[1] = c[1] * s * 0.68
          c2[2] = c[2] * s * 0.68
          ctx.fillStyle = `rgb(${Math.min(255, c2[0] * 255) | 0},${Math.min(255, c2[1] * 255) | 0},${Math.min(255, c2[2] * 255) | 0})`
          ctx.fillRect(sx, syTop, cw + 0.6, hPx)
        }
        // 顶面帽(表面本体;行距铺贴=远行帽被近行帽/立面按深度覆盖)
        ctx.fillStyle = `rgb(${Math.min(255, c[0] * 255 * s) | 0},${Math.min(255, c[1] * 255 * s) | 0},${Math.min(255, c[2] * 255 * s) | 0})`
        ctx.fillRect(sx, syTop - capH, cw + 0.6, capH)
      }
    }
  }

  /** 票 185:ENU→2.5D 画布投影(所在格高程挤出后顶面帽中心;lastRelief 缺省 null)。
   *  轨迹面包屑/狗位标记与 2.5D 底图同函数落点(表面贴合,不悬浮)。 */
  reliefProject(enuX: number, enuY: number): [number, number] | null {
    const r = this.lastRelief
    if (!r) return null
    const ix = Math.floor((enuX - r.x0) / r.res)
    const iy = Math.floor((enuY - r.y0) / r.res)
    const src = r.mode === 'top' ? this.top : this.bot
    const k = iy * r.nx + ix
    const z = (ix >= 0 && iy >= 0 && ix < r.nx && iy < r.ny && !Number.isNaN(src[k])
               && this.hits[k] >= this.minHits)
      ? src[k]
      : r.lo
    const dRow = r.ny - 1 - Math.min(r.ny - 1, Math.max(0, iy))
    const hPx = Math.max(0, (z - r.lo) * r.zScale)
    const sx = r.ox + ix * r.cw + dRow * r.shearK + r.cw / 2
    const sy = r.oy - dRow * r.rowStep - hPx - r.capH / 2
    return [sx, sy]
  }
}

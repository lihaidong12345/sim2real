import * as THREE from 'three'
import { cssVar } from '@/lib/theme'

/**
 * 2D 栅格小地图（票据 15；调研7.md：2D 地图走 Canvas 2D 最轻）。
 * 背景 = 正交相机垂直俯拍当前场景（每秒/位移过大时重拍），前景 = 轨迹线 + 机体红点 + 航向楔形。
 * 地图约定：上=-Z(北)，右=+E(x)。
 */
export class Minimap {
  static readonly RES = 176

  private readonly ctx: CanvasRenderingContext2D
  private readonly bg = document.createElement('canvas')
  private readonly ortho = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.1, 300)
  private rt: THREE.WebGLRenderTarget | null = null
  private renderer: THREE.WebGLRenderer | null = null
  private readonly px = new Uint8Array(Minimap.RES * Minimap.RES * 4)
  private lastCapture = 0
  private lastCenter = new THREE.Vector3(1e9, 0, 1e9)
  private side = 120 // 地图窗口边长（米）
  // 前景色取平台 token（票据 12：main.css 唯一来源）；canvas 2d 不识别 var()，装配时读一次
  private readonly palette: { trail: string; dot: string; text: string; line: string }

  constructor(private readonly canvas: HTMLCanvasElement) {
    this.canvas.width = Minimap.RES
    this.canvas.height = Minimap.RES
    this.bg.width = Minimap.RES
    this.bg.height = Minimap.RES
    const ctx = this.canvas.getContext('2d')
    if (!ctx) throw new Error('2d context unavailable')
    this.ctx = ctx
    this.palette = {
      trail: cssVar('--accent-text', '#4dbfaa'),
      dot: cssVar('--danger', '#d97474'),
      text: cssVar('--text-primary', '#d0d4da'),
      line: cssVar('--text-primary', '#d0d4da'),
    }
  }

  attach(renderer: THREE.WebGLRenderer) {
    this.renderer = renderer
    this.rt?.dispose()
    this.rt = new THREE.WebGLRenderTarget(Minimap.RES, Minimap.RES)
  }

  setSide(meters: number) {
    this.side = meters
    this.lastCenter.set(1e9, 0, 1e9) // 强制重拍
  }

  /** 正交俯拍一帧到背景（内部节流：≥0.8s 或中心位移超窗 15%）。 */
  capture(scene: THREE.Scene, center: THREE.Vector3) {
    const r = this.renderer
    if (!r || !this.rt) return
    const nowMs = Date.now()
    const moved = Math.hypot(center.x - this.lastCenter.x, center.z - this.lastCenter.z)
    if (nowMs - this.lastCapture < 800 && moved < this.side * 0.15) return
    this.lastCapture = nowMs
    this.lastCenter.copy(center)

    const half = this.side / 2
    this.ortho.left = -half
    this.ortho.right = half
    this.ortho.top = half
    this.ortho.bottom = -half
    this.ortho.position.set(center.x, 120, center.z)
    this.ortho.up.set(0, 0, -1)
    this.ortho.lookAt(center.x, 0, center.z)
    this.ortho.updateProjectionMatrix()

    r.setRenderTarget(this.rt)
    r.render(scene, this.ortho)
    r.readRenderTargetPixels(this.rt, 0, 0, Minimap.RES, Minimap.RES, this.px)
    r.setRenderTarget(null)

    const bctx = this.bg.getContext('2d')
    if (!bctx) return
    const img = bctx.createImageData(Minimap.RES, Minimap.RES)
    const row = Minimap.RES * 4
    for (let y = 0; y < Minimap.RES; y++) {
      // WebGL 原点在左下，翻转到屏幕向上=北
      img.data.set(this.px.subarray((Minimap.RES - 1 - y) * row, (Minimap.RES - y) * row), y * row)
    }
    bctx.putImageData(img, 0, 0)
  }

  /** 前景重绘：机体 scene 坐标 + 航向弧度（0=北）+ 轨迹。
   * 轨迹数组中的 null=断线哨兵（票68：接力段间交接不连线）。 */
  update(center: THREE.Vector3, headingRad: number, trail: (THREE.Vector3 | null)[]) {
    const c = this.ctx
    const res = Minimap.RES
    const toPx = (p: THREE.Vector3): [number, number] => [
      ((p.x - center.x) / this.side + 0.5) * res,
      ((p.z - center.z) / this.side + 0.5) * res,
    ]
    c.clearRect(0, 0, res, res)
    c.drawImage(this.bg, 0, 0)

    // 轨迹线（青绿，1px）
    if (trail.length > 1) {
      c.beginPath()
      c.strokeStyle = this.palette.trail
      c.globalAlpha = 0.85
      c.lineWidth = 1.2
      let started = false
      for (const p of trail) {
        if (!p) {
          started = false // 断线哨兵：下一有效点重新起笔
          continue
        }
        const [x, y] = toPx(p)
        if (x < -4 || x > res + 4 || y < -4 || y > res + 4) continue
        if (!started) {
          c.moveTo(x, y)
          started = true
        } else c.lineTo(x, y)
      }
      c.stroke()
      c.globalAlpha = 1
    }

    // 机体：红色圆点 + 航向楔形（风格图右上角地图同款语义）
    const [dx, dy] = toPx(center)
    if (dx > -8 && dx < res + 8 && dy > -8 && dy < res + 8) {
      c.save()
      c.translate(dx, dy)
      c.rotate(headingRad)
      c.beginPath()
      c.moveTo(0, -7)
      c.lineTo(4.5, 5)
      c.lineTo(0, 2.2)
      c.lineTo(-4.5, 5)
      c.closePath()
      c.fillStyle = this.palette.dot
      c.fill()
      c.restore()
    }

    // 比例尺（32px 对应的实际米数，取整到 5m）
    const barPx = 32
    const meters = Math.max(5, Math.round((barPx / Minimap.RES) * this.side / 5) * 5)
    const drawnPx = (meters / this.side) * Minimap.RES
    c.fillStyle = this.palette.text
    c.globalAlpha = 0.75
    c.font = '8px Consolas, monospace'
    c.fillText(`${meters}m`, 4, res - 5)
    c.strokeStyle = this.palette.line
    c.globalAlpha = 0.55
    c.lineWidth = 1
    c.beginPath()
    c.moveTo(4, res - 12)
    c.lineTo(4 + drawnPx, res - 12)
    c.stroke()
    c.globalAlpha = 1
  }

  dispose() {
    this.rt?.dispose()
    this.rt = null
    this.renderer = null
  }
}

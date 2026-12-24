import * as THREE from 'three'
import { Line2 } from 'three/examples/jsm/lines/Line2.js'
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js'
import { LineGeometry } from 'three/examples/jsm/lines/LineGeometry.js'
import type { Enu } from '../telemetry'
import { SCENE, TOKEN } from '@/three/palette'

/** 电力走廊程序化场景（Spike Tab1 模式迁移）：地面 + 5 基杆塔 + 相线。 */
export function buildCorridorScene(scene: THREE.Scene): { enuToScene: (p: Enu) => THREE.Vector3 } {
  // ENU 米制 → 场景坐标：x=E, y=U, z=-N（跟随后相机在场内）
  const enuToScene = (p: Enu) => new THREE.Vector3(p.e, p.u, -p.n)

  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(900, 900),
    new THREE.MeshStandardMaterial({ color: SCENE.ground, roughness: 1 }),
  )
  ground.rotation.x = -Math.PI / 2
  ground.receiveShadow = true
  scene.add(ground)

  const grid = new THREE.GridHelper(800, 40, TOKEN.border, TOKEN.borderSubtle)
  ;(grid.material as THREE.Material).opacity = 0.5
  ;(grid.material as THREE.Material).transparent = true
  scene.add(grid)

  const towerMat = new THREE.MeshStandardMaterial({ color: SCENE.tower, roughness: 0.6, metalness: 0.3 })
  const armMat = new THREE.MeshStandardMaterial({ color: TOKEN.accent, roughness: 0.5, metalness: 0.2 })
  const towerPositions: THREE.Vector3[] = []
  for (let i = 0; i < 5; i++) {
    const g = new THREE.Group()
    const h = 26
    const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.7, 1.0, h, 8), towerMat)
    pole.position.y = h / 2
    pole.castShadow = true
    g.add(pole)
    const cross = new THREE.Mesh(new THREE.BoxGeometry(9, 0.5, 0.5), armMat)
    cross.position.y = h - 1.5
    cross.castShadow = true
    g.add(cross)
    g.position.set(6, 0, -i * 110 + 220) // 沿 N 轴 500m 走廊
    scene.add(g)
    towerPositions.push(g.position.clone())
  }

  // 相线：塔间连线
  const lineMat = new THREE.LineBasicMaterial({ color: TOKEN.accentDim })
  for (let i = 0; i < towerPositions.length - 1; i++) {
    const a = towerPositions[i].clone().setY(24.5).add(new THREE.Vector3(0, 0, 0))
    const b = towerPositions[i + 1].clone().setY(24.5)
    const geo = new THREE.BufferGeometry().setFromPoints([a, b])
    scene.add(new THREE.Line(geo, lineMat))
  }

  return { enuToScene }
}

/** 机体标记占位体已迁 robotActor.ts（票据 34：真模型接入，占位体作加载回退）。 */

/** 轨迹线：滚动追加（最近 N 点）。票47 可视性：Line2 屏幕恒定 3px（掠射角不再亚像素消失）
 * + 常显（depthTest off 不被建筑遮挡、不吃走廊雾）+ renderOrder 置顶 + layer 2
 * （主相机 enable(2)；FPV 相机只渲染 layer 0，第一人称视口不见轨迹线——票34 口径；
 * 小地图俯拍相机同为 layer 0，背景不再烘焙轨迹，前景 2D 描线仍在=去重）。
 * renderer 传 ref：每次 push 按当前视口尺寸刷新 LineMaterial.resolution，保证 3px 屏宽。
 * 票64：colorFor 传入时轨迹按顶点色染高（instanceColorStart/End，段两端各取色）；
 * 缺省单色保持原观感（走廊/无 roof_m 场景零波及）。 */
export function createTrail(scene: THREE.Scene, opts: { maxPoints?: number; renderer?: { value?: THREE.WebGLRenderer | undefined }; colorFor?: (p: THREE.Vector3, out: THREE.Color) => void } = {}) {
  const maxPoints = opts.maxPoints ?? 4000 // 票68 续:1200 曾按帧推入只留数秒;现按样本推入,4000 够全程长任务
  const positions = new Float32Array(maxPoints * 3)
  const segs = new Float32Array(maxPoints * 6) // 段 i = 点 i → 点 i+1（instanceStart|instanceEnd 各 3 浮点）
  const buf = new THREE.InstancedInterleavedBuffer(segs, 6, 1)
  buf.setUsage(THREE.DynamicDrawUsage)
  const geo = new LineGeometry() // 复用 LineSegmentsGeometry 的 instance 属性布局（setPositions 手工增量版）
  geo.setAttribute('instanceStart', new THREE.InterleavedBufferAttribute(buf, 3, 0))
  geo.setAttribute('instanceEnd', new THREE.InterleavedBufferAttribute(buf, 3, 3))
  geo.instanceCount = 0
  // 票64:顶点色增量缓冲(与 segs 同构:段 i 两端各 3 浮点);仅在 colorFor 存在时消费
  const colored = !!opts.colorFor
  const cols = new Float32Array(maxPoints * 6)
  const colBuf = new THREE.InstancedInterleavedBuffer(cols, 6, 1)
  colBuf.setUsage(THREE.DynamicDrawUsage)
  if (colored) {
    geo.setAttribute('instanceColorStart', new THREE.InterleavedBufferAttribute(colBuf, 3, 0))
    geo.setAttribute('instanceColorEnd', new THREE.InterleavedBufferAttribute(colBuf, 3, 3))
  }
  const mat = new LineMaterial({
    color: TOKEN.accent, linewidth: 3, worldUnits: false, depthTest: false, fog: false,
    transparent: true, opacity: 0.95, vertexColors: colored,
  })
  const line = new Line2(geo, mat)
  line.frustumCulled = false // 点位滚动重写不重算包围球（修旧实现远段可能被视锥提前剔除的隐患）
  line.renderOrder = 10
  line.layers.set(2)
  scene.add(line)
  let count = 0
  let pendingBreak = false // 票68:断线标记——下一次 push 不与上一机位连线(段间交接)
  // 票68 续:交棒省略段虚线直连——爬升抑制的 snap 点与上段末点间可能有上百米水平空隙
  // (爬升期平飞),虚线补连续性且样式明确非真实航迹(不复活落地爬升柱)
  const elideGeo = new THREE.BufferGeometry()
  elideGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6), 3))
  const elideMat = new THREE.LineDashedMaterial({
    color: TOKEN.accent, dashSize: 2.4, gapSize: 1.8, transparent: true, opacity: 0.65,
    depthTest: false, fog: false,
  })
  const elideLine = new THREE.Line(elideGeo, elideMat)
  elideLine.frustumCulled = false
  elideLine.renderOrder = 9
  elideLine.layers.set(2)
  elideLine.visible = false
  scene.add(elideLine)
  const v2 = new THREE.Vector2()
  const tmpColor = new THREE.Color()
  /** 点 i 的颜色写入 instance 布局：cols stride=6，点 i 同时是段 i 的 start（i*6+0..2）
   *  与段 i-1 的 end（(i-1)*6+3..5）——两槽都写，漏写槽位顶点色为 0（黑轨迹实锤）。 */
  function writePointColor(i: number, p: THREE.Vector3) {
    if (!opts.colorFor) return
    opts.colorFor(p, tmpColor)
    const s = i * 6
    cols[s] = tmpColor.r
    cols[s + 1] = tmpColor.g
    cols[s + 2] = tmpColor.b
    if (i > 0) {
      const e = (i - 1) * 6 + 3
      cols[e] = tmpColor.r
      cols[e + 1] = tmpColor.g
      cols[e + 2] = tmpColor.b
    }
  }
  function writeSeg(i: number, a: number, b: number) {
    segs.set([positions[a], positions[a + 1], positions[a + 2], positions[b], positions[b + 1], positions[b + 2]], i * 6)
  }
  return {
    push(p: THREE.Vector3) {
      if (count < maxPoints) {
        positions.set([p.x, p.y, p.z], count * 3)
        if (colored) writePointColor(count, p)
        if (count >= 1) {
          if (pendingBreak) writeSeg(count - 1, count * 3, count * 3) // 零长段占位=断口
          else writeSeg(count - 1, (count - 1) * 3, count * 3)
        }
        count += 1
      } else {
        positions.copyWithin(0, 3)
        positions.set([p.x, p.y, p.z], (maxPoints - 1) * 3)
        segs.copyWithin(0, 6)
        if (colored) cols.copyWithin(0, 6) // instance 记录(start+end)整体左移一位
        if (pendingBreak) writeSeg(maxPoints - 2, (maxPoints - 1) * 3, (maxPoints - 1) * 3)
        else writeSeg(maxPoints - 2, (maxPoints - 2) * 3, (maxPoints - 1) * 3)
        if (colored) writePointColor(maxPoints - 1, p)
      }
      pendingBreak = false
      geo.instanceCount = Math.max(0, count - 1)
      buf.needsUpdate = true
      if (colored) colBuf.needsUpdate = true
      const r = opts.renderer?.value
      if (r) {
        r.getSize(v2)
        if (v2.x > 0 && v2.y > 0) mat.resolution.copy(v2)
      }
    },
    /** 票68：轨迹断线——标记一次断口，下一次 push 起始新线段（接力段间交接：
     * 上实例末点与新实例地面出生点是两次任务的真值，不画 dive 连线）。 */
    break() {
      pendingBreak = true
    },
    /** 票68 续：末轨迹点（无点返回 null）——交棒省略段虚线直连的起点。 */
    lastPoint(): THREE.Vector3 | null {
      if (count === 0) return null
      const i = (count - 1) * 3
      return new THREE.Vector3(positions[i], positions[i + 1], positions[i + 2])
    },
    /** 票68 续：省略段虚线直连（from=上段末,snap 点=to；样式=暗色虚线,非真实航迹）。 */
    connect(from: THREE.Vector3, to: THREE.Vector3) {
      const a = elideGeo.getAttribute('position') as THREE.BufferAttribute
      a.set([from.x, from.y, from.z, to.x, to.y, to.z], 0)
      a.needsUpdate = true
      elideGeo.computeBoundingSphere()
      elideLine.computeLineDistances()
      elideLine.visible = true
    },
    reset() {
      count = 0
      geo.instanceCount = 0
      pendingBreak = false
      elideLine.visible = false
    },
  }
}

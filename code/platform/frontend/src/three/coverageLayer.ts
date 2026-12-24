/**
 * 票 206 件② · 扫描栅格/点云 Three.js 渲染层(叠加在场景 glb 上)。
 * - 栅格层:coverage_walk.npz 读数(GET /api/patrol/coverage_grid,177 资产包契约)
 *   → 可走格 InstancedMesh 面片(ENU 场景系;可开关/透明度可调);
 * - 点云层:176/177 点云管线产物 PLY(binary_little_endian xyz)→ THREE.Points
 *   (高程配色=terrainPanel.heightColor 单源,118 主视口口径;可开关/透明度可调);
 * - 坐标口径:ENU(z-up)→three(Y-up)=(x, z, -y),与 DogPatrolView.enuToThree /
 *   航线编辑器同帧;glb 为 ENU z-up 烘焙+RotX(-90°)——栅格/点云与场景同一线性
 *   映射,零额外标定参数。
 */
import * as THREE from 'three'
import { PLYLoader } from 'three/examples/jsm/loaders/PLYLoader.js'
import { heightColor } from '@/three/terrainPanel'
import type { PatrolCoverageGrid } from '@/api/client'

/** ENU(z-up)→three(Y-up):(x, z, -y)(DogPatrolView 同式;单源导出)。 */
export function enuToThree(x: number, y: number, z: number, out: THREE.Vector3): THREE.Vector3 {
  return out.set(x, z, -y)
}

export interface CoverageLayer {
  group: THREE.Group
  mesh: THREE.InstancedMesh | null
  /** 实际铺格数(walk=1 格数;0=空层如实)。 */
  cells: number
  setVisible(v: boolean): void
  setOpacity(v: number): void
  dispose(): void
}

const GRID_Y = 0.03 // 面片抬升(避免 z-fight 于 apron/地形)

/** 可走栅格层:walk=1 格铺面片(地坪色带=绿;材质透明度可调)。 */
export function buildCoverageLayer(grid: PatrolCoverageGrid, colorHex = 0x46d97a): CoverageLayer {
  const group = new THREE.Group()
  group.name = 'coverage-grid'
  const cells: Array<[number, number]> = []
  for (let iy = 0; iy < grid.ny; iy++) {
    const row = grid.walk_rows[iy] ?? ''
    for (let ix = 0; ix < grid.nx; ix++) {
      if (row[ix] === '1') cells.push([ix, iy])
    }
  }
  let mesh: THREE.InstancedMesh | null = null
  let mat: THREE.MeshBasicMaterial | null = null
  if (cells.length > 0) {
    const geo = new THREE.PlaneGeometry(grid.res * 0.94, grid.res * 0.94)
    mat = new THREE.MeshBasicMaterial({
      color: colorHex, transparent: true, opacity: 0.45,
      side: THREE.DoubleSide, depthWrite: false,
    })
    mesh = new THREE.InstancedMesh(geo, mat, cells.length)
    mesh.frustumCulled = false
    const m = new THREE.Matrix4()
    const rot = new THREE.Matrix4().makeRotationX(-Math.PI / 2) // 面片朝上
    const v = new THREE.Vector3()
    cells.forEach(([ix, iy], i) => {
      // 格心 ENU → three(ix+0.5/iy+0.5=格心;行=y 增列=x 增,coverage_grid schema_note)
      enuToThree(grid.x0 + (ix + 0.5) * grid.res, grid.y0 + (iy + 0.5) * grid.res, GRID_Y, v)
      m.copy(rot).setPosition(v)
      mesh!.setMatrixAt(i, m)
    })
    mesh.instanceMatrix.needsUpdate = true
    group.add(mesh)
  }
  return {
    group,
    mesh,
    cells: cells.length,
    setVisible(v: boolean) {
      group.visible = v
    },
    setOpacity(op: number) {
      if (mat) mat.opacity = Math.max(0, Math.min(1, op))
    },
    dispose() {
      mesh?.geometry.dispose()
      mat?.dispose()
    },
  }
}

export interface ScanCloudLayer {
  group: THREE.Group
  points: THREE.Points
  /** 点数(PLY 顶点数;0=空云)。 */
  n: number
  setVisible(v: boolean): void
  setOpacity(v: number): void
  dispose(): void
}

/**
 * 点云层:176/177 管线产物 PLY → THREE.Points(高程配色 118 口径单源)。
 * url 例:/assets/replica/hautefort_cloud_voxel.ply(t177 冒烟体素云拷贝)。
 * 加载失败(无产物场景)抛错由调用方如实降级(空层注记)。
 */
export async function buildScanCloudLayer(url: string, size = 0.1): Promise<ScanCloudLayer> {
  const geo = await new PLYLoader().loadAsync(url)
  const pos = geo.getAttribute('position') as THREE.BufferAttribute
  const n = pos.count
  // ENU→three 原位换算(x, z, -y)+高程配色(terrainPanel.heightColor 单源)
  const out = new Float32Array(n * 3)
  const col = new Float32Array(n * 3)
  const c: [number, number, number] = [0, 0, 0]
  for (let i = 0; i < n; i++) {
    const ex = pos.getX(i), ey = pos.getY(i), ez = pos.getZ(i)
    out[i * 3] = ex
    out[i * 3 + 1] = ez
    out[i * 3 + 2] = -ey
    heightColor(ez, c)
    col[i * 3] = c[0]
    col[i * 3 + 1] = c[1]
    col[i * 3 + 2] = c[2]
  }
  const g2 = new THREE.BufferGeometry()
  g2.setAttribute('position', new THREE.BufferAttribute(out, 3))
  g2.setAttribute('color', new THREE.BufferAttribute(col, 3))
  const mat = new THREE.PointsMaterial({
    size, vertexColors: true, transparent: true, opacity: 0.9,
    sizeAttenuation: true, depthWrite: false,
  })
  const points = new THREE.Points(g2, mat)
  points.frustumCulled = false
  const group = new THREE.Group()
  group.name = 'scan-cloud'
  group.add(points)
  return {
    group,
    points,
    n,
    setVisible(v: boolean) {
      group.visible = v
    },
    setOpacity(op: number) {
      mat.opacity = Math.max(0, Math.min(1, op))
    },
    dispose() {
      g2.dispose()
      mat.dispose()
    },
  }
}

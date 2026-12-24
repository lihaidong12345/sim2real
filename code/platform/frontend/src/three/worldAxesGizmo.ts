import * as THREE from 'three'

/**
 * 世界轴 gizmo(票83 朝向争议产物,用户拍板 2026-09-30):原点三色杆——
 * 红=世界竖直(Y/up)、蓝=世界X、绿=世界Z。depthTest=false+renderOrder 恒显透建筑,
 * layers 全开(与碰撞图层 layer2 相机兼容)。长度按场景 bbox 自适应,防室内场景被淹没。
 */
export function createWorldAxesGizmo(length = 10): THREE.Group {
  const g = new THREE.Group()
  g.name = 'worldAxesGizmo'
  const bar = (to: [number, number, number], color: number) => {
    const dir = new THREE.Vector3(...to)
    const len = dir.length()
    const geo = new THREE.CylinderGeometry(length * 0.02, length * 0.02, len, 8)
    const mat = new THREE.MeshBasicMaterial({ color, depthTest: false, transparent: true, opacity: 0.95 })
    const m = new THREE.Mesh(geo, mat)
    m.position.copy(dir).multiplyScalar(0.5)
    m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize())
    m.renderOrder = 999
    m.layers.enableAll()
    g.add(m)
  }
  bar([0, length, 0], 0xff3b30) // Y up 红
  bar([length, 0, 0], 0x2d5bff) // X 蓝
  bar([0, 0, length], 0x27c24c) // Z 绿
  return g
}

export function loadSavedWorldAxes(): boolean {
  try {
    return localStorage.getItem('sim2real.world-gizmo') === '1'
  } catch {
    return false
  }
}

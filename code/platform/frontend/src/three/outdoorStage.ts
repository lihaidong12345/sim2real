/**
 * 票 172 · 户外舞台件(狗巡检雷达页):天空盒+太阳+地平线雾 / PBR 斑驳地面 / apron 视觉地基。
 * 与 three/scenes/replica.ts 票 53 刀1/刀2/刀3B + 票 131 同款(语义忠实移植——replica 的
 * 实现是构建闭包内私有件,不便直引;跨视图共享抽取留后续票)。场景系=ENU z-up 烘焙,
 * three y-up:apron glb 与场景 glb 同帧 RotX(−90°)。
 */
import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { Sky } from 'three/examples/jsm/objects/Sky.js'
import { SCENE } from '@/three/palette'

/** 票 53 刀1:Sky 大气散射天空 + 太阳方向光 + 地平线雾。
 *  雾/兜底色贴 Sky 地平辉光实际渲染色,平面远缘与天空间无缝(刀3B 实测口径);
 *  调用方相机 far 须 ≥1800(Sky scale,同 useThreeView 红线口径)。 */
export function setupOutdoorSky(scene: THREE.Scene): void {
  const sky = new Sky()
  sky.scale.setScalar(1800)
  const u = sky.material.uniforms
  u.turbidity.value = 6
  u.rayleigh.value = 2.6 // 刀2:加深天顶蓝(1.8 偏白)
  u.mieCoefficient.value = 0.004
  u.mieDirectionalG.value = 0.8
  // 太阳位(白天拍摄的大致钟点,视觉口径非日照复原——与 replica.ts 同值)
  u.sunPosition.value.setFromSphericalCoords(
    1,
    THREE.MathUtils.degToRad(90 - 52),
    THREE.MathUtils.degToRad(168),
  )
  scene.add(sky)
  const sun = new THREE.DirectionalLight(SCENE.sunReplica, 2.0)
  sun.position.copy(u.sunPosition.value).multiplyScalar(500)
  scene.add(sun)
  const horizon = SCENE.horizon
  scene.background = new THREE.Color(horizon)
  scene.fog = new THREE.Fog(horizon, 350, 1350)
}

/** 票 53 刀2:程序化户外地面纹理(混凝土斑驳+低频草斑),免资产依赖、种子确定性。
 *  512² canvas 双频程值噪声;MirroredRepeat 消接缝。 */
function makeOutdoorGroundTexture(maxAnisotropy = 8): THREE.CanvasTexture {
  const S = 512
  const cv = document.createElement('canvas')
  cv.width = cv.height = S
  const g = cv.getContext('2d')!
  const img = g.createImageData(S, S)
  const d = img.data
  let seed = 20260923
  const rnd = () => {
    seed |= 0; seed = (seed + 0x6d2b79f5) | 0
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed)
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296
  }
  const lattice = (step: number) => {
    // 整数化:非整数 n 令索引乘加越界→undefined→NaN,Uint8ClampedArray 把 NaN 钳 0(黑纹理实锤)
    const n = Math.ceil(S / step) + 2
    const a = new Float32Array(n * n)
    for (let i = 0; i < a.length; i++) a[i] = rnd()
    return (x: number, y: number) => {
      const gx = x / step, gy = y / step
      const ix = Math.floor(gx), iy = Math.floor(gy)
      const fx = gx - ix, fy = gy - iy
      const sx = fx * fx * (3 - 2 * fx), sy = fy * fy * (3 - 2 * fy)
      const v = (i: number, j: number) => a[j * n + i]
      return (v(ix, iy) * (1 - sx) + v(ix + 1, iy) * sx) * (1 - sy) +
             (v(ix, iy + 1) * (1 - sx) + v(ix + 1, iy + 1) * sx) * sy
    }
  }
  const fine = lattice(16), coarse = lattice(96)
  for (let y = 0; y < S; y++) {
    for (let x = 0; x < S; x++) {
      const i = (y * S + x) * 4
      const mottle = (fine(x, y) - 0.5) * 26
      const grass = Math.max(0, coarse(x, y) - 0.62) * 2.4
      d[i] = Math.max(0, Math.min(255, Math.round(141 + mottle - grass * 26)))
      d[i + 1] = Math.max(0, Math.min(255, Math.round(138 + mottle + grass * 8)))
      d[i + 2] = Math.max(0, Math.min(255, Math.round(131 + mottle - grass * 30)))
      d[i + 3] = 255
    }
  }
  g.putImageData(img, 0, 0)
  const tex = new THREE.CanvasTexture(cv)
  tex.wrapS = tex.wrapT = THREE.MirroredRepeatWrapping
  tex.repeat.set(128, 128)
  tex.colorSpace = THREE.SRGBColorSpace
  tex.anisotropy = Math.min(8, maxAnisotropy)
  return tex
}

/** 票 53 刀3B:户外地面平面(2.5×场景半径,直边在雾远缘被吞)。r=场景半宽 m(缺省 90
 *  =现役最大狗场景 kannonzaki 半对角量级);不含网格(雷达页自有扫描语义覆盖层)。 */
export function addOutdoorGround(scene: THREE.Scene, r = 90, maxAnisotropy = 8): void {
  const groundR = Math.max(400, r * 2.5)
  const ground = new THREE.Mesh(
    new THREE.PlaneGeometry(groundR * 2, groundR * 2),
    new THREE.MeshStandardMaterial({ map: makeOutdoorGroundTexture(maxAnisotropy), roughness: 0.95 }),
  )
  ground.rotation.x = -Math.PI / 2
  ground.position.y = -0.02
  scene.add(ground)
}

/** 票 131:视觉地基(apron 网格)——与场景 glb 同帧 RotX(−90°);无 apron 资产的场景
 *  (404)静默返回 null,调用方按「无地基」呈现。返回已挂载对象,卸载由调用方 remove。 */
export async function loadApronGlb(scene: THREE.Scene, url: string): Promise<THREE.Object3D | null> {
  try {
    const gltf = await new GLTFLoader().loadAsync(url)
    const root = gltf.scene
    root.rotation.x = -Math.PI / 2 // 与场景 glb 同帧(ENU z-up 烘焙 → three y-up)
    scene.add(root)
    return root
  } catch {
    return null
  }
}

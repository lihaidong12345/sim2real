import * as THREE from 'three'
import { SCENE, TOKEN } from '@/three/palette'

/**
 * 纯网格舞台构造器(项6/S5 自狗两视图提取):DogTeleopView / DogReplayView 的
 * buildStage 原为同形代码(背景/半球光/平行光/GridHelper/相机逐字节一致,仅
 * GridHelper 尺寸与相机初位差),提取后两视图按参调用;DroneTeleopView 的同名
 * 函数是 catalog glb+replica 场景装配,不同构,不在本提取范围。
 * 票82 DPR 口径:CSS 尺寸由容器样式承载,画布缓冲 setSize(w,h,false)+DPR。
 */
export interface GridStage {
  renderer: THREE.WebGLRenderer
  scene: THREE.Scene
  camera: THREE.PerspectiveCamera
  /** 票 183:网格对象出参(图层开关用;缺省可见,既有消费方零触碰)。 */
  grid: THREE.GridHelper
}

export function buildGridStage(
  canvas: HTMLCanvasElement,
  w: number,
  h: number,
  opts?: {
    /** GridHelper(尺寸, 分割),缺省 [40, 40]。 */
    grid?: [number, number]
    /** 相机初位,缺省原点侧后(由宿主自行摆位)。 */
    cameraPos?: [number, number, number]
    fov?: number
    near?: number
    far?: number
  },
): GridStage {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true })
  renderer.setSize(w, h, false)
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2))
  const scene = new THREE.Scene()
  scene.background = new THREE.Color(TOKEN.bgCanvas)
  scene.add(new THREE.HemisphereLight(0xcfd8dc, 0x1a1f24, 0.9))
  const dir = new THREE.DirectionalLight(0xffffff, 1.1)
  dir.position.set(4, 8, 3)
  scene.add(dir)
  const [gsize, gdiv] = opts?.grid ?? [40, 40]
  const grid = new THREE.GridHelper(gsize, gdiv, new THREE.Color(SCENE.gridMajorDark), new THREE.Color(SCENE.gridMinorDark))
  ;(grid.material as THREE.Material).transparent = true
  ;(grid.material as THREE.Material).opacity = 0.6
  scene.add(grid)
  const camera = new THREE.PerspectiveCamera(opts?.fov ?? 50, Math.max(w / h, 0.1), opts?.near ?? 0.05, opts?.far ?? 200)
  if (opts?.cameraPos) camera.position.set(...opts.cameraPos)
  return { renderer, scene, camera, grid }
}

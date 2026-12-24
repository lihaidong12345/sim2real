import * as THREE from 'three'
import { syncCameraFov } from '@/three/scenes/replica'
import { SCENE, TOKEN } from '@/three/palette'

/**
 * 【原型·票105】3D 视口 Palantir 化。
 *
 * 只在 URL 带 `?proto3d=` 时挂载，生产行为零改动；react 通过后把选中的一档折入正式实现。
 * 四档：
 * - `scene`：改 Three.js 场景本身（天空/光照/环境光/曝光），零后处理开销；
 * - `filter`：不动场景，CSS filter + 暗色叠加（便宜但整体降饱和）；
 * - `grid`：`scene` + 单画布四分屏（scissor 四遍渲染），评估布局与帧率；
 * - `schematic`：航线编辑器专用，俯视快照经 Sobel 边沿重绘为暗色 schematic 底图。
 */
export type Proto3dMode = 'off' | 'scene' | 'filter' | 'grid' | 'schematic' | 'full'

export function proto3dMode(): Proto3dMode {
  if (typeof location === 'undefined') return 'off'
  const raw = new URLSearchParams(location.search).get('proto3d')
  return raw === 'scene' || raw === 'filter' || raw === 'grid' || raw === 'schematic' || raw === 'full' ? raw : 'off'
}

export function proto3dActive(): boolean {
  return proto3dMode() !== 'off'
}

const DARK_BG = '#0a0d10'
const DARK_FOG = '#0a0d10'

type SkyLike = THREE.Mesh & {
  material: THREE.ShaderMaterial & { uniforms: Record<string, { value: unknown }> }
}

function isSky(o: THREE.Object3D): o is SkyLike {
  const mat = (o as THREE.Mesh).material
  return !!mat && !Array.isArray(mat) && !!(mat as THREE.ShaderMaterial).uniforms?.sunPosition
}

/**
 * 场景级暗色化（幂等）：隐藏大气 Sky、压暗方向光/环境光、换近黑背景与雾。
 * 场景自身被复用于多次装载，所以用 userData 打标防重复压暗；只改观感不改几何。
 */
export function palantirDarken(scene: THREE.Scene): void {
  if (scene.userData.__palantirDark) return
  const lights: Array<{ light: THREE.Light; intensity: number }> = []
  const ground: Array<{ mat: THREE.MeshStandardMaterial; color: THREE.Color }> = []
  const grids: Array<{ mat: THREE.Material; color: THREE.Color | null }> = []
  scene.traverse((o) => {
    if (isSky(o)) o.visible = false
    if ((o as THREE.Light).isLight) {
      const light = o as THREE.Light
      lights.push({ light, intensity: light.intensity })
      light.intensity *= 0.3
    }
    const mesh = o as THREE.Mesh
    const mat = mesh.material
    if (mesh.geometry?.type === 'PlaneGeometry' && mat && !Array.isArray(mat)) {
      const m = mat as THREE.MeshStandardMaterial
      if (m.map) {
        ground.push({ mat: m, color: m.color.clone() })
        m.color.set('#3f474f') // 台面压暗，防止白天草地纹理继续发亮
      }
    }
    if ((o as THREE.Object3D).type === 'GridHelper' && mat && !Array.isArray(mat)) {
      const m = mat as THREE.Material & { color?: THREE.Color }
      grids.push({ mat: m, color: m.color ? m.color.clone() : null })
      m.color?.set('#2b3b3f')
      ;(m as THREE.Material & { opacity: number }).opacity = 0.45
      m.transparent = true
    }
  })
  // 青绿侧光：Palantir 的白色线框需要一条冷光勾边，不然全黑只剩轮廓
  const rim = new THREE.DirectionalLight(TOKEN.accent, 0.45)
  rim.position.set(-60, 40, 30)
  scene.add(rim)

  const fog = scene.fog
  const bg = scene.background
  scene.background = new THREE.Color(DARK_BG)
  scene.fog =
    fog instanceof THREE.Fog
      ? new THREE.Fog(DARK_FOG, fog.near, Math.max(fog.far * 0.85, fog.near + 50))
      : new THREE.Fog(DARK_FOG, 160, 900)
  scene.environmentIntensity = Math.min(scene.environmentIntensity ?? 1, 0.12)

  scene.userData.__palantirDark = { lights, ground, grids, bg, fog, rim, env: scene.environmentIntensity }
}

/** 每帧把曝光压到暗色档（视图层切换场景时会重设曝光，故不缓存）。 */
export function palantirExposure(renderer: THREE.WebGLRenderer): void {
  renderer.toneMappingExposure = 0.72
}

/** 当前场景是否需要暗色化（走廊本身已是近黑，不重复压）。 */
export function shouldDarken(scene: THREE.Scene): boolean {
  return scene.background instanceof THREE.Color && scene.background.getHexString() !== TOKEN.bgRoot.replace('#', '')
}

export interface QuadCameras {
  top: THREE.PerspectiveCamera
  rear: THREE.PerspectiveCamera
}

export function createQuadCameras(): QuadCameras {
  const top = new THREE.PerspectiveCamera(48, 1, 0.1, 800)
  const rear = new THREE.PerspectiveCamera(62, 1, 0.1, 800)
  top.layers.enable(1)
  top.layers.enable(2)
  rear.layers.enable(1)
  rear.layers.enable(2)
  return { top, rear }
}

/**
 * 四分屏渲染：TL=轨道主视角 / TR=机载相机 / BL=顶视 / BR=后视。
 * 单 renderer + scissor，四遍几何；与 dualview 同口径（CSS px，three 内部乘 DPR）。
 */
export function renderQuad(
  renderer: THREE.WebGLRenderer,
  scene: THREE.Scene,
  main: THREE.PerspectiveCamera,
  fpv: THREE.PerspectiveCamera,
  cams: QuadCameras,
  actor: THREE.Vector3,
  headingRad: number,
): void {
  const size = new THREE.Vector2()
  renderer.getSize(size)
  const w = Math.max(8, Math.floor(size.x))
  const h = Math.max(8, Math.floor(size.y))
  const halfW = Math.floor(w / 2)
  const halfH = Math.floor(h / 2)

  const forward = new THREE.Vector3(Math.sin(headingRad), 0, -Math.cos(headingRad))
  cams.top.position.set(actor.x, actor.y + 70, actor.z + 0.01)
  cams.top.up.set(0, 0, -1)
  cams.top.lookAt(actor)
  cams.rear.position.copy(actor).addScaledVector(forward, -9).add(new THREE.Vector3(0, 3.4, 0))
  cams.rear.lookAt(actor.clone().addScaledVector(forward, 4).add(new THREE.Vector3(0, 1.2, 0)))

  for (const cam of [main, fpv, cams.top, cams.rear]) {
    cam.aspect = halfW / halfH
    cam.updateProjectionMatrix()
    syncCameraFov(cam)
  }

  renderer.setScissorTest(true)
  const cells: Array<[THREE.Camera, number, number]> = [
    [main, 0, halfH],
    [fpv, halfW, halfH],
    [cams.top, 0, 0],
    [cams.rear, halfW, 0],
  ]
  for (const [cam, x, y] of cells) {
    renderer.setViewport(x, y, halfW, halfH)
    renderer.setScissor(x, y, halfW, halfH)
    renderer.render(scene, cam)
  }
  renderer.setScissorTest(false)
  renderer.setViewport(0, 0, w, h)
}

/**
 * 航线编辑器 schematic 底图：把实景俯视快照重绘为「近黑底 + 青绿边线」。
 * 只做一次（场景装载时），代价 = 一次全画布像素遍历；边沿用 4 邻域 luma 差，
 * 避免引入完整 Sobel 的额外分支。返回 dataURL 供 SVG <image> 复用既有映射。
 */
export function schematicDataUrl(source: HTMLCanvasElement): string {
  const w = source.width
  const h = source.height
  const cv = document.createElement('canvas')
  cv.width = w
  cv.height = h
  const g = cv.getContext('2d')
  if (!g) return source.toDataURL('image/png')
  g.drawImage(source, 0, 0)
  const img = g.getImageData(0, 0, w, h)
  const d = img.data
  const luma = new Float32Array(w * h)
  for (let i = 0, p = 0; i < d.length; i += 4, p += 1) {
    luma[p] = 0.299 * d[i] + 0.587 * d[i + 1] + 0.114 * d[i + 2]
  }
  // 快照背景（俯视相机拉到地面外的天/空画布）接近纯白；它不是地形，
  // 若参与边沿会得到两条贯穿全图的假轮廓线，这里整体抹掉。
  const isBg = (p: number): boolean => luma[p] > 232
  const edge = new Float32Array(w * h)
  let maxEdge = 1
  for (let y = 1; y < h - 1; y += 1) {
    for (let x = 1; x < w - 1; x += 1) {
      const p = y * w + x
      if (isBg(p) || isBg(p + 1) || isBg(p - 1) || isBg(p + w) || isBg(p - w)) continue
      const dx = Math.abs(luma[p + 1] - luma[p - 1])
      const dy = Math.abs(luma[p + w] - luma[p - w])
      const v = dx + dy
      edge[p] = v
      if (v > maxEdge) maxEdge = v
    }
  }
  const teal = { r: 0x4d, g: 0xbf, b: 0xaa }
  for (let p = 0; p < luma.length; p += 1) {
    const base = isBg(p) ? 8 : 10 + luma[p] * 0.055 // 近黑底，保留微弱地形明暗
    const strength = Math.min(1, edge[p] / (maxEdge * 0.32))
    const i = p * 4
    d[i] = Math.round(base + (teal.r - base) * strength * 0.9)
    d[i + 1] = Math.round(base + (teal.g - base) * strength * 0.9)
    d[i + 2] = Math.round(base + (teal.b - base) * strength * 0.9)
    d[i + 3] = 255
  }
  g.putImageData(img, 0, 0)
  return cv.toDataURL('image/png')
}

/** 与场景美术调色同源的地面/网格暗色值（供需要单独改台面的视图复用）。 */
export const PROTO = {
  ground: SCENE.ground,
  accent: TOKEN.accent,
} as const

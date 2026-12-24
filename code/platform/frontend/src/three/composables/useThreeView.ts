import * as THREE from 'three'
import { syncCameraFov } from '@/three/scenes/replica'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { onBeforeUnmount, watch, type Ref, shallowRef, type ShallowRef } from 'vue'
import { SCENE, TOKEN } from '@/three/palette'

/**
 * three.js 视图生命周期（票据 07 渲染基线）：ACES 色调映射、柔阴影、雾、
 * RAF 循环、容器自适应、卸载时释放。回调每帧调用（dt 秒）。
 */
export interface ThreeView {
  scene: ShallowRef<THREE.Scene>
  camera: ShallowRef<THREE.PerspectiveCamera>
  renderer: ShallowRef<THREE.WebGLRenderer>
  controls: ShallowRef<OrbitControls>
  onFrame: (cb: (dt: number) => void) => void
  /** 接管渲染步（票据 15 双视口）：设置后默认单相机渲染不再执行；传 null 还原。 */
  setRenderHook: (fn: ((r: THREE.WebGLRenderer, dt: number) => void) | null) => void
}

export function useThreeView(container: Ref<HTMLElement | null>): ThreeView {
  const scene = shallowRef<THREE.Scene>()
  const camera = shallowRef<THREE.PerspectiveCamera>()
  const renderer = shallowRef<THREE.WebGLRenderer>()
  const controls = shallowRef<OrbitControls>()
  const frameCbs: Array<(dt: number) => void> = []
  let raf = 0
  let last = 0
  let disposed = false
  const cleanupFns: Array<() => void> = []
  let renderHook: ((r: THREE.WebGLRenderer, dt: number) => void) | null = null

  function onFrame(cb: (dt: number) => void) {
    frameCbs.push(cb)
  }

  function setRenderHook(fn: ((r: THREE.WebGLRenderer, dt: number) => void) | null) {
    renderHook = fn
  }

  // 容器就绪即装配（onMounted 时容器可能还不在 DOM，如 v-if 面板晚挂载 → watch 补建）
  watch(
    container,
    (el) => {
      if (el && !scene.value && !disposed) setup(el)
    },
    { immediate: true },
  )

  function setup(el: HTMLElement) {
    const width = el.clientWidth || 800
    const height = el.clientHeight || 500

    const s = new THREE.Scene()
    s.background = new THREE.Color(TOKEN.bgRoot)
    s.fog = new THREE.Fog(TOKEN.bgRoot, 120, 420)

    const cam = new THREE.PerspectiveCamera(55, width / height, 0.1, 2000)
    cam.position.set(28, 22, 34)

    const r = new THREE.WebGLRenderer({ antialias: true })
    r.setPixelRatio(Math.min(window.devicePixelRatio, 2)) // 性能红线：pixelRatio≤2
    r.setSize(width, height)
    r.shadowMap.enabled = true
    r.shadowMap.type = THREE.PCFSoftShadowMap
    r.toneMapping = THREE.ACESFilmicToneMapping
    r.toneMappingExposure = 1.05
    r.localClippingEnabled = true // Replica 顶棚裁切（票据 15）
    el.appendChild(r.domElement)

    const c = new OrbitControls(cam, r.domElement)
    c.enableDamping = true
    c.maxPolarAngle = Math.PI / 2 - 0.02
    c.enablePan = false // 复测：禁平移——拖拽平移会把视线拖出场景（俯视目标恒锁定场景中心）

    // 光照基线：环境光 + 主方向光（柔阴影，2048 红线）
    s.add(new THREE.HemisphereLight(SCENE.lightSky, SCENE.lightGround, 0.85))
    const sun = new THREE.DirectionalLight(SCENE.sunWarm, 2.2)
    sun.position.set(60, 90, 40)
    sun.castShadow = true
    sun.shadow.mapSize.set(2048, 2048)
    sun.shadow.camera.left = -120
    sun.shadow.camera.right = 120
    sun.shadow.camera.top = 120
    sun.shadow.camera.bottom = -120
    s.add(sun)

    const resize = () => {
      if (!el) return
      const w = el.clientWidth
      const h = el.clientHeight
      if (w === 0 || h === 0) return
      cam.aspect = w / h
      syncCameraFov(cam) // 票84b:恒定水平 fov(窄窗竖直 fov 补偿,防「模型变细」读感)
      cam.updateProjectionMatrix()
      r.setSize(w, h)
    }
    const ro = new ResizeObserver(resize)
    ro.observe(el)
    // 票105 修:window resize 兜底——ResizeObserver 之外的第二触发源(全屏进/出会发 window
    // resize;个别内核 RO 对 top-layer 尺寸变化不投递时画布仍能随动)
    window.addEventListener('resize', resize)

    const loop = (now: number) => {
      raf = requestAnimationFrame(loop)
      const dt = last ? Math.min((now - last) / 1000, 0.1) : 0.016
      last = now
      for (const cb of frameCbs) cb(dt)
      c.update()
      if (renderHook) renderHook(r, dt)
      else r.render(s, cam)
    }
    raf = requestAnimationFrame(loop)

    scene.value = s
    camera.value = cam
    renderer.value = r
    controls.value = c

    cleanupFns.push(() => {
      ro.disconnect()
      window.removeEventListener('resize', resize)
      cancelAnimationFrame(raf)
      r.dispose()
      el.removeChild(r.domElement)
    })
  }

  onBeforeUnmount(() => {
    disposed = true
    cancelAnimationFrame(raf)
    for (const fn of cleanupFns) fn()
  })

  return {
    scene: scene as ShallowRef<THREE.Scene>,
    camera: camera as ShallowRef<THREE.PerspectiveCamera>,
    renderer: renderer as ShallowRef<THREE.WebGLRenderer>,
    controls: controls as ShallowRef<OrbitControls>,
    onFrame,
    setRenderHook,
  }
}

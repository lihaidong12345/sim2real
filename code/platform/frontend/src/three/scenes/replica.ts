import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js'
import { Sky } from 'three/examples/jsm/objects/Sky.js'
import type { MeshInfo, SplatInfo } from '@/three/sceneOptions'
import type { DropInViewer as GsDropInViewer } from '@mkkellogg/gaussian-splats-3d'
import { presentMode, wireVariant, type PresentMode } from './presentMode'
import { SCENE } from '@/three/palette'

/** 票49 present-aware 取景：splat 就绪时返回楼心 eye-level 预设，否则 mesh 陡俯视预设。
 *  switchMode/applyCamera 的任何重应用链路（场景重应用/任务选择/回放 attach）统一走这里，
 *  不得直接读 viewPreset——否则 splat 会话里用户视野被拽回 mesh 预设（验收项 1/2/6 根因）。
 *  票58：wireframe 档 splat 在幕，取景同 splat 口径。 */
export function replicaViewPreset(replica: Pick<ReplicaScene, 'viewPreset' | 'splatReady' | 'splatViewPreset'>): {
  target: THREE.Vector3
  position: THREE.Vector3
} {
  return (presentMode.value === 'splat' || presentMode.value === 'wireframe') && replica.splatReady && replica.splatViewPreset
    ? replica.splatViewPreset
    : replica.viewPreset
}

/** 票49 验收二轮：splat「照片感」相机手感。窄 FOV 治拖转透视变形（「形状变换/竖着」观感
 *  =55° 广角近距 keystone）；极角下限禁近乎俯视（无顶盖空心壳的读感来源）；最近距离防
 *  近场 splat 爆框。mesh/走廊一律还原 MESH_VIEW_FEEL。 */
export interface ViewFeel {
  fov: number
  minPolarAngle: number
  minDistance: number
  maxDistance: number
}
export const MESH_VIEW_FEEL: ViewFeel = { fov: 55, minPolarAngle: 0, minDistance: 1.2, maxDistance: 60 }
export const SPLAT_VIEW_FEEL: ViewFeel = {
  fov: 32,
  minPolarAngle: (35 * Math.PI) / 180,
  // ≥楼对角半距 sqrt(20²+9²)≈22m：环绕轨迹不切入楼角（楼长 40m 的半长 20m）
  minDistance: 25,
  maxDistance: 150,
}

export function isSplatPresenting(replica: Pick<ReplicaScene, 'splatReady' | 'splatViewPreset'>): boolean {
  return (
    (presentMode.value === 'splat' || presentMode.value === 'wireframe') &&
    replica.splatReady &&
    !!replica.splatViewPreset
  )
}

/** 参考纵横比:ViewFeel.fov 的语义=「16:9 画布下的竖直 fov」(全部历史手感值按此调定)。 */
const VIEW_FEEL_REF_ASPECT = 16 / 9

/** 票84b:按画布纵横比换算实际竖直 fov,恒定水平视角——监控双视图窄窗(纵横比~1.2,
 *  水平 fov 仅 ~66°)同机位下洞壁/楼壁收敛比预览(1.7+,~82°)陡,读感「模型/隧道变细」
 *  (几何实测=原档逐面一致,非缩放)。16:9 画布换算回原值,冻结观感零漂移。
 *  resize 与 applyViewFeel 都要走本函数。 */
export function syncCameraFov(cam: THREE.PerspectiveCamera): void {
  const base = typeof cam.userData.baseVfov === 'number' ? cam.userData.baseVfov : cam.fov
  const hfovHalf = Math.tan((base * Math.PI) / 360) * VIEW_FEEL_REF_ASPECT
  const aspect = cam.aspect || VIEW_FEEL_REF_ASPECT
  const vfov = (Math.atan(hfovHalf / aspect) * 360) / Math.PI
  if (Math.abs(cam.fov - vfov) > 1e-4) {
    cam.fov = vfov
    cam.updateProjectionMatrix()
  }
}

export function applyViewFeel(
  cam: THREE.PerspectiveCamera,
  ctl: { minPolarAngle: number; minDistance: number; maxDistance: number },
  feel: ViewFeel,
): void {
  cam.userData.baseVfov = feel.fov
  syncCameraFov(cam)
  ctl.minPolarAngle = feel.minPolarAngle
  ctl.minDistance = feel.minDistance
  ctl.maxDistance = feel.maxDistance
}

/**
 * Replica 实景独立场景（票据 15 反馈②）：不再与电力走廊共场景/共光照。
 * 室内 IBL（RoomEnvironment）+ 顶棚水平裁切 = 俯视"剖面"效果（对标风格图左侧剖切房间）。
 * 票49：mesh 恒加载（bbox/小地图/航线/碰撞口径不变）；meta.splat 存在时后台加载
 * GaussianSplats3D DropInViewer，ICP 对齐矩阵挂同一位置，「呈现」开关只切可见性。
 */
export interface ReplicaScene {
  scene: THREE.Scene
  /** 模型加载完成后的包围盒（已平移至 x/z 居中，y 保持地面=0）；失败返回 null。 */
  load(): Promise<THREE.Box3 | null>
  /** 俯视/小地图共用的顶棚裁切面（y < ceilingY 可见）。 */
  ceilingPlane: THREE.Plane
  /** 相机预设：俯视轨道目标/机位（模型加载后才有意义）。 */
  viewPreset: { target: THREE.Vector3; position: THREE.Vector3 }
  /** 第一人称相机与深度对应的远平面（室内尺度）。 */
  fpvFar: number
  /** 票51：本场景取景手感（mesh 场景=常量配方；纯 splat 场景按 bbox 派生）。 */
  viewFeel: ViewFeel
  /** 票58：mesh 档取景手感（室内=常量配方；outdoorStage 场景按 bbox 派生——
   *  室内常量 maxDistance 60m 会把相机硬拽进楼心树丛,390m 楼不适用）。 */
  meshViewFeel: ViewFeel
  /** 票49：场景是否声明 splat 呈现资产。 */
  hasSplat: boolean
  /** 票58：splat 是否为默认呈现档。meshless 场景恒真（票51）；有 glb 时由 meta.mesh.present.default==='splat'
   *  声明（mill19：splat 仍是默认呈现档，mesh 档按需）。视图层据此在装载后自动进 splat。 */
  splatDefault: boolean
  /** 票58：本场景是否有 glb 网格资产（wireframe 档可用性）。 */
  hasMesh: boolean
  /** 票49：splat 相机预设（楼心 eye-level；进入 splat 呈现时套用，未就绪为 null）。 */
  splatViewPreset: { target: THREE.Vector3; position: THREE.Vector3 } | null
  /** 票49：splat 是否已就绪（加载成功）。 */
  splatReady: boolean
  /** 票50：模型装载矩阵（-90°X 立起+居中落地），同帧资产（碰撞凸包）复用做零对位叠加；未加载为 null。
   *  票51 曾为纯 splat 场景设单位阵；票56 改 RotX(−90°)=Gazebo 系→平台系（碰撞图层 OBJ 对位
   *  splat），meshless splat 渲染路径不消费该矩阵（full=align），零波及。 */
  get modelMatrix(): THREE.Matrix4 | null
  /** 票84：已装载模型根（观察点双击聚焦的射线命中体；未装载/纯 splat 为 null）。 */
  get model(): THREE.Object3D | null
  /** 票49：幂等加载 splat（load() 内已自动启动，重复调用复用同一 promise）；失败返回 false。 */
  loadSplat(): Promise<boolean>
  /** 票49/58：切换呈现（mesh|splat|wireframe）。splat 未就绪/加载失败时由视图层回退。 */
  setPresent(mode: PresentMode): void
  dispose(): void
}

export function buildReplicaScene(
  renderer: THREE.WebGLRenderer,
  // 票据 29：默认实景 = 平台重建的 replica_office_0（与场景库/M3 同源）；旧 visual.glb 仅作兜底产物（票据 32 清理）
  glbUrl = '/assets/replica/replica_office_0.glb',
  splat?: SplatInfo,
  // 票58：meta.mesh 呈现信息（mill19_mesh_build 产物）——recenter=false 走户外台直载路径
  mesh?: MeshInfo,
  // 票76续：地面基准场景 z（meta.ground_z_m,后端显式声明）。null/undefined=旧场景回退 bbox min。
  groundZ?: number | null,
  // 票131：视觉地基（apron 网格，scene_registry 的 meta.ground）——与场景 glb 同帧叠加，
  // 补上摄影测量壳体与程序化平面之间的敞口（物理侧同源 ground_terrain.npz apron）。
  groundUrl?: string | null,
): ReplicaScene {
  const scene = new THREE.Scene()
  scene.background = new THREE.Color(SCENE.replicaBg) // 浅灰画布（风格图为浅底室内），走廊的近黑雾不适用于室内
  scene.environmentIntensity = 0.55

  // 室内光照基线：IBL 环境光 + 柔和方向光补阴影层次（Replica 为闭合室内，走廊那套日光不通用）
  const pmrem = new THREE.PMREMGenerator(renderer)
  const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture
  scene.environment = envTex
  const fill = new THREE.DirectionalLight(SCENE.lightWhite, 1.1)
  fill.position.set(4, 9, 3)
  scene.add(fill)
  const fill2 = new THREE.DirectionalLight(SCENE.lightCool, 0.5)
  fill2.position.set(-5, 7, -4)
  scene.add(fill2)

  const ceilingY = { value: 2.6 } // load() 后按包围盒修正
  const ceilingPlane = new THREE.Plane(new THREE.Vector3(0, -1, 0), ceilingY.value)

  const viewPreset = {
    target: new THREE.Vector3(0, 1.1, 0),
    position: new THREE.Vector3(4.2, 6.5, 7.5),
  }

  // —— 票49：splat 呈现状态（加载/就绪/切换全在场景内，视图只读状态 + 调 setPresent） ——
  let model: THREE.Object3D | null = null
  let modelMatrix: THREE.Matrix4 | null = null // 票50：装载定型后的 matrixWorld 快照
  let splatObject: (THREE.Object3D & { dispose(): Promise<void>; removeFromParent(): void }) | null = null
  let splatLoadPromise: Promise<boolean> | null = null
  let splatReady = false
  const hasSplat = !!splat?.url
  let splatViewPreset: { target: THREE.Vector3; position: THREE.Vector3 } | null = null
  // 票51 纯 splat 场景（无 glb）：meshless 路径，stage/取景/手感全部按 meta.splat.bbox 派生
  const hasMesh = glbUrl.length > 0
  // 票58：glb 声明不重定心（mill19）——glb 已烘焙平台系绝对坐标（Gazebo z-up 系 RotX(−90°) 回正），
  // 与 splat(full=align)/遥测 enuToScene 同帧；mesh 走户外台直载路径（不居中不落地）。
  const outdoorStage = !!(hasMesh && splat?.url && mesh?.present?.recenter === false)
  // splat 对齐矩阵语义：meshless 与户外台直载都是「align→平台系绝对坐标」直用；
  // 室内 mesh 场景（office/南楼）align 是 ICP 到 glb 局部系的产物，须叠装载矩阵。
  const splatAbsolute = !hasMesh || outdoorStage
  // 票58：splat 默认呈现档（isSplatOnly 语义推广）——meshless 恒真；mill19 由 meta.mesh 声明
  const splatDefault = hasSplat && splatAbsolute && (!hasMesh || mesh?.present?.default === 'splat')
  const splatBox = splat?.bbox
    ? new THREE.Box3(new THREE.Vector3(...splat.bbox.min), new THREE.Vector3(...splat.bbox.max))
    : null
  const viewFeel: ViewFeel = splatAbsolute
    ? (() => {
        const size = splatBox?.getSize(new THREE.Vector3()) ?? new THREE.Vector3(60, 20, 60)
        const halfDiag = size.length() / 2
        return {
          fov: 32,
          minPolarAngle: SPLAT_VIEW_FEEL.minPolarAngle,
          minDistance: Math.max(10, halfDiag * 1.15),
          maxDistance: Math.max(200, Math.max(size.x, size.z) * 4),
        }
      })()
    : SPLAT_VIEW_FEEL

  let meshViewFeel: ViewFeel = outdoorStage
    ? viewFeel // 票58:outdoorStage 的 mesh 档沿用 bbox 派生手感(室内 60m 帽会把相机拽进楼里)
    : MESH_VIEW_FEEL

  let capMesh: THREE.Mesh | null = null // 顶棚盖板（室内剖面特性），splat 模式一并隐藏
  // 票58：mesh 变体（variant_* 命名节点）+ 线框孪生（X-ray 青色三角线，collider-forge 风格）
  interface MeshVariant {
    name: string
    solid: THREE.Mesh
    wire: THREE.Mesh
  }
  const variants: MeshVariant[] = []
  let wireMat: THREE.MeshBasicMaterial | null = null

  /** 票73:呈现档按场景能力收敛——presentMode 是跨场景全局单例,mill19(splat 默认档)
   *  自动切 'splat' 后再进纯 mesh 场景(南楼/office/hotel,hasSplat=false),'splat' 残留
   *  会让实体/线框全隐而 splat 不存在 → 空场景(碰撞层不受呈现档控制,即用户实测的
   *  「偶发只加载碰撞体不加载模型,刷新才好」;刷新重置全局档为 mesh 故自愈)。
   *  'splat' 对无 splat 资产的场景无意义,一律按 mesh 渲染。 */
  function coercePresent(mode: PresentMode): PresentMode {
    return mode === 'splat' && !hasSplat ? 'mesh' : mode
  }

  function effectivePresent(): PresentMode {
    return coercePresent(presentMode.value)
  }

  function applyPresentVisibility() {
    const mode = effectivePresent()
    const splatActive = (mode === 'splat' || mode === 'wireframe') && splatReady
    if (model) model.visible = !(mode === 'splat' && splatReady)
    if (splatObject) splatObject.visible = splatActive
    if (capMesh) capMesh.visible = !splatActive
    // 变体可见性：mesh=默认档实体；wireframe=选中档线框孪生（其余隐藏）。
    // 无 variant_* 命名（office/南楼单模）时实体全显，线框孪生同样全显。
    const hasNamed = variants.some((v) => v.name.startsWith('variant_'))
    const defName = mesh?.mesh_default ?? variants[0]?.name ?? ''
    const wireName = variants[Math.min(wireVariant.value, variants.length - 1)]?.name ?? defName
    for (const v of variants) {
      v.solid.visible = mode === 'mesh' && (!hasNamed || v.name === defName)
      v.wire.visible = mode === 'wireframe' && (!hasNamed || v.name === wireName)
    }
  }

  /** 票58：为模型逐 mesh 建线框孪生（兄弟节点同变换，共享几何）。variant_* 命名=mill19 三档。
   *  票99：默认色 青色→中性灰、透明度 0.85→0.35——与碰撞层 kept(青绿)同族同明度,
   *  用户实测「两开非常混乱」;线框降为背景纹理感,碰撞层青绿保持主角,图例见 MonitorView。 */
  function setupVariants(root: THREE.Object3D, info?: MeshInfo) {
    const mat = new THREE.MeshBasicMaterial({
      wireframe: true,
      color: new THREE.Color(info?.wire_color ?? SCENE.wire),
      depthTest: false, // X-ray：叠 splat 时线框不被深度吞（与票50 碰撞图层同技法，renderOrder 让位碰撞层）
      transparent: true,
      opacity: 0.35,
    })
    wireMat = mat
    root.traverse((o) => {
      const m = o as THREE.Mesh
      if (!m.isMesh) return
      const twin = new THREE.Mesh(m.geometry, mat)
      twin.name = `${m.name || 'mesh'}__wire`
      twin.renderOrder = 8 // 碰撞图层=9，碰撞线框保持最上
      twin.visible = false
      twin.position.copy(m.position)
      twin.quaternion.copy(m.quaternion)
      twin.scale.copy(m.scale)
      const srcMat = Array.isArray(m.material) ? m.material[0] : m.material
      if (srcMat?.clippingPlanes?.length) mat.clippingPlanes = [...srcMat.clippingPlanes]
      m.parent?.add(twin)
      variants.push({ name: m.name, solid: m, wire: twin })
    })
  }

  /** DropInViewer 独立加载：动态 import（非 splat 场景零成本）；任何失败都隔离成 false。 */
  function loadSplat(): Promise<boolean> {
    if (!hasSplat) return Promise.resolve(false)
    if (splatLoadPromise) return splatLoadPromise
    splatLoadPromise = (async () => {
      try {
        if (!modelMatrix) return false
        const GS3D = await import('@mkkellogg/gaussian-splats-3d')
        const viewer = new GS3D.DropInViewer({
          gpuAcceleratedSort: false,
          sharedMemoryForWorkers: false,
          splatRenderMode: GS3D.SplatRenderMode.ThreeD,
        }) as unknown as THREE.Object3D & GsDropInViewer
        await viewer.addSplatScene(splat!.url, {
          showLoadingUI: false,
          format: GS3D.SceneFormat.Ksplat,
          inputColorSpace: 0, // 实锤：默认值会双重转换致洗白
          sphericalHarmonicsDegree: splat!.sh_degree ?? 0,
          sceneRevealMode: GS3D.SceneRevealMode.Instant,
          antialiased: true, // 票53 刀3A:Mip-Splatting 2D 滤波(经验总结 §45 遗留,干净资产首验)
        })
        // 对齐：splat系 -> glb局部系（meta.splat.align，ICP 产物）再叠加模型装载修正（-90°立起+居中落地）
        scene.updateMatrixWorld(true)
        // 票49 验收三轮：mesh 路径须叠 RotX(-90°) 库约定补偿（q 搜索实证，否则楼侧躺 90°）。
        // 票51 q-search 复验：meshless 路径（modelMatrix=I、align=解析映射 y-up 米制）下
        // full=align 即正（qsearch-RotX90.png=full·RotX(+90°)=align 唯一立起）——-90°X 约定
        // 只存在于 mesh 装载链的相互作用中,纯 splat 路径不叠加。
        // 票58：outdoorStage（mill19）与 meshless 同语义——align 直用（绝对平台系），不叠装载矩阵。
        const align = new THREE.Matrix4().fromArray(splat!.align?.matrix ?? []).transpose()
        const LIB_DATA_COMP = new THREE.Matrix4().makeRotationX(-Math.PI / 2)
        const full = splatAbsolute
          ? align.clone()
          : new THREE.Matrix4().multiplyMatrices(modelMatrix!, align).multiply(LIB_DATA_COMP)
        viewer.matrixAutoUpdate = false
        viewer.matrix.copy(full)
        viewer.visible = presentMode.value === 'splat' || presentMode.value === 'wireframe'
        scene.add(viewer)
        if (import.meta.env.DEV) {
          ;(window as unknown as { __splatDebug: unknown }).__splatDebug = {
            align: align.toArray(),
            modelMatrixWorld: modelMatrix.toArray(),
            full: full.toArray(),
            viewer: viewer,
          }
        }
        splatObject = viewer
        // 票49 相机配方：楼心 eye-level（mesh 预设是陡俯视，落在 splat 楼顶欠观测 mush 区）
        const cLocal = new THREE.Vector3(...(splat!.center ?? [0, 0, 0])).applyMatrix4(full)
        const spanTgt = new THREE.Vector3()
        if (model) new THREE.Box3().setFromObject(model).getSize(spanTgt)
        else if (splatBox) splatBox.getSize(spanTgt)
        else spanTgt.set(40, 12, 40)
        // 1.6×span：fov 32° 下满框仍有余量（55° 广角近距是「竖着/变形」观感主因）；
        // 票51 巨场景（mill19 span≈684m）上限放到 3000,不再借用南楼 150
        const dist = Math.min(3000, Math.max(12, Math.max(spanTgt.x, spanTgt.z) * 1.6))
        // 方位：训练相机平均水平方向（正立面朝外法线）。方向向量只经旋转——applyMatrix4(full)
        // 会连平移一起吃进（等价 R@(v-c)，方位偏 ~6°）；无该字段时退回 mesh 预设方位
        const dirSplat = splat!.view_dir_splat
        const dirH = (
          dirSplat
            ? new THREE.Vector3(...dirSplat).applyMatrix4(new THREE.Matrix4().extractRotation(full)).setY(0)
            : new THREE.Vector3().subVectors(viewPreset.position, viewPreset.target)
        ).setY(0).normalize()
        const el = (8 * Math.PI) / 180
        const pos = cLocal.clone()
          .addScaledVector(dirH, Math.cos(el) * dist)
          .add(new THREE.Vector3(0, Math.sin(el) * dist, 0))
        splatViewPreset = { target: cLocal.clone(), position: pos }
        splatReady = true
        applyPresentVisibility()
        return true
      } catch (e) {
        console.warn('[replica] splat 加载失败（保持 mesh）:', e)
        return false
      }
    })()
    return splatLoadPromise
  }

  function setPresent(mode: PresentMode) {
    // 票73:全局残留档在此收敛回全局单例,保证 UI 呈现 chip 与实际渲染一致
    const m = coercePresent(mode)
    presentMode.value = m
    applyPresentVisibility()
  }

  function applyClipping(root: THREE.Object3D) {
    root.traverse((o) => {
      const mesh = o as THREE.Mesh
      if (!mesh.isMesh) return
      const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
      for (const m of mats) {
        m.clippingPlanes = [ceilingPlane]
        m.clipShadows = false
      }
      mesh.castShadow = false // 57.4 万三角形：不投影（票据 07 帧率红线）
      mesh.receiveShadow = false
    })
  }

  /** 票53 刀2:程序化户外地面纹理(混凝土斑驳+低频草斑),免资产依赖、种子确定性。
   *  512² canvas 双频程值噪声;MirroredRepeat 消接缝;各向异性按 renderer 上限(≤8)。 */
  function makeOutdoorGroundTexture(): THREE.CanvasTexture {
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
    tex.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy())
    return tex
  }

  /** 票53 刀1:纯 splat 户外场景——Sky 大气散射天空 + 太阳方向光 + 地平线雾。
   *  仅 meshless 分支(南楼 mesh/走廊/office 零波及);splat 着色器无雾实现(天然免疫),
   *  雾只把台面/网格远缘淡进地平线;background 兜底地平线色防相机拉出天空盒穿帮;
   *  sky scale 1800 < 相机 far 2000(useThreeView 红线)。 */
  function setupOutdoorSky() {
    const sky = new Sky()
    sky.scale.setScalar(1800)
    const u = sky.material.uniforms
    u.turbidity.value = 6
    u.rayleigh.value = 2.6 // 刀2:加深天顶蓝(1.8 偏白)
    u.mieCoefficient.value = 0.004
    u.mieDirectionalG.value = 0.8
    // 太阳位(白天拍摄的大致钟点,视觉口径非日照复原)
    u.sunPosition.value.setFromSphericalCoords(
      1,
      THREE.MathUtils.degToRad(90 - 52),
      THREE.MathUtils.degToRad(168),
    )
    scene.add(sky)
    const sun = new THREE.DirectionalLight(SCENE.sunReplica, 2.0)
    sun.position.copy(u.sunPosition.value).multiplyScalar(500)
    scene.add(sun)
    // 雾/兜底色须贴 Sky 地平辉光的实际渲染色(近白),否则平面远缘与天空间显缝(刀3B 实测)
    const horizon = SCENE.horizon
    scene.background = new THREE.Color(horizon)
    scene.fog = new THREE.Fog(horizon, 350, 1350)
  }

  /** 票51/58 纯 splat 户外场景 stage（台面+网格按 splat bbox 派生）；outdoorStage 的 glb 直载共用。 */
  function buildOutdoorStage(box: THREE.Box3): void {
    setupOutdoorSky()
    const r = Math.max(box.max.x - box.min.x, box.max.z - box.min.z)
    const groundR = Math.max(10, r * 2.5) // 票53 刀3B:2.5r+雾收紧,平面直边在任何常规机位被雾吞掉
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(groundR * 2, groundR * 2),
      new THREE.MeshStandardMaterial({ map: makeOutdoorGroundTexture(), roughness: 0.95 }), // 票53 刀2:PBR 斑驳地面
    )
    ground.rotation.x = -Math.PI / 2
    ground.position.y = -0.02
    scene.add(ground)
    const grid = new THREE.GridHelper(groundR * 2, Math.round(groundR), SCENE.gridMajor, SCENE.gridMinor)
    ;(grid.material as THREE.Material).opacity = 0.35
    ;(grid.material as THREE.Material).transparent = true
    scene.add(grid)
    // mesh 预设取景：陡俯视全景观（meshless 无顶棚盖板/裁切语义，室内剖切特性不适用）
    const span = Math.max(r, 6)
    viewPreset.target.set(0, Math.min(1.0, box.max.y * 0.3), 0)
    viewPreset.position.set(span * 0.25, Math.max(5.5, span * 1.05), span * 0.45)
  }

  function loadSplatOnlyStage(): THREE.Box3 {
    const box = splatBox ?? new THREE.Box3(new THREE.Vector3(-50, 0, -50), new THREE.Vector3(50, 20, 50))
    buildOutdoorStage(box)
    // 票56:meshless 场景的 modelMatrix=Gazebo z-up→平台 y-up 的 RotX(−90°)——碰撞图层
    // OBJ(场景系=Gazebo 系)借它立起对位 splat。meshless splat 路径 full=align 不乘
    // modelMatrix(loadSplat 分支),故此改动唯一消费者就是碰撞图层,渲染零波及。
    modelMatrix = new THREE.Matrix4().makeRotationX(-Math.PI / 2)
    if (hasSplat) void loadSplat()
    return box
  }

  /** 票79四问:glTF 模型纹理默认 anisotropy=1,掠射角(隧道地面/砖墙等大角度斜视面)
   *  明显发糊——拉到硬件上限(封顶8,与草地台纹理同口径)。baseColor map 为主视觉。 */
  const applyTextureAniso = (root: THREE.Object3D) => {
    const maxAniso = Math.min(8, renderer.capabilities.getMaxAnisotropy())
    root.traverse((o) => {
      const mesh = o as THREE.Mesh
      if (!mesh.isMesh) return
      const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
      for (const m of mats) {
        const std = m as THREE.MeshStandardMaterial
        if (std.map) std.map.anisotropy = maxAniso
      }
    })
  }

  /** 票58：outdoorStage 的 mesh 直载——glb 烘焙平台系绝对坐标（Gazebo z-up），RotX(−90°) 回正后
   *  不重定心不落地，与 splat(full=align)/遥测同帧；splat 先启（glb 失败场景仍可用）。 */
  async function loadOutdoorStage(): Promise<THREE.Box3 | null> {
    const box = splatBox ?? new THREE.Box3(new THREE.Vector3(-50, 0, -50), new THREE.Vector3(50, 20, 50))
    buildOutdoorStage(box)
    modelMatrix = new THREE.Matrix4().makeRotationX(-Math.PI / 2) // 消费者=碰撞图层,与 meshless 同口径
    if (hasSplat) void loadSplat()
    try {
      const gltf = await new GLTFLoader().loadAsync(glbUrl)
      model = gltf.scene
      model.rotation.x = -Math.PI / 2
      applyTextureAniso(model)
      scene.add(model)
      model.updateMatrixWorld(true)
      setupVariants(model, mesh)
      applyPresentVisibility()
      await loadGround() // 票131：户外台直载同帧（glb 已烘焙绝对坐标，无居中/落地偏移）
      return new THREE.Box3().setFromObject(model)
    } catch (e) {
      console.warn('[replica] mesh glb 加载失败（保持 splat 台面）:', e)
      return splatBox
    }
  }

  /** 票131：视觉地基（apron 网格）——与场景 glb 同帧：z-up→RotX(−90°)，继承同一
   *  居中(x,z)/落地(y)偏移。只补壳体与平面之间的敞口，不覆盖观测地面纹理。 */
  async function loadGround(dx = 0, dy = 0, dz = 0): Promise<void> {
    if (!groundUrl) return
    try {
      const gltf = await new GLTFLoader().loadAsync(groundUrl)
      const g = gltf.scene
      g.rotation.x = -Math.PI / 2
      g.position.set(dx, dy, dz)
      g.traverse((o) => {
        const m = o as THREE.Mesh
        if (!m.isMesh) return
        const mats = Array.isArray(m.material) ? m.material : [m.material]
        for (const mat of mats) {
          const std = mat as THREE.MeshStandardMaterial
          std.side = THREE.DoubleSide
          if (typeof std.roughness === 'number') std.roughness = Math.max(std.roughness, 0.9)
        }
      })
      scene.add(g)
    } catch (e) {
      console.warn('[replica] 视觉地基加载失败（场景其余部分不受影响）:', e)
    }
  }

  async function load(): Promise<THREE.Box3 | null> {
    if (!hasMesh) return loadSplatOnlyStage()
    if (outdoorStage) return loadOutdoorStage()
    try {
      const gltf = await new GLTFLoader().loadAsync(glbUrl)
      const modelLoaded = gltf.scene
      model = modelLoaded
      applyClipping(modelLoaded)
      applyTextureAniso(modelLoaded) // 票79四问:掠射角纹理各向异性
      setupVariants(modelLoaded, mesh) // 票58：线框孪生（拷 clipping；variant_* 命名节点参与三档切变）
      // v1 process_mesh.py 按 Gazebo Z-up 约定导出（地板 z=0），three.js 为 Y-up：绕 X 轴 -90° 立起来
      // （复测修正：此前未转姿态，房间"侧躺"呈碎片状）
      modelLoaded.rotation.x = -Math.PI / 2
      modelLoaded.updateMatrixWorld(true)
      const raw = new THREE.Box3().setFromObject(modelLoaded)
      const c = raw.getCenter(new THREE.Vector3())
      const offX = -c.x   // x/z 居中：俯视轨道/小地图/演示航线共用同一原点
      const offZ = -c.z
      // 票76续(用户对质翻案):坡地重建的 bbox min.y=坡底碎片(南楼 -3.54),min 落地
      // 会让整栋楼悬浮≈4.5m。地面位置不做前端几何估计(轻量 p1 在结构自地面连续生长的
      // 场景失效,曾误抬 office/courtyard 地面到建筑中部)——由后端 meta.ground_z_m
      // 显式声明,场景选项随 meta 传入;缺省(旧场景/旧 glb)回退 bbox min 原行为。
      const offY = -(groundZ ?? raw.min.y) // 落地(新场景=声明的地面,旧场景=min)
      modelLoaded.position.x += offX
      modelLoaded.position.z += offZ
      modelLoaded.position.y += offY
      scene.add(modelLoaded)
      modelLoaded.updateMatrixWorld(true)
      modelMatrix = modelLoaded.matrixWorld.clone() // 票50：碰撞图层复用同一变换
      await loadGround(offX, offY, offZ) // 票131：视觉地基随同一偏移

      const finalBox = new THREE.Box3().setFromObject(model)
      const r = Math.max(finalBox.max.x - finalBox.min.x, finalBox.max.z - finalBox.min.z)
      // 票79四问:宽扁大场地(kannonzaki 146×17.9m,高跨比0.12)误判室内——天顶盖板+
      // 60m相机帽+中心target全不适配(用户「顶部平面/无法拉近」实锤)。水平跨度>50m
      // 一律户外呈现;南楼40.5/courtyard 26 等既有场景不受扰。
      // 票75:建筑类重建场景(高/跨≥0.4,南楼 22.6/40.5=0.56)走户外呈现——撤销顶棚剖切
      // (线框孪生同撤)、不建 BackSide 盖板,Sky+日照+草地台;室内房间(office/hotel,
      // 高跨比 ~0.2)维持「顶棚剖切+盖板」剖切口径(票16)。用户实测实锤:南楼在室内
      // 路径下,低于楼高的自由视角会看到盖板悬空如「假屋顶」,配合透视把立面顶边压出
      // ~25° 斜线(地面网格线同角度倾斜=相机透视而非模型倾斜),读成「楼体倾斜悬空」。
      const outdoorBuilding = finalBox.max.y >= Math.max(r, 6) * 0.4 || r > 50
      if (outdoorBuilding) {
        // 票75续:户外建筑放宽轨道半径——室内 60m 帽把 40m 楼逼在近距强透视里,
        // 竖直棱线在广角+仰视角下大幅倾斜(用户「楼体倾斜」误读的放大器);拉远后
        // 全楼入画、透视收敛,站姿一眼可读。
        meshViewFeel = { ...MESH_VIEW_FEEL, minDistance: 5, maxDistance: 400 }
        model.traverse((o) => {
          const mesh = o as THREE.Mesh
          if (!mesh.isMesh) return
          const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
          for (const m of mats) m.clippingPlanes = null
        })
        if (wireMat) wireMat.clippingPlanes = null
        setupOutdoorSky()
      } else {
        ceilingY.value = finalBox.max.y - 0.12
        ceilingPlane.constant = ceilingY.value
      }

      // 展示基座：细网格保留(落地参照);户外建筑用草地纹理+更大半径,室内房间用浅灰台
      // 票79四问:大场地(r>50)草地台贴合——半对角×1.15+5,不让平面延伸到地平
      const groundR = r > 50
        ? Math.max(10, Math.hypot(finalBox.max.x - finalBox.min.x, finalBox.max.z - finalBox.min.z) / 2 * 1.15 + 5)
        : Math.max(10, r * (outdoorBuilding ? 2.5 : 1.8))
      const ground = new THREE.Mesh(
        new THREE.PlaneGeometry(groundR * 2, groundR * 2),
        outdoorBuilding
          ? new THREE.MeshStandardMaterial({ map: makeOutdoorGroundTexture(), roughness: 0.95 }) // 票75:户外草地台(票53 刀2 同款)
          : new THREE.MeshStandardMaterial({ color: SCENE.meshNeutral, roughness: 0.95 }),
      )
      ground.rotation.x = -Math.PI / 2
      ground.position.y = -0.02
      scene.add(ground)
      const grid = new THREE.GridHelper(groundR * 2, Math.round(groundR), SCENE.gridMajor, SCENE.gridMinor)
      ;(grid.material as THREE.Material).opacity = 0.35
      ;(grid.material as THREE.Material).transparent = true
      scene.add(grid)

      const span = Math.max(r, 6) // 小资产也退到舒适观察距离
      viewPreset.target.set(0, Math.min(1.0, finalBox.max.y * 0.3), 0)
      // 陡角俯视机位（复测要求初始即俯视图）：与水平面约 60-65°。票73:建筑类场景
      // (高/跨 ≥0.4,南楼 22.6/40.5)在此机位只见屋顶平面,读成「横在地图中且悬空」
      // (模型实际站立、底沿落地,低角度实拍证)——压到 ~47° 侧俯角让屋顶+立面同框;
      // 室内房间(office/hotel,高跨比小)维持原陡俯视剖切观感。
      const tall = finalBox.max.y >= span * 0.4
      viewPreset.position.set(span * 0.25, Math.max(5.5, span * (tall ? 0.55 : 1.05)), span * 0.45)

      // 顶棚盖板：只从内部可见（BackSide）。俯视时被剔除（保持剖面），FPV 抬头不穿帮。
      // 票75:户外建筑不建盖板(室内剖切语义不适用,悬空假屋顶即用户误读来源之一)
      if (!outdoorBuilding) {
        const cap = new THREE.Mesh(
          new THREE.PlaneGeometry(finalBox.max.x - finalBox.min.x + 2, finalBox.max.z - finalBox.min.z + 2),
          new THREE.MeshBasicMaterial({ color: SCENE.wall, side: THREE.BackSide }),
        )
        cap.rotation.x = -Math.PI / 2
        cap.position.y = ceilingY.value - 0.04
        scene.add(cap)
        capMesh = cap
        capMesh.visible = presentMode.value !== 'splat' || !splatReady
      }

      // 票49：splat 后台预载（默认仍是 mesh；就绪后开关才可切）。matrixWorld 此时已定型。
      if (hasSplat) void loadSplat()
      applyPresentVisibility() // 票58：按当前呈现档收敛变体/线框可见性
      return finalBox
    } catch {
      return null
    }
  }

  return {
    scene,
    load,
    ceilingPlane,
    viewPreset,
    fpvFar: 80,
    viewFeel,
    meshViewFeel,
    hasSplat,
    splatDefault,
    hasMesh,
    get splatViewPreset() {
      return splatViewPreset
    },
    get splatReady() {
      return splatReady
    },
    get modelMatrix() {
      return modelMatrix
    },
    get model() {
      return model
    },
    loadSplat,
    setPresent,
    dispose() {
      pmrem.dispose()
      envTex.dispose()
      wireMat?.dispose() // 票58：线框孪生材质（几何与实体共享，随下方遍历释放）
      if (splatObject) {
        void splatObject.dispose().catch(() => {})
        splatObject.removeFromParent()
        splatObject = null
      }
      scene.traverse((o) => {
        const mesh = o as THREE.Mesh
        if (mesh.isMesh) {
          mesh.geometry.dispose()
          const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
          for (const m of mats) m.dispose()
        }
      })
    },
  }
}

import * as THREE from 'three'
import { OBJLoader } from 'three/examples/jsm/loaders/OBJLoader.js'
import { api, type CollisionManifestDTO } from '@/api/client'
import { TOKEN } from '@/three/palette'

/**
 * 票50 碰撞体叠加图层:CoACD 碰撞凸包 OBJ 叠加在监控实景上——「机体撞上不可见碰撞体」
 * 类排障(C33 实录)与净空验证从盲测变肉眼可见。物理仿真零改动(纯呈现图层)。
 *  - 按需加载:开关首次打开才拉 manifest + 全部 obj(hotel 47 块共 ~0.6MB),不影响首帧;
 *  - 两档样式:半透明=原位鬼影(吃遮挡) / 线框=X-ray 穿透实景(renderOrder 仅低于轨迹线);
 *  - airfiller_* 停用块红色,与保留块视觉隔离(停用填充块历史陷阱的可视化);
 *  - layer 2:仅主相机渲染(FPV/小地图相机 layer 0,同轨迹线票47 口径);
 *  - 对齐:碰撞 OBJ 与 glb 同为 Gazebo Z-up 帧,复用模型装载矩阵(-90°X 立起+居中落地),
 *    matrixAutoUpdate=false 直接拷贝——与 mesh/splat 像素级同帧,零对位成本。
 */

export type CollisionStyle = 'transparent' | 'wireframe'

const KEPT_COLOR = TOKEN.accent // 保留块:平台主色(与轨迹线同族)
const AIRFILLER_COLOR = TOKEN.alert // 停用块:红色警示

/** 票64:碰撞图层档位跨会话/跨场景记忆。首次(无存储)默认半透明开——mill19 有
 *  可渲染碰撞参照物后,「撞上不可见碰撞体」类排障从第一步点开关变为即开即见;
 *  用户手动循环后记住选择,程序性回退(加载失败/无几何)不写存储,不污染记忆。 */
export type SavedCollisionMode = 'off' | CollisionStyle
const COLLISION_MODE_KEY = 'sim2real.collision-mode'

export function loadSavedCollisionMode(): SavedCollisionMode {
  try {
    const v = localStorage.getItem(COLLISION_MODE_KEY)
    if (v === 'off' || v === 'transparent' || v === 'wireframe') return v
  } catch { /* 隐私模式等 localStorage 不可用:走默认 */ }
  return 'transparent'
}

export function saveCollisionMode(m: SavedCollisionMode): void {
  try {
    localStorage.setItem(COLLISION_MODE_KEY, m)
  } catch { /* 同上,记忆失败不影响功能 */ }
}

export interface CollisionLayer {
  /** 幂等显示:首次调用拉取清单与全部 obj,之后仅切样式。返回块数(0=该场景无碰撞几何)。 */
  show(style: CollisionStyle): Promise<number>
  setStyle(style: CollisionStyle): void
  hide(): void
  /** 票52:最近一次加载的清单(含 CoACD 报告摘要),报告面板数据源;未加载为 null。 */
  get manifest(): CollisionManifestDTO | null
  /** 释放几何/材质与缓存(换景时整场景 dispose 兜底,卸载时显式调用)。 */
  dispose(): void
}

export function createCollisionLayer(
  scene: THREE.Scene,
  sceneId: string,
  getModelMatrix: () => THREE.Matrix4 | null,
): CollisionLayer {
  const group = new THREE.Group()
  group.name = 'collisionLayer'
  group.visible = false
  group.matrixAutoUpdate = false
  scene.add(group)

  const keptTransparent = new THREE.MeshBasicMaterial({
    color: KEPT_COLOR, transparent: true, opacity: 0.28, depthWrite: false,
  })
  // 票99:停用件(airfiller,无物理)降透明度退为背景信息——⑧补测⑤ 用户把红色读作「盖住」,
  // 语义=已放开;图例(MonitorView)明示「停用·无物理」。
  const airTransparent = new THREE.MeshBasicMaterial({
    color: AIRFILLER_COLOR, transparent: true, opacity: 0.15, depthWrite: false,
  })
  const keptWire = new THREE.MeshBasicMaterial({
    color: KEPT_COLOR, wireframe: true, depthTest: false, transparent: true, opacity: 0.85,
  })
  const airWire = new THREE.MeshBasicMaterial({
    color: AIRFILLER_COLOR, wireframe: true, depthTest: false, transparent: true, opacity: 0.55,
  })

  let style: CollisionStyle = 'transparent'
  let loaded = false
  let loading: Promise<number> | null = null
  let count = 0
  let manifest: CollisionManifestDTO | null = null

  function applyStyle() {
    group.traverse((o) => {
      const mesh = o as THREE.Mesh
      if (!mesh.isMesh) return
      mesh.material = mesh.userData.kind === 'airfiller'
        ? (style === 'wireframe' ? airWire : airTransparent)
        : (style === 'wireframe' ? keptWire : keptTransparent)
    })
  }

  async function loadAll(): Promise<number> {
    manifest = await api.sceneCollisionManifest(sceneId)
    if (!manifest.chunks.length) return 0
    const loader = new OBJLoader()
    // 票56 帧重建后缓存击穿:FileResponse 无 Cache-Control,浏览器按启发式缓存旧 OBJ
    // (Last-Modified 越老判得越"新鲜"),资产重建后页面仍渲旧几何——每次图层装载带
    // nonce 强制回源;后端端点已同步 Cache-Control: no-cache 语义,双保险。
    const nonce = Date.now()
    const parts = await Promise.all(
      manifest.chunks.map((c) => loader.loadAsync(`${c.url}${c.url.includes('?') ? '&' : '?'}_=${nonce}`).then((g) => ({ c, g }))),
    )
    for (const { c, g } of parts) {
      g.traverse((o) => {
        const mesh = o as THREE.Mesh
        if (!mesh.isMesh) return
        mesh.userData.kind = c.kind
        mesh.layers.set(2) // 仅主相机(FPV/小地图 layer 0 不渲染)
        mesh.renderOrder = 9 // X-ray 线框穿透实景,仍让位轨迹线(10)
        mesh.castShadow = false
        mesh.receiveShadow = false
        const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
        for (const m of mats) m.dispose() // OBJLoader 默认 Phong 即换即弃
        group.add(mesh)
      })
    }
    loaded = true
    count = manifest.chunks.length
    applyStyle()
    return count
  }

  function syncMatrix(): void {
    const m = getModelMatrix()
    if (!m) throw new Error('模型未装载,碰撞图层无对齐矩阵')
    group.matrix.copy(m)
    group.matrixWorldNeedsUpdate = true
  }

  return {
    async show(next: CollisionStyle) {
      style = next
      syncMatrix()
      group.visible = true
      if (!loaded) {
        loading ??= loadAll().catch((e) => {
          loading = null // 失败可重试(如后端临时不可达)
          throw e
        })
        const n = await loading
        syncMatrix() // obj 拉取期间模型矩阵不可能变,这里兜底幂等
        return n
      }
      applyStyle()
      return count
    },
    setStyle(next: CollisionStyle) {
      style = next
      applyStyle()
    },
    hide() {
      group.visible = false
    },
    get manifest() {
      return manifest
    },
    dispose() {
      group.traverse((o) => {
        const mesh = o as THREE.Mesh
        if (mesh.isMesh) mesh.geometry.dispose()
      })
      group.clear()
      scene.remove(group)
      for (const m of [keptTransparent, airTransparent, keptWire, airWire]) m.dispose()
      loaded = false
      loading = null
      count = 0
      manifest = null
    },
  }
}

import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js'
import { SCENE, TOKEN } from '@/three/palette'

/**
 * 机体真模型呈现（票据 34）：监控/回放三处 3D 视图统一的机体组件。
 * - glb 由 tools/robot2glb/ 管线产出（Draco 压缩，+X 前 +Y 上）；
 * - 加载完成前/失败时用简易占位体回退（与原方盒占位体同观感）；
 * - 整组放 layer 1：主相机 enable(1) 可见，FPV 相机保持 layer 0——第一人称不被自机遮挡；
 * - 姿态口径：位置随遥测低通插值（视图侧），朝向=轨迹航向推算、俯仰=爬升角推算
 *   （票34 拍板：trace 无姿态字段，四元数驱动不可得；横滚恒 0）；
 * - 机体最低点对齐遥测参考高度（落地偏移在模型加载后按包围盒计算）。
 */

export type RobotModelId = 'x500' | 'b2' | 'go2'

/** 视觉归一跨度（米）：真模型按实物比例在总览相机下过小，统一放大到占位体量级（示意比例）。
 * B2:Go2 保留实物比例差（0.95/0.7≈1.36 → 1.30/0.95，judge 实锤等大不可辨）。 */
const VISUAL_SPAN_M: Record<RobotModelId, number> = { x500: 1.35, b2: 1.3, go2: 0.95 }

export interface RobotActor {
  readonly id: RobotModelId
  /** headingDeg: 0=北(-Z) 顺时针（与 TrackHeading.headingDeg 同口径）；pitchRad: 正=机头上仰。 */
  setPose(pos: THREE.Vector3, headingDeg: number, pitchRad?: number): void
  /** 票95 刀2:拍照截帧「机体不入画」(票94 口径)——临时隐/现,RAF 正常路径不调用。 */
  setVisible(v: boolean): void
  /** 票97 追加:挂载场景切换。监控/回放=走廊与 replica 两套独立场景,渲染只画当前场景——
   *  actor 此前恒挂走廊场景,replica 实景下机体不入画(用户实测「模型没加载」根因)。 */
  attachTo(scene: THREE.Scene): void
  dispose(): void
}

let draco: DRACOLoader | null = null
function getLoader(): GLTFLoader {
  if (!draco) {
    draco = new DRACOLoader()
    draco.setDecoderPath('/assets/robots/draco/') // 解码器本地化（three/examples 同款，离线可用）
  }
  return new GLTFLoader().setDRACOLoader(draco)
}

/** 占位体：机体盒 + 十字臂（无人机）/ 四腿桩（机器狗），加载前与失败回退共用。 */
function buildPlaceholder(id: RobotModelId): THREE.Group {
  const g = new THREE.Group()
  const bodyMat = new THREE.MeshStandardMaterial({ color: TOKEN.accent, roughness: 0.4, metalness: 0.5 })
  const partMat = new THREE.MeshStandardMaterial({ color: SCENE.part, roughness: 0.5 })
  if (id === 'x500') {
    const body = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.2, 0.55), bodyMat)
    body.castShadow = true
    g.add(body)
    for (const [dx, dz] of [[1, 1], [1, -1], [-1, 1], [-1, -1]] as const) {
      const arm = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.04, 0.85, 6), partMat)
      arm.rotation.z = Math.PI / 2
      arm.rotation.y = (Math.PI / 4) * (dx * dz > 0 ? 1 : -1)
      arm.position.set(dx * 0.33, 0, dz * 0.33)
      g.add(arm)
    }
  } else {
    const body = new THREE.Mesh(new THREE.BoxGeometry(1.0, 0.34, 0.42), bodyMat)
    body.position.y = 0.62
    body.castShadow = true
    g.add(body)
    for (const [dx, dz] of [[0.38, 0.16], [0.38, -0.16], [-0.38, 0.16], [-0.38, -0.16]] as const) {
      const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.035, 0.55, 6), partMat)
      leg.position.set(dx, 0.28, dz)
      g.add(leg)
    }
  }
  return g
}

export function createRobotActor(scene: THREE.Scene, id: RobotModelId): RobotActor {
  const group = new THREE.Group()
  group.rotation.order = 'YZX' // 先 yaw(Y) 后 pitch(Z：+X 前的机头上仰轴)
  group.layers.set(1)
  scene.add(group)

  const placeholder = buildPlaceholder(id)
  group.add(placeholder)

  let disposed = false
  let groundOffset = 0
  getLoader()
    .loadAsync(`/assets/robots/glb/${id}.glb`)
    .then((gltf) => {
      if (disposed) return
      const model = gltf.scene
      const bbox = new THREE.Box3().setFromObject(model)
      const size = bbox.getSize(new THREE.Vector3())
      const span = Math.max(size.x, size.z) || 1
      const s = VISUAL_SPAN_M[id] / span
      model.scale.setScalar(s)
      groundOffset = -bbox.min.y * s // 落地偏移：机体最低点对齐参考高度（起飞时脚架贴地）
      model.traverse((o) => {
        o.layers.set(1)
        const mesh = o as THREE.Mesh
        if (mesh.isMesh) {
          mesh.castShadow = true
        }
      })
      group.remove(placeholder)
      disposeObject(placeholder)
      group.add(model)
    })
    .catch(() => {
      // 素材缺失/加载失败：占位体兜底，视图不塌（与 replica 加载失败同口径）
    })

  function setPose(pos: THREE.Vector3, headingDeg: number, pitchRad = 0) {
    group.position.set(pos.x, pos.y + groundOffset, pos.z)
    group.rotation.y = THREE.MathUtils.degToRad(90 - headingDeg) // +X 前 → 航向口径（0=北=-Z）
    group.rotation.z = pitchRad
  }

  function setVisible(v: boolean) {
    group.visible = v
  }

  function dispose() {
    disposed = true
    scene.remove(group)
    disposeObject(placeholder)
  }

  function attachTo(target: THREE.Scene) {
    if (group.parent === target) return
    target.add(group) // three 单亲语义:自动从旧场景摘除,已加载模型/材质原样保留
  }

  return { id, setPose, setVisible, attachTo, dispose }
}

function disposeObject(root: THREE.Object3D) {
  root.traverse((o) => {
    const mesh = o as THREE.Mesh
    if (mesh.isMesh) {
      mesh.geometry.dispose()
      const mats = Array.isArray(mesh.material) ? mesh.material : [mesh.material]
      for (const m of mats) m.dispose()
    }
  })
}

import * as THREE from 'three'
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js'
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js'
import { SCENE, TOKEN } from '@/three/palette'

/**
 * 回放用机器狗演员（票88 刀3）：层级 glb（票92 tree 模式）+ 真关节角驱动。
 * - 关节驱动：revolute 节点名=URDF joint 名（如 FR_thigh_joint），userData.urdf_axis 为局部轴，
 *   rollout 的 q0..q11（b2_common LEG_ORDER=FR/FL/RR/RL × hip/thigh/calf）按名驱动；
 * - 基座位姿：MuJoCo free joint qpos（z-up gazebo 系）→ three.js y-up 平台系，
 *   换轴与 CONTEXT 坐标口径一致：pos_p = RotX(−90°)·pos_g，四元数同旋；
 * - 呈现三档（票86 定案）：L1 静态机体+拖尾 / L2 +足接触指示 / L3 +真关节驱动（姿态曲线叠加在视图层）。
 */

export type DogTier = 'L1' | 'L2' | 'L3'

/** obs/act 关节序（b2_common LEG_ORDER × hip/thigh/calf）——rollout q0..q11 即此序。 */
export const DOG_JOINTS: string[] = (['FR', 'FL', 'RR', 'RL'] as const).flatMap((leg) =>
  (['hip', 'thigh', 'calf'] as const).map((part) => `${leg}_${part}_joint`),
)

/** gazebo(z-up)→three(y-up) 帧旋转换轴（CONTEXT 坐标换轴节）：(x,y,z)→(x,z,−y)。
 * 用途：①基座位置/姿态换轴；②glb 节点局部系=转换系（yup 逐节点烘进 translation，
 * 实锤 b2.glb FR_hip origin (0.3285,−0.072,0)→(0.3285,0,0.072)），故 URDF 轴向
 * extras 须先经本换轴再做节点局部旋转。 */
export const FRAME_G2P = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2)
const FRAME_G2P_INV = FRAME_G2P.clone().invert()
/** URDF 轴向 → glb 节点局部系（同款换轴的向量形式）。 */
function axisUrdfToLocal(ax: [number, number, number]): THREE.Vector3 {
  return new THREE.Vector3(ax[0], ax[2], -ax[1])
}

/** 轴兜底（glb extras 缺失时）：URDF 实测 hip=[1,0,0]、thigh/calf=[0,1,0]，先换轴到局部系。 */
function fallbackAxis(joint: string): THREE.Vector3 {
  return joint.endsWith('_hip_joint') ? axisUrdfToLocal([1, 0, 0]) : axisUrdfToLocal([0, 1, 0])
}

let draco: DRACOLoader | null = null
function getLoader(): GLTFLoader {
  if (!draco) {
    draco = new DRACOLoader()
    draco.setDecoderPath('/assets/robots/draco/')
  }
  return new GLTFLoader().setDRACOLoader(draco)
}

export interface DogActor {
  /** base：MuJoCo 基座位姿（gazebo 系：xyz 米 + 四元数 wxyz）；内部换轴到平台系。 */
  setBase(x: number, y: number, z: number, quatWxyz: number[] | null): void
  /** 12 关节角（DOF 序=DOG_JOINTS）；null=归零站姿。L<L3 时忽略。 */
  setJoints(angles: Array<number | null> | null): void
  /** 足接触（4 布尔，FR/FL/RR/RL 序）——L2+ 足端指示球绿/灰。 */
  setContacts(contacts: boolean[] | null): void
  setTier(tier: DogTier): void
  /** 清空拖尾历史（换 rollout 时）。 */
  resetTrail(): void
  /** 关节驱动后刷新足端指示球位置（每帧渲染前调用）。 */
  updateWorld(): void
  /** 当前基座平台系位置（拖尾/相机跟随用）。 */
  position(): THREE.Vector3
  /** 载入完成？（false=占位体） */
  ready(): boolean
  /** 调试：第 i 个 DOG_JOINTS 关节节点局部四元数 [x,y,z,w]（probe88 关节动画断言）。 */
  debugJoint(i: number): number[] | null
  /** 调试：机体 up 向量在世界系的 y 分量（≈1=站立，≈0=侧躺，probe88 断言）。 */
  debugUpY(): number
  /** 票 180：actor 根对象（第一人称相机需隐藏自体网格——170B ego 同语义）。 */
  root(): THREE.Object3D
  /** 票 183：拖尾显隐(图层开关;缺省可见,既有消费方零触碰)。 */
  setTrailVisible(v: boolean): void
  dispose(): void
}

function buildPlaceholder(): THREE.Group {
  const g = new THREE.Group()
  const bodyMat = new THREE.MeshStandardMaterial({ color: TOKEN.accent, roughness: 0.4, metalness: 0.5 })
  const partMat = new THREE.MeshStandardMaterial({ color: SCENE.part, roughness: 0.5 })
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.9, 0.32, 0.4), bodyMat)
  body.position.y = 0.55
  body.castShadow = true
  g.add(body)
  for (const [dx, dz] of [[0.36, 0.15], [0.36, -0.15], [-0.36, 0.15], [-0.36, -0.15]] as const) {
    const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.032, 0.5, 6), partMat)
    leg.position.set(dx, 0.25, dz)
    g.add(leg)
  }
  return g
}

export function createDogActor(scene: THREE.Scene, id: 'b2' | 'go2' = 'b2'): DogActor {
  const group = new THREE.Group()
  scene.add(group)

  const placeholder = buildPlaceholder()
  group.add(placeholder)

  let isReady = false
  let disposed = false
  const jointNodes = new Map<string, { node: THREE.Object3D; axis: THREE.Vector3; rest: THREE.Quaternion }>()
  const footNodes: THREE.Object3D[] = []
  let tier: DogTier = 'L3'

  // 拖尾（L1+）：基座轨迹线
  const TRAIL_MAX = 1200
  const trailPos: THREE.Vector3[] = []
  const trailGeo = new THREE.BufferGeometry()
  trailGeo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(TRAIL_MAX * 3), 3))
  trailGeo.setDrawRange(0, 0)
  const trail = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: SCENE.trail, transparent: true, opacity: 0.75 }))
  trail.frustumCulled = false
  scene.add(trail)

  // 足接触指示（L2+）：4 球挂场景，每帧贴足端世界位
  const contactMatOn = new THREE.MeshBasicMaterial({ color: TOKEN.ok })
  const contactMatOff = new THREE.MeshBasicMaterial({ color: SCENE.contactOff, transparent: true, opacity: 0.35 })
  const contactDots = [0, 1, 2, 3].map(() => {
    const m = new THREE.Mesh(new THREE.SphereGeometry(0.045, 10, 8), contactMatOff)
    m.visible = false
    scene.add(m)
    return m
  })

  getLoader()
    .loadAsync(`/assets/robots/glb/${id}.glb`)
    .then((gltf) => {
      if (disposed) return
      const model = gltf.scene
      model.traverse((o) => {
        const mesh = o as THREE.Mesh
        if (mesh.isMesh) mesh.castShadow = true
      })
      for (const jn of DOG_JOINTS) {
        const node = model.getObjectByName(jn)
        if (!node) continue
        const ax = (node.userData?.urdf_axis as number[] | undefined) ?? null
        // extras 轴=URDF 系 → 换轴到节点局部系（yup 转换逐节点烘进，实锤见 FRAME_G2P 注）
        const axis = ax && ax.length === 3 ? axisUrdfToLocal([ax[0], ax[1], ax[2]]).normalize() : fallbackAxis(jn)
        jointNodes.set(jn, { node, axis, rest: node.quaternion.clone() })
      }
      for (const leg of ['FR', 'FL', 'RR', 'RL']) {
        const fn = model.getObjectByName(`link_${leg}_foot`) ?? model.getObjectByName(`${leg}_foot_joint`)
        if (fn) footNodes.push(fn)
      }
      group.remove(placeholder)
      disposeObject(placeholder)
      group.add(model)
      isReady = jointNodes.size === 12
      console.info(`[dogActor] ${id} 层级载入: 关节 ${jointNodes.size}/12, 足锚 ${footNodes.length}/4`)
    })
    .catch(() => {
      // 素材缺失/加载失败：占位体兜底（与 robotActor 同口径）
    })

  const _q = new THREE.Quaternion()
  const _pos = new THREE.Vector3()

  function setBase(x: number, y: number, z: number, quatWxyz: number[] | null) {
    // 位置：gazebo(x,y,z) → 平台(x,z,−y)，由 FRAME_G2P 一次换轴（勿再手工倒序=双重换轴）
    _pos.set(x, y, z).applyQuaternion(FRAME_G2P)
    if (quatWxyz && quatWxyz.length === 4) {
      // 姿态：体旋转变换到平台系须做帧共轭 q_W = S ⊗ q_g ⊗ S⁻¹（S=FRAME_G2P）。
      // 共轭=恒等站立仍是恒等（世界系里站立就是站立）；只 premultiply 会把站立误转 −90°=侧躺实锤。
      // 注意 three Quaternion.set 签名=(x,y,z,w)，rollout 四元数是 wxyz——错位即 180° 翻转（upY=-1 实锤）
      _q.set(quatWxyz[1], quatWxyz[2], quatWxyz[3], quatWxyz[0])
        .premultiply(FRAME_G2P)
        .multiply(FRAME_G2P_INV)
      group.quaternion.copy(_q)
    }
    group.position.copy(_pos)
    // 拖尾采样（隔步抽样防溢出）
    const last = trailPos[trailPos.length - 1]
    if (!last || last.distanceToSquared(_pos) > 0.0025) {
      trailPos.push(_pos.clone())
      if (trailPos.length > TRAIL_MAX) trailPos.shift()
    }
    const arr = trailGeo.getAttribute('position') as THREE.BufferAttribute
    for (let i = 0; i < trailPos.length; i++) arr.setXYZ(i, trailPos[i].x, trailPos[i].y, trailPos[i].z)
    arr.needsUpdate = true
    trailGeo.setDrawRange(0, trailPos.length)
  }

  const _qa = new THREE.Quaternion()
  function setJoints(angles: Array<number | null> | null) {
    if (tier !== 'L3') return
    if (!angles) {
      for (const { node, rest } of jointNodes.values()) node.quaternion.copy(rest)
      return
    }
    for (let i = 0; i < DOG_JOINTS.length; i++) {
      const j = jointNodes.get(DOG_JOINTS[i])
      const a = angles[i]
      if (!j || a === null || a === undefined) continue
      _qa.setFromAxisAngle(j.axis, a)
      // 关节语义：child 系 = parent 系 × origin × R(axis,q)——静止姿态(origin rpy)须预乘
      j.node.quaternion.copy(j.rest).multiply(_qa)
    }
  }

  function setContacts(contacts: boolean[] | null) {
    const on = tier !== 'L1'
    for (let i = 0; i < contactDots.length; i++) {
      const dot = contactDots[i]
      dot.visible = on && footNodes.length === 4 && contacts != null
      if (dot.visible) dot.material = contacts?.[i] ? contactMatOn : contactMatOff
    }
  }

  function setTier(t: DogTier) {
    tier = t
    trail.visible = true
    if (t === 'L1') {
      for (const { node, rest } of jointNodes.values()) node.quaternion.copy(rest)
      for (const d of contactDots) d.visible = false
    }
  }

  function resetTrail() {
    trailPos.length = 0
    trailGeo.setDrawRange(0, 0)
  }

  function updateWorld() {
    // 足端指示贴足锚世界位（关节驱动后调用）
    for (let i = 0; i < footNodes.length && i < 4; i++) {
      footNodes[i].updateWorldMatrix(true, false)
      contactDots[i].position.setFromMatrixPosition(footNodes[i].matrixWorld)
    }
  }

  function position(): THREE.Vector3 {
    return _pos
  }

  function debugJoint(i: number): number[] | null {
    const j = jointNodes.get(DOG_JOINTS[i])
    if (!j) return null
    const q = j.node.quaternion
    return [q.x, q.y, q.z, q.w]
  }

  function debugUpY(): number {
    return new THREE.Vector3(0, 1, 0).applyQuaternion(group.quaternion).y
  }

  function dispose() {
    disposed = true
    scene.remove(group)
    scene.remove(trail)
    for (const d of contactDots) scene.remove(d)
    disposeObject(placeholder)
    trailGeo.dispose()
    ;(trail.material as THREE.Material).dispose()
    for (const d of contactDots) d.geometry.dispose()
  }

  return {
    setBase,
    setJoints,
    setContacts,
    setTier,
    resetTrail,
    position,
    ready: () => isReady,
    dispose,
    updateWorld,
    debugJoint,
    debugUpY,
    root: () => group,
    setTrailVisible: (v: boolean) => {
      trail.visible = v
    },
  }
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

import * as THREE from 'three'

/**
 * 【票97·已转正(遥操作默认)】遮蔽自动转场(调研17 拍板 2026-10-05:刀3 自动导播 × 刀1 SpringArm 正交叠加)。
 * 转正口径(2026-10-05 用户实测拍板,项6/S5 改注):both 组合为 DroneTeleopView
 * 默认遮蔽转场(无需 URL 参数);MonitorView 仍 ?variant= 才挂载(监控页原型态
 * 保留);spring/cut 单刀变体保留作决策记录(?variant= 激活)。
 * 文件自 protoDirector.ts 改名归位(导出名本无 proto 字样,零接口变化)。
 * 三个变体:
 *  - spring:刀1——跟随相机被遮挡时沿视线阻尼拉近到碰撞面前(极端≈贴脸),无切镜;
 *  - cut   :刀3——遮挡持续≥阈值切「隧道模式」(3D 切洞内观察点机位+FPV 右窗为主视图),
 *            连续可见回滞切回跟随机位;业界口径=遮蔽→onboard PiP(FlightHub 2 同构);
 *  - both  :拍板组合——spring 常开兜底,持续遮挡再切隧道模式。
 * 判定=相机→机体射线打碰撞凸包(CoACD kept 件,airfiller 无物理排除),10Hz 节流;
 * 滞回:进 0.5s(Cinemachine MinimumOcclusionTime 同构)/出 1.0s,防洞口临界抖动。
 */

export type DirectorVariantKey = 'spring' | 'cut' | 'both'

export type DirectorState = 'follow' | 'tunnel'

export interface DirectorStatus {
  state: DirectorState
  occluded: boolean
  /** 持续遮挡/持续可见秒数(当前滞回计时)。 */
  hold: number
  /** spring 当前臂长(null=spring 未激活/未遮挡)。 */
  armDist: number | null
  /** 隧道模式所用观察点名(无观察点=冻结机位)。 */
  tunnelVp: string | null
}

export interface OcclusionDirector {
  /** 换任务/换场景/关跟随等:全状态复位(不动机位)。 */
  reset(): void
  dispose(): void
}

const RAY_HZ = 10 // 检测节流
const ENTER_S = { spring: 0.5, cut: 0.5, both: 0.7 } as const // 刀1 已兜底,叠加变体进隧道更保守
const EXIT_S = 1.0
const REENTER_S = 3.0 // 出隧道后再入冷却(防洞口边界徘徊时 follow↔tunnel 抖动)
const ARM_MIN_M = 1.2 // 拉近下限(≈机体级近景再贴脸一步)
const ARM_MARGIN_M = 0.4 // 距命中面余量(near 防嵌)
/* 票97 用户实测(2026-10-05):隧道内航向摆动让遮挡信号高频翻转,spring 立收立放=相机
 * 每 1-2s 在 10m↔1.2m 间泵动(「拉近↔通畅」反复切换)。收/放都加持续时间门:收臂需遮挡
 * 持续(与刀3 进隧道同思路),放臂需通畅持续且慢于收臂——信号抖动不再泵臂。 */
const SPRING_ENGAGE_S = 0.3 // 收臂门限:遮挡持续≥此值才开始拉近
const SPRING_RELAX_S = 0.6 // 放臂门限:通畅持续≥此值才开始回弹

export function installOcclusionDirector(opts: {
  view: {
    camera: { value?: THREE.PerspectiveCamera }
    /** OrbitControls 目标(监控/回放有;遥操作自管相机无)——无 controls 时进/出隧道不 direct 摆位、
     *  不做锚点平移,相机表现由宿主 onTunnel/updateCam 自理(遥操作 tunnel 相机态)。 */
    controls?: { value?: { target: THREE.Vector3 } }
    onFrame(cb: (dt: number) => void): void
  }
  variant: DirectorVariantKey
  /** 跟随机体开着才工作(用户关了跟随=自在看景,不抢相机)。 */
  followOn: () => boolean
  /** 刀1 spring 仅此为真时生效(遥操作=仅追尾态;监控=恒 false,左窗保持全局不拉近)。 */
  springOn?: () => boolean
  dronePos: () => THREE.Vector3 | null
  /** 碰撞凸包组(kept 件;null=未就绪,本轮不判定)。 */
  colliders: () => THREE.Object3D[] | null
  /** 隧道模式候选机位(观察点派生;空=无观察点场景)。 */
  tunnelPoses: () => Array<{ name: string; target: THREE.Vector3; position: THREE.Vector3 }>
  /** 跟随机体的名义距离(m;拉近前的理想机位距,监控 replica=9/走廊=22)。 */
  idealDist: () => number
  /** 转场样式(切换条上的钮)。 */
  smooth: () => boolean
  onStatus: (s: DirectorStatus) => void
  /** 进/出隧道模式通知(宿主挂徽标/复位 followEase/对 smooth 机位做 tween)。 */
  onTunnel: (on: boolean, pose?: { name: string; target: THREE.Vector3; position: THREE.Vector3 }) => void
}): OcclusionDirector {
  const { view, variant, followOn, dronePos, colliders, idealDist, springOn, tunnelPoses, smooth, onStatus, onTunnel } = opts
  const ray = new THREE.Raycaster()
  ray.layers.enable(2) // 碰撞凸包在 layer 2(票50 防 FPV 自遮挡口径);Raycaster 默认只测 layer 0,不开则永远检不到(冒烟实锤)
  const dir = new THREE.Vector3()
  const dirV = new THREE.Vector3()

  let state: DirectorState = 'follow'
  let occluded = false
  let occludedFor = 0
  let visibleFor = 0
  let rayAcc = 0
  let reenterBlock = 0 // 出隧道冷却剩余
  let armDist: number | null = null // spring 当前臂长(null=未介入)
  let tunnelVp: string | null = null
  let tunnelAnchor: THREE.Vector3 | null = null // 进隧道时机体位置(冻结帧基准)

  function emit() {
    onStatus({
      state,
      occluded,
      hold: state === 'tunnel' ? visibleFor : occludedFor,
      armDist,
      tunnelVp,
    })
  }

  /** 单发遮挡检测:**用理想机位(未拉近的名义跟随机位)做判定**——spring 拉近后真实
   *  相机已不受挡,若按真实相机判,刀3 永远不触发(冒烟实锤);虚拟机位=机体沿当前
   *  相机偏移方向退到名义距离处,射线打碰撞凸包。 */
  function probe(): boolean {
    const cam = view.camera.value
    const pos = dronePos()
    const objs = colliders()
    if (!cam || !pos || !objs?.length) return false
    dir.copy(cam.position).sub(pos)
    const d = dir.length()
    if (d < 1.5) return false
    dir.divideScalar(d)
    const want = Math.max(d, idealDist())
    dirV.copy(pos).addScaledVector(dir, want) // 虚拟理想机位
    ray.set(dirV, dir.negate()) // 指向机体
    ray.far = want - 0.4
    return ray.intersectObjects(objs, false).length > 0
  }

  function nearestTunnelPose(): { name: string; target: THREE.Vector3; position: THREE.Vector3 } | null {
    const pos = dronePos()
    const list = tunnelPoses()
    if (!pos || !list.length) return null
    let best = list[0]
    let bd = best.position.distanceTo(pos)
    for (const p of list) {
      const d = p.position.distanceTo(pos)
      if (d < bd) {
        best = p
        bd = d
      }
    }
    return bd < 120 ? best : null // 太远=观察点不在这片,冻结机位更稳
  }

  function enterTunnel() {
    state = 'tunnel'
    const pose = nearestTunnelPose()
    const cam = view.camera.value
    const o = view.controls?.value
    tunnelVp = pose?.name ?? null
    tunnelAnchor = dronePos()?.clone() ?? null
    if (pose && cam && !smooth()) {
      // 硬切:就地摆机位(无 controls 的宿主仅摆相机位,lookAt 由宿主自理);
      // 缓动:机位经 onTunnel(true, pose) 交宿主 tween
      if (o) o.target.copy(pose.target)
      cam.position.copy(pose.position)
    }
    onTunnel(true, pose ?? undefined)
    emit()
  }

  function exitTunnel() {
    state = 'follow'
    tunnelVp = null
    tunnelAnchor = null
    reenterBlock = REENTER_S
    onTunnel(false)
    emit()
  }

  view.onFrame((dt) => {
    if (!followOn()) {
      if (state !== 'follow') exitTunnel()
      armDist = null
      occluded = false
      occludedFor = visibleFor = 0
      return
    }
    const cam = view.camera.value
    const o = view.controls?.value
    if (!cam) return

    // —— 检测(节流) ——
    rayAcc += dt
    if (rayAcc >= 1 / RAY_HZ) {
      rayAcc = 0
      occluded = probe()
    }
    if (occluded) {
      occludedFor += dt
      visibleFor = 0
    } else {
      visibleFor += dt
      occludedFor = 0
    }

    // —— 刀1 spring:跟随态遮挡时拉近(spring/both 变体;宿主 springOn 细 gating) ——
    // 收/放各带持续时间门(SPRING_ENGAGE_S/SPRING_RELAX_S):遮挡信号瞬时翻转不泵臂
    const wantSpring = (variant === 'spring' || variant === 'both') && state === 'follow' && (springOn?.() ?? true)
    if (wantSpring) {
      const pos = dronePos()
      if (pos) {
        dir.copy(cam.position).sub(pos)
        const d = dir.length() || 1
        if (occluded && occludedFor >= SPRING_ENGAGE_S) {
          dir.divideScalar(d)
          ray.set(pos, dir)
          ray.far = d
          const hit = ray.intersectObjects(colliders() ?? [], false)[0]
          const targetD = Math.max(ARM_MIN_M, (hit?.distance ?? ARM_MIN_M) - ARM_MARGIN_M)
          armDist = armDist === null ? d : armDist + (targetD - armDist) * Math.min(1, dt * 9)
        } else if (!occluded && armDist !== null && visibleFor >= SPRING_RELAX_S) {
          // 回弹目标=名义跟随距离(非当前拉近距离):宿主相机每帧从理想锚位重摆时,
          // 当前 d 已等于臂长,按 d 回弹会锁死在拉近态(遥操作追尾骨架实锤)
          const relax = Math.max(d, idealDist())
          armDist += (relax - armDist) * Math.min(1, dt * 2)
          if (Math.abs(relax - armDist) < 0.15) armDist = null
        }
        if (armDist !== null && armDist < d) {
          cam.position.copy(pos).addScaledVector(dir.normalize(), armDist)
        }
      }
    } else {
      armDist = null
    }

    // —— 刀3 状态机(滞回;出隧道后 REENTER_S 冷却防洞口徘徊抖动) ——
    if (reenterBlock > 0) reenterBlock -= dt
    if (state === 'follow' && occludedFor >= ENTER_S[variant] && reenterBlock <= 0) {
      enterTunnel()
    } else if (state === 'tunnel') {
      if (visibleFor >= EXIT_S) {
        exitTunnel()
      } else {
        // 隧道模式:机位摆定后只平移跟随(不收敛距离/不改朝向),机体保持取景。
        // 无 controls 宿主(遥操作):位移由宿主 tunnel 相机态自理。
        const pos = dronePos()
        if (pos && tunnelAnchor && o) {
          const delta = dir.copy(pos).sub(tunnelAnchor)
          if (delta.lengthSq() > 1e-6) {
            cam.position.add(delta)
            o.target.add(delta)
            tunnelAnchor.copy(pos)
          }
        }
      }
    }
    emit()
  })

  return {
    reset() {
      const wasTunnel = state === 'tunnel'
      state = 'follow'
      occluded = false
      occludedFor = visibleFor = 0
      armDist = null
      tunnelVp = null
      tunnelAnchor = null
      if (wasTunnel) onTunnel(false) // 宿主相机态(遥操作 tunnel)随之还原
      emit()
    },
    dispose() {
      /* 监听在 view.onFrame,随视图卸载;无独立 DOM 监听 */
    },
  }
}

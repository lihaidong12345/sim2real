import * as THREE from 'three'
import type { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { relaxOrbitRange } from '@/three/sceneViewpoints'

/**
 * 【票96 刀1·已转正】编辑器双模相机(调研16 拍板 2026-10-05):默认 Orbit 不动,
 * 进入=第一人称自由飞行(WASD 平移 / QE 升降 / Shift 加速 / 滚轮调速 / 鼠标转向),
 * 退出=视线 raycast 重锚 OrbitControls.target——「绕远 pivot 自旋转」从根上消失。
 * 转正口径(2026-10-05 用户实测拍板,项6/S5 改注):vlock 为编辑器默认飞行相机
 * (无需 URL 参数,RouteEditorView 恒装);hold 为 ?variant=hold 对照变体,保留作
 * 决策记录。文件自 protoFlyCam.ts 改名归位;导出名保留 Proto 字样(ProtoSwitcher
 * 原型机制家族口径,对照变体仍经它切换)。
 *  - hold :按住右键飞,松开自动重锚(Unity flythrough 同款;RMB 平移在本变体让位)
 *  - vlock:V 键进/出锁定飞行(Blender walk 同款入口;重锚靠既有「双击模型面」+退出自动重锚)
 */

export type FlyVariantKey = 'hold' | 'vlock'

export interface ProtoFlyState {
  flying: boolean
  speed: number
  locked: boolean
}

export interface ProtoFlyCam {
  dispose(): void
}

/** 飞行中 pivot 前探距离(sceneViewpoints VIEWPOINT_PIVOT_EPS_M 同款口径):
 *  target=机位+前探 ε,OrbitControls.update 的 lookAt(target) 恰好复现 yaw/pitch。 */
const FLY_PIVOT_EPS_M = 0.4
const SPEED_MIN = 0.5
const SPEED_MAX = 80
const LOOK_SENS = 0.0022 // rad/px(Unity/PointerLock 量级)

export function installProtoFlyCam(opts: {
  view: {
    camera: { value?: THREE.PerspectiveCamera }
    controls: { value?: OrbitControls }
    renderer: { value?: THREE.WebGLRenderer }
    onFrame(cb: (dt: number) => void): void
  }
  variant: FlyVariantKey
  /** 飞行仅 3D 预览态有效(编辑器 mode3d;切回 2D 自动退出)。 */
  enabled: () => boolean
  /** 重锚射线(命中点或 null):宿主提供(碰撞凸包优先,视觉模型兜底)。ndc=null=屏幕中心。 */
  reanchorRaycast: (ndc: THREE.Vector2 | null) => THREE.Vector3 | null
  onState: (s: ProtoFlyState) => void
  /** 进入被拒(如 2D 编辑态按 V)提示;宿主接 toast。 */
  onDenied?: (msg: string) => void
}): ProtoFlyCam {
  const { view, variant, enabled, reanchorRaycast, onState, onDenied } = opts
  const cam = () => view.camera.value
  const ctl = () => view.controls.value
  const canvas = () => view.renderer.value?.domElement ?? null

  let flying = false
  let speed = 8
  let locked = false
  let minDistSaved: number | null = null
  let wantLock = false // 指针锁意图:锁请求是异步的,迟到生效的锁若意图已撤必须立即退(否则光标锁死画布=「V 未生效」体感,冒烟实锤)
  let lastToggle = 0 // vlock 切换去抖(防连击/双发竞态)
  let yawV = 0
  let pitchV = 0
  const keys = new Set<string>()
  const euler = new THREE.Euler(0, 0, 0, 'YXZ')
  const quat = new THREE.Quaternion()
  const fwd = new THREE.Vector3()
  const right = new THREE.Vector3()
  const mv = new THREE.Vector3()

  function emit() {
    onState({ flying, speed, locked })
  }

  function enter() {
    const c = cam()
    const o = ctl()
    if (!c || !o || flying) return
    if (!enabled()) {
      onDenied?.('飞行需先切「3D 预览」——V 键在 2D 编辑态不生效')
      return
    }
    flying = true
    wantLock = true
    keys.clear()
    const e = euler.setFromQuaternion(c.quaternion, 'YXZ')
    yawV = e.y
    pitchV = THREE.MathUtils.clamp(e.x, -Math.PI / 2 + 0.05, Math.PI / 2 - 0.05)
    minDistSaved = o.minDistance
    o.minDistance = Math.min(o.minDistance, FLY_PIVOT_EPS_M * 0.5) // pivot≈机位不被钳回
    o.enablePan = false // 飞行中禁 pan(否则 RMB/拖拽残余语义混入)
    try {
      const el = canvas()
      const p = el?.requestPointerLock?.() as unknown as Promise<void> | undefined
      if (p && typeof p.catch === 'function') p.catch(() => { /* 无锁降级:movementX 仍可用 */ })
    } catch { /* 同上 */ }
    emit()
  }

  function exit(reanchor: boolean) {
    const c = cam()
    const o = ctl()
    if (!flying) return
    flying = false
    wantLock = false
    keys.clear()
    try {
      document.exitPointerLock() // 无条件调:连「在途未决」的锁请求一并作废
    } catch { /* ignore */ }
    if (o && minDistSaved !== null) o.minDistance = minDistSaved
    if (c && o) {
      if (reanchor) {
        const hit = reanchorRaycast(null)
        const f = c.getWorldDirection(fwd)
        o.target.copy(hit ?? c.position.clone().addScaledVector(f, Math.max(20, c.position.distanceTo(o.target))))
        relaxOrbitRange(o, { target: o.target, position: c.position })
      }
      o.enablePan = true
    }
    emit()
  }

  // —— 输入:window capture 抢在 OrbitControls(canvas 上的监听)之前 ——
  function onPointerDown(ev: PointerEvent) {
    if (ev.target !== canvas() || variant !== 'hold') return
    if (ev.button !== 2 || !enabled()) return
    ev.stopPropagation()
    ev.preventDefault()
    enter()
  }
  function onPointerUp(ev: PointerEvent) {
    if (variant !== 'hold' || !flying) return
    if (ev.button !== 2) return
    ev.stopPropagation()
    exit(true) // 松开=自动重锚(刀1 签名交互)
  }
  function onWheel(ev: WheelEvent) {
    if (!flying || ev.target !== canvas()) return
    ev.stopPropagation()
    ev.preventDefault()
    const dy = (ev.deltaMode === 1 ? ev.deltaY * 33 : ev.deltaY) || 0
    const notches = THREE.MathUtils.clamp(Math.abs(dy) / 100, 0.05, 4)
    speed = THREE.MathUtils.clamp(speed * Math.exp((dy < 0 ? 1 : -1) * notches * 0.18), SPEED_MIN, SPEED_MAX)
    emit()
  }
  function onMouseMove(ev: MouseEvent) {
    if (!flying) return
    yawV -= ev.movementX * LOOK_SENS
    pitchV = THREE.MathUtils.clamp(pitchV - ev.movementY * LOOK_SENS, -Math.PI / 2 + 0.05, Math.PI / 2 - 0.05)
  }
  function onKeydown(ev: KeyboardEvent) {
    const tag = (ev.target as HTMLElement | null)?.tagName
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return
    if (variant === 'vlock' && ev.code === 'KeyV' && !ev.repeat) {
      const now = performance.now()
      if (now - lastToggle < 250) return // 去抖:连击/双发只算一次
      lastToggle = now
      ev.preventDefault()
      if (flying) exit(true)
      else enter()
      return
    }
    if (!flying) return
    keys.add(ev.code)
    if (ev.code.startsWith('Arrow') || ev.code === 'Space') ev.preventDefault()
  }
  function onKeyup(ev: KeyboardEvent) {
    keys.delete(ev.code)
  }
  function onLockChange() {
    const el = document.pointerLockElement
    locked = el === canvas()
    if (el && !wantLock) {
      // 迟到生效的锁(退出后才 engage):立即退出,别把用户光标锁死在画布上
      try {
        document.exitPointerLock()
      } catch { /* ignore */ }
      locked = false
    }
    if (!locked && flying) exit(true) // Esc 退出指针锁=退出飞行
    emit()
  }

  window.addEventListener('pointerdown', onPointerDown, { capture: true })
  window.addEventListener('pointerup', onPointerUp, { capture: true })
  window.addEventListener('wheel', onWheel, { capture: true, passive: false })
  window.addEventListener('mousemove', onMouseMove)
  window.addEventListener('keydown', onKeydown)
  window.addEventListener('keyup', onKeyup)
  document.addEventListener('pointerlockchange', onLockChange)

  view.onFrame((dt) => {
    if (!flying) return
    const c = cam()
    const o = ctl()
    if (!c || !o || !enabled()) {
      exit(false) // 切回 2D/视图卸载:静默退出不动机位
      return
    }
    euler.set(pitchV, yawV, 0)
    quat.setFromEuler(euler)
    c.quaternion.copy(quat)
    fwd.set(0, 0, -1).applyQuaternion(quat)
    right.set(1, 0, 0).applyQuaternion(quat)
    mv.set(0, 0, 0)
    if (keys.has('KeyW')) mv.add(fwd)
    if (keys.has('KeyS')) mv.sub(fwd)
    if (keys.has('KeyD')) mv.add(right)
    if (keys.has('KeyA')) mv.sub(right)
    if (keys.has('KeyE')) mv.y += 1
    if (keys.has('KeyQ')) mv.y -= 1
    if (mv.lengthSq() > 0) {
      mv.normalize()
      const vel = speed * (keys.has('ShiftLeft') || keys.has('ShiftRight') ? 4 : 1)
      c.position.addScaledVector(mv, vel * Math.min(dt, 0.1))
    }
    o.target.copy(c.position).addScaledVector(fwd, FLY_PIVOT_EPS_M)
  })

  return {
    dispose() {
      exit(false)
      window.removeEventListener('pointerdown', onPointerDown, { capture: true } as EventListenerOptions)
      window.removeEventListener('pointerup', onPointerUp, { capture: true } as EventListenerOptions)
      window.removeEventListener('wheel', onWheel, { capture: true } as EventListenerOptions)
      window.removeEventListener('mousemove', onMouseMove)
      window.removeEventListener('keydown', onKeydown)
      window.removeEventListener('keyup', onKeyup)
      document.removeEventListener('pointerlockchange', onLockChange)
    },
  }
}

/** 供 vlock 变体显示的键位说明(宿主 chip 用)。 */
export function protoFlyHint(variant: FlyVariantKey): string {
  return variant === 'hold'
    ? '按住右键=飞行(WASD 移动/QE 升降/Shift×4/滚轮调速),松开=重锚视角;本变体右键平移让位'
    : '按 V=进入/退出飞行(WASD 移动/QE 升降/Shift×4/滚轮调速),双击模型面=重锚视角'
}

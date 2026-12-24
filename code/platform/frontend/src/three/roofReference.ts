import * as THREE from 'three'
import { TOKEN } from '@/three/palette'

/**
 * 票64 mill19 高度参照：屋顶包络参考面 + 轨迹高度色带。
 * 背景（票63 两次误读）：俯视/侧视机位下越顶轨迹被读成「穿楼/没过顶」——缺高度
 * 参照物，纯呈现问题。参考面由 meta.physics.obb 驱动（roof_m=楼体 OBB 包络屋顶高，
 * 足印 center/yaw/half 提取自盘点实测），仅声明了 obb 的场景（mill19）出现；
 * 其它场景零波及。三段高低跨（票65 实测屋顶线 ≈8/14/24m）下包络面在低跨上方
 * 悬空——语义是「最高屋顶包络」，角标与 HUD 均按包络口径标注。
 * 渲染口径与轨迹线/碰撞图层同族：layer 2（仅主相机，FPV/小地图不见）、X-ray
 * 半透明（被楼体遮挡即失去参照意义）、renderOrder 低于轨迹线。
 */

/** meta.physics.obb 提取（scene_registry setdefault 原样透传；字段缺/非法 → null）。
 *  帧语义（票73 勘误,推翻票64续「出生点相对 ENU+叠 spawn_enu」口径）：obb.center 的
 *  第二轴是 world_build n' 系,数值上等于场景 z（楼体实测:obb center_n≈35.7 对 mesh
 *  bbox_platform z∈[0.73,68.66] 中心 +34.7,与碰撞壳 OBJ 顶点一致）,**不是 ENU-n**
 *  （ENU-n=−z,楼体在 ENU 里 n 为负）——旧口径取 −center_n 再叠 spawn_enu,把面板送到
 *  z≈−70m（偏楼 ~106m）,且默认机位沿长轴视线,偏移藏 in 深度方向,两轮验收均未暴露;
 *  用户自由视角实拍抓到（「垂直切面偏离」）。故:e/n' 直接落场景系,不取负、不叠 spawn
 *  （spawn_enu 是 trace 链概念,渲染帧不含它）。 */
export function roofRefFromMeta(meta: unknown): RoofRef | null {
  const m = meta as Record<string, unknown> | undefined
  const physics = m?.physics as { obb?: Record<string, unknown> } | undefined
  const o = physics?.obb
  if (!o || typeof o !== 'object') return null
  const roofM = o.roof_m
  const center = o.center
  const halfU = o.half_u_m
  const halfN = o.half_n_m
  if (typeof roofM !== 'number' || roofM <= 0) return null
  if (!Array.isArray(center) || center.length < 2) return null
  if (typeof halfU !== 'number' || typeof halfN !== 'number') return null
  return {
    roofM,
    centerE: center[0],
    centerN: center[1],
    yawDeg: typeof o.yaw_deg === 'number' ? o.yaw_deg : 0,
    halfU,
    halfN,
  }
}

export interface RoofRef {
  roofM: number
  centerE: number
  centerN: number
  yawDeg: number
  halfU: number
  halfN: number
}

const FACE_COLOR = TOKEN.accent

/** 参考面：半透明足印面板 + 边线 + 角标（屋顶包络 xx.x m）。X-ray（depthTest off）。 */
export function createRoofReference(scene: THREE.Scene, roof: RoofRef): { dispose(): void } {
  const group = new THREE.Group()
  group.name = 'roofReference'
  const w = roof.halfU * 2
  const d = roof.halfN * 2
  const face = new THREE.Mesh(
    new THREE.PlaneGeometry(w, d),
    new THREE.MeshBasicMaterial({
      color: FACE_COLOR, transparent: true, opacity: 0.1,
      side: THREE.DoubleSide, depthTest: false, depthWrite: false, fog: false,
    }),
  )
  face.renderOrder = 5 // 低于碰撞线框(9)/轨迹(10)
  face.layers.set(2)
  const edge = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.PlaneGeometry(w, d)),
    new THREE.LineBasicMaterial({
      color: FACE_COLOR, transparent: true, opacity: 0.55,
      depthTest: false, fog: false,
    }),
  )
  edge.renderOrder = 5
  edge.layers.set(2)
  group.add(face, edge)
  // 角标：屏幕恒定尺寸（与编辑器对齐牌同技法——随距离缩放的牌在全景机位不可辨）。
  // canvas 宽度须容下全部字宽（判官实锤：128px 裁掉「屋」左半与「m」右侧）。
  const cv = document.createElement('canvas')
  cv.width = 176
  cv.height = 32
  const ctx = cv.getContext('2d')!
  ctx.fillStyle = 'rgba(17,18,20,0.82)'
  ctx.fillRect(0, 0, 176, 32)
  ctx.strokeStyle = FACE_COLOR
  ctx.strokeRect(0.5, 0.5, 175, 31)
  ctx.fillStyle = TOKEN.textPrimary
  ctx.font = 'bold 19px Consolas, monospace'
  ctx.textAlign = 'center'
  ctx.textBaseline = 'middle'
  ctx.fillText(`屋顶包络 ${roof.roofM.toFixed(1)}m`, 88, 17)
  const label = new THREE.Sprite(
    new THREE.SpriteMaterial({ map: new THREE.CanvasTexture(cv), depthTest: false, sizeAttenuation: false }),
  )
  label.scale.set(0.103, 0.019, 1)
  label.position.set(-roof.halfU, 0.6, roof.halfN) // 面角（局部系），随组变换
  label.renderOrder = 11
  label.layers.set(2)
  group.add(label)
  // ENU 方位角 yaw（北起顺时针）→ three 绕 y 转 -yaw。centerN=场景 z（票73 帧勘误,见
  // roofRefFromMeta）,直接落世界系。27.33m 面对位楼顶,足印偏差 2.4° 在参照语义下不敏感。
  group.position.set(roof.centerE, roof.roofM, roof.centerN)
  group.rotation.y = -THREE.MathUtils.degToRad(roof.yawDeg)
  scene.add(group)
  return {
    dispose() {
      scene.remove(group)
      group.traverse((o) => {
        const m = o as THREE.Mesh
        if (m.isMesh || (o as THREE.LineSegments).isLineSegments) {
          m.geometry?.dispose()
          const mat = m.material as THREE.Material & { map?: THREE.Texture }
          if (mat) {
            mat.map?.dispose()
            mat.dispose()
          }
        }
      })
      ;(label.material as THREE.SpriteMaterial).map?.dispose()
      ;(label.material as THREE.SpriteMaterial).dispose()
    },
  }
}

/** 高度色带（轨迹染色）：0→roof 青绿→黄（楼内净空域），roof→2×roof 黄→红（越顶警示）。
 *  超出 2×roof 钳顶色；roof<=0 恒青绿。 */
export function heightBandColor(y: number, roofM: number, out: THREE.Color): THREE.Color {
  const low = new THREE.Color(TOKEN.accent)
  const mid = new THREE.Color(TOKEN.warning)
  const high = new THREE.Color(TOKEN.alert)
  if (roofM <= 0) return out.copy(low)
  if (y <= roofM) return out.lerpColors(low, mid, Math.max(0, Math.min(1, y / roofM)))
  return out.lerpColors(mid, high, Math.max(0, Math.min(1, (y - roofM) / roofM)))
}

/** 色标图例 CSS 渐变（HUD DOM 与 3D 色带同源口径：0..2×roof，roof 归一为 1）。 */
export function heightLegendGradient(): string {
  const hex = (y: number) => `#${heightBandColor(y, 1, new THREE.Color()).getHexString()}`
  return `linear-gradient(to top, ${hex(0)}, ${hex(0.5)}, ${hex(1)}, ${hex(1.5)}, ${hex(2)})`
}

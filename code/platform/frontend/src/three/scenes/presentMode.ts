import { ref } from 'vue'

/**
 * 票49：splat 呈现模式（监控/回放切换按钮 + 编辑器跟随）。
 * 会话内记忆、不持久化后端；刷新页面默认 mesh（票 44 mesh 产物可用性不破坏）。
 * 票58：扩三档 mesh|splat|wireframe——wireframe=glb 网格三角线(X-ray)叠 splat
 * （collider-forge 风格），与票50 CoACD 碰撞体线框（collisionLayer）语义无关。
 */
export type PresentMode = 'mesh' | 'splat' | 'wireframe'

export const presentMode = ref<PresentMode>('mesh')

/** 票58：wireframe 档的网格变体选择（粗/中/细 → meta.mesh.variants 下标；默认中档）。 */
export const wireVariant = ref(1)

/** wireVariant 越界兜底（变体数不足时 clamp）。 */
export function clampWireVariant(n: number): number {
  if (wireVariant.value >= n) wireVariant.value = Math.max(0, n - 1)
  return wireVariant.value
}

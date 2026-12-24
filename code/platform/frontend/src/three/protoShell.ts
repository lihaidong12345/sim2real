import * as THREE from 'three'

/**
 * 【原型·票121】原色断言探针。
 *
 * 冒烟/实勘用：返回当前生效场景背景、渲染器曝光、canvas 的 computed filter。
 * `?proto=chrome` / `?brief=1` / `?present=1` 都不应改变这三项（应分别等于
 * 不带参数时的基线）。
 */
export interface ShellDebugSnapshot {
  proto: string
  proto3d: string
  sceneBackground: string | null
  toneMappingExposure: number | null
  canvasFilter: string
  canvasOpacity: string
  appShellClass: string
  present: boolean
  chrome: boolean
  briefOpen: boolean
}

export function installShellDebug(
  get: () => {
    scene: THREE.Scene | null | undefined
    renderer: THREE.WebGLRenderer | null | undefined
  },
  state: () => { present: boolean; chrome: boolean; briefOpen: boolean },
): void {
  if (typeof window === 'undefined') return
  const q = () => new URLSearchParams(window.location.search)
  ;(window as unknown as Record<string, unknown>).__protoShellDebug = (): ShellDebugSnapshot => {
    const { scene, renderer } = get()
    const canvas = renderer?.domElement ?? null
    const bg = scene?.background
    return {
      proto: q().get('proto') ?? '',
      proto3d: q().get('proto3d') ?? '',
      sceneBackground:
        bg instanceof THREE.Color
          ? `#${bg.getHexString()}`
          : bg && typeof bg === 'object' && 'isTexture' in bg
            ? 'texture'
            : bg
              ? String(bg)
              : null,
      toneMappingExposure: renderer ? +renderer.toneMappingExposure.toFixed(3) : null,
      canvasFilter: canvas ? getComputedStyle(canvas).filter : 'none',
      canvasOpacity: canvas ? getComputedStyle(canvas).opacity : '1',
      appShellClass: document.querySelector('.app-shell')?.className ?? '',
      ...state(),
    }
  }
}

/** 外壳已是默认工作态，探针在浏览器里常驻（121 原型时仅 query 开启才安装）。 */
export function protoShellRequested(): boolean {
  return typeof window !== 'undefined'
}

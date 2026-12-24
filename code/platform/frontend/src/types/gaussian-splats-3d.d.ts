// 票49：@mkkellogg/gaussian-splats-3d 0.4.7 未随包发布类型——手写集成面（仅 DropInViewer 入口）
declare module '@mkkellogg/gaussian-splats-3d' {
  export const SplatRenderMode: { readonly ThreeD: 0; readonly TwoD: 1 }
  export const SceneFormat: { readonly Ksplat: 0; readonly Splat: 1; readonly Ply: 2 }
  export const SceneRevealMode: { readonly Default: number; readonly Instant: number; readonly FadeIn: number }

  /** 挂进已有 three 场景的 splat 组件：Object3D 本体 + onBeforeRender 驱动内部 Viewer 排序。 */
  export class DropInViewer {
    matrix: number[] | unknown
    matrixAutoUpdate: boolean
    visible: boolean
    constructor(options?: Record<string, unknown>)
    addSplatScene(path: string, options?: Record<string, unknown>): Promise<unknown>
    dispose(): Promise<void>
  }
}

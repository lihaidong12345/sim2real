import * as THREE from 'three'
import { syncCameraFov } from '@/three/scenes/replica'

/**
 * 双视口渲染（票据 15，对标风格图：左 3D 俯视 + 右第一人称传感器视图）。
 * 调研7.md 推荐形态：单 renderer + setScissor 分视口，同一场景两台相机；
 * FPV 先渲染进 RT（color+DepthTexture），色彩贴右视口、深度线性化后贴左上小窗——
 * 一次 FPV 光栅化同时出 RGB 与深度，无第二遍几何开销。
 */

/** 视口布局（CSS px 与占比；MonitorView 的 HTML 覆层用同一常量定位）。
 * 票 107：stacked=true 时上下堆叠（上=3D 俯视全宽·占 (1-rightFraction) 高，
 * 下=FPV 全宽）；MonitorView 按 md(1024) 断点写入，覆层几何同源读取。 */
export const DUAL_LAYOUT = {
  rightFraction: 0.44,
  stacked: false,
  depthInset: { x: 14, y: 14, w: 218, h: 150 }, // 相对 FPV 视口左上角
}

export interface DualView {
  fpvCam: THREE.PerspectiveCamera
  setFpvRange(near: number, far: number): void
  /** 票49：FPV 深度小窗显隐（splat 模式深度着色无源时隐藏）。 */
  setDepthInsetVisible(v: boolean): void
  render(scene: THREE.Scene): void
  dispose(): void
}

export function createDualView(
  renderer: THREE.WebGLRenderer,
  getLeftCam: () => THREE.PerspectiveCamera,
): DualView {
  const fpvCam = new THREE.PerspectiveCamera(72, 1, 0.1, 80)

  const rt = new THREE.WebGLRenderTarget(8, 8)
  rt.depthTexture = new THREE.DepthTexture(8, 8)
  rt.depthTexture.type = THREE.UnsignedIntType

  // 全屏 quad 贴片：色彩直通 / 深度灰度化（唯一必写的小 shader，调研7.md W5 配方）
  const blitScene = new THREE.Scene()
  const blitCam = new THREE.OrthographicCamera(-1, 1, 1, -1, 0, 1)
  const quad = new THREE.Mesh(new THREE.PlaneGeometry(2, 2))
  quad.frustumCulled = false
  blitScene.add(quad)

  const colorMat = new THREE.MeshBasicMaterial({ map: rt.texture, toneMapped: false })
  const depthMat = new THREE.ShaderMaterial({
    uniforms: {
      tDepth: { value: rt.depthTexture },
      uNear: { value: fpvCam.near },
      uFar: { value: fpvCam.far },
    },
    vertexShader: /* glsl */ `
      varying vec2 vUv;
      void main() {
        vUv = uv;
        gl_Position = vec4(position.xy, 0.0, 1.0);
      }`,
    fragmentShader: /* glsl */ `
      uniform sampler2D tDepth;
      uniform float uNear;
      uniform float uFar;
      varying vec2 vUv;
      #include <packing>
      void main() {
        float z = texture2D(tDepth, vUv).x;
        float viewZ = perspectiveDepthToViewZ(z, uNear, uFar);
        float lin = viewZToOrthographicDepth(viewZ, uNear, uFar); // 0近 1远
        vec3 col = mix(vec3(0.82, 0.93, 0.95), vec3(0.04, 0.05, 0.07), lin); // 近亮远暗
        gl_FragColor = vec4(col, 1.0);
      }`,
  })

  function setFpvRange(near: number, far: number) {
    fpvCam.near = near
    fpvCam.far = far
    depthMat.uniforms.uNear.value = near
    depthMat.uniforms.uFar.value = far
    fpvCam.updateProjectionMatrix()
  }

  // 票49：splat 模式深度着色无源（splat 不产 mesh 光栅化深度语义），小窗整体隐藏、切回 mesh 恢复
  let depthInsetVisible = true

  function setDepthInsetVisible(v: boolean) {
    depthInsetVisible = v
  }

  function render(scene: THREE.Scene) {
    // 视口/裁切一律用 CSS 像素：three 的 setViewport/setScissor 内部自乘 pixelRatio
    // （复测修正：此前传物理像素，DPI>1 的 4K 屏上矩形被二次放大导致左视口铺满整画布）
    const cssSize = new THREE.Vector2()
    renderer.getSize(cssSize)
    const cssW = Math.max(8, Math.floor(cssSize.x))
    const cssH = Math.max(8, Math.floor(cssSize.y))
    const dpr = renderer.getPixelRatio()
    // 票 107：主视口/FPV 视口矩形抽象（并排=左右割分；stacked=上下堆叠），
    // 后续视口/RT/深度小窗全部由四元组派生，两种形态共用一套推导。
    const f = DUAL_LAYOUT.rightFraction
    const stacked = DUAL_LAYOUT.stacked
    const mainW = stacked ? cssW : Math.floor(cssW * (1 - f))
    const mainH = stacked ? Math.floor(cssH * (1 - f)) : cssH
    const fpvX = stacked ? 0 : mainW
    const fpvY = 0
    const fpvW = stacked ? cssW : cssW - mainW
    // 并排(非堆叠)时 FPV 占右侧全高——此前恒写 cssH-mainH=0,首帧 aspect=fpvW/0=Infinity
    // → 投影矩阵 m11=NaN → FPV/深度小窗全黑(顶点全 NaN 被 GPU 裁弃,实测 kannonzaki 实锤)
    const fpvH = stacked ? cssH - mainH : cssH

    // RT 用物理像素；setSize 不缩放 depthTexture，须重建
    const rtW = Math.max(8, Math.floor(fpvW * dpr))
    const rtH = Math.max(8, Math.floor(fpvH * dpr))
    if (rt.width !== rtW || rt.height !== rtH) {
      rt.depthTexture?.dispose()
      rt.depthTexture = new THREE.DepthTexture(rtW, rtH)
      rt.depthTexture.type = THREE.UnsignedIntType
      rt.setSize(rtW, rtH)
      depthMat.uniforms.tDepth.value = rt.depthTexture
      colorMat.map = rt.texture
      fpvCam.aspect = fpvW / fpvH
      fpvCam.updateProjectionMatrix()
    }

    renderer.setScissorTest(true)

    // 主视口：俯视/自由视角（OrbitControls 相机）。主相机 aspect 须匹配**主视口**而非整画布——
    // useThreeView.resize 按整画布容器设定（cssW/cssH），而本渲染器把主视图压进左侧
    // (1-rightFraction) 视口：视锥纵横比>视口纵横比=横向压缩（kannonzaki 1629×640 画布、
    // 左视口 912 → 压到 ~56%,监控里模型/隧道「明显变细」实锤;场景管理无双视口不受扰,
    // 用户 2026-10-01 三轮反馈根因）。逐帧校正 + syncCameraFov(恒定水平 fov 按有效纵横比)。
    const leftCam = getLeftCam()
    const leftAspect = mainW / mainH
    if (Math.abs(leftCam.aspect - leftAspect) > 1e-3) leftCam.aspect = leftAspect
    syncCameraFov(leftCam)
    leftCam.updateProjectionMatrix()
    renderer.setViewport(0, 0, mainW, mainH)
    renderer.setScissor(0, 0, mainW, mainH)
    renderer.render(scene, leftCam)

    // FPV 进 RT（一次光栅化同时拿色彩与深度）。RT 渲染不受视口 scissor 影响，先关掉
    renderer.setScissorTest(false)
    renderer.setRenderTarget(rt)
    renderer.render(scene, fpvCam)
    renderer.setRenderTarget(null)
    renderer.setScissorTest(true)

    // FPV 色彩 → 右/下视口
    quad.material = colorMat
    renderer.setViewport(fpvX, fpvY, fpvW, fpvH)
    renderer.setScissor(fpvX, fpvY, fpvW, fpvH)
    renderer.render(blitScene, blitCam)

    // 深度 → FPV 视口左上小窗（CSS 左上角换算 GL 左下角；stacked 时 fpvY=0、fh=下视口高，
    // 同式即落在下视口顶部）；splat 模式隐藏（票49）
    if (depthInsetVisible) {
      const ix = fpvX + DUAL_LAYOUT.depthInset.x
      const iw = DUAL_LAYOUT.depthInset.w
      const ih = DUAL_LAYOUT.depthInset.h
      const iy = fpvY + fpvH - DUAL_LAYOUT.depthInset.y - ih
      quad.material = depthMat
      renderer.setViewport(ix, iy, iw, ih)
      renderer.setScissor(ix, iy, iw, ih)
      renderer.render(blitScene, blitCam)
    }

    renderer.setScissorTest(false)
    renderer.setViewport(0, 0, cssW, cssH)
  }

  function dispose() {
    rt.dispose()
    rt.depthTexture?.dispose()
    quad.geometry.dispose()
    colorMat.dispose()
    depthMat.dispose()
  }

  return { fpvCam, setFpvRange, setDepthInsetVisible, render, dispose }
}

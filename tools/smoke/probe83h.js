// 票83 物理仲裁:强制 updateMatrixWorld → 重读变换 → 抽样顶点世界Y直方图
const { chromium } = require('playwright-core')

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  await page.addInitScript(() => {
    window.__renderers = []
    window.__THREE_DEVTOOLS__ = {
      dispatchEvent(e) {
        if (e && e.detail && e.detail.render) window.__renderers.push(e.detail)
      },
    }
  })
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 30000 })
  await page.waitForTimeout(2500)
  await page.locator('text=SOUTH_BUILDING_RECON').first().click()
  await page.waitForTimeout(12000)

  const rep = await page.evaluate(async () => {
    const r = window.__renderers[window.__renderers.length - 1]
    if (!r.__hooked) {
      r.__hooked = true
      const orig = r.render.bind(r)
      r.render = (sc, cam) => {
        window.__lastScene = sc
        window.__lastCam = cam
        return orig(sc, cam)
      }
    }
    await new Promise((res) => setTimeout(res, 600))
    const sc = window.__lastScene
    const camBefore = window.__lastCam.position.toArray().map((v) => +v.toFixed(1))
    // 冻结循环
    window.requestAnimationFrame = () => 0
    // 强制全场景矩阵刷新
    sc.updateMatrixWorld(true)
    let mesh = null
    sc.traverse((o) => {
      if (o.isMesh && o.name === 'bakedobj') mesh = o
    })
    const m = mesh.matrixWorld
    const basis = {
      x: [m.elements[0], m.elements[1], m.elements[2]].map((v) => +v.toFixed(3)),
      y: [m.elements[4], m.elements[5], m.elements[6]].map((v) => +v.toFixed(3)),
      z: [m.elements[8], m.elements[9], m.elements[10]].map((v) => +v.toFixed(3)),
      pos: [m.elements[12], m.elements[13], m.elements[14]].map((v) => +v.toFixed(2)),
    }
    // 抽样顶点 → 世界Y直方图
    const pos = mesh.geometry.attributes.position
    const N = pos.count
    const step = Math.max(1, Math.floor(N / 20000))
    const wy = []
    const e = m.elements
    for (let i = 0; i < N; i += step) {
      const x = pos.getX(i); const y = pos.getY(i); const z = pos.getZ(i)
      wy.push(e[1] * x + e[5] * y + e[9] * z + e[13])
    }
    wy.sort((a, b) => a - b)
    const q = (p) => +wy[Math.floor(p * (wy.length - 1))].toFixed(2)
    const hist = new Array(20).fill(0)
    const lo = wy[0]; const hi = wy[wy.length - 1]
    for (const v of wy) hist[Math.min(19, Math.floor(((v - lo) / (hi - lo)) * 20))]++
    return {
      camPosBeforeFreeze: camBefore,
      matrixWorldBasis: basis,
      vertexWorldY: { min: q(0), p1: q(0.01), p25: q(0.25), p50: q(0.5), p75: q(0.75), p99: q(0.99), max: q(1) },
      histBuckets: hist,
      yRange: [+lo.toFixed(2), +hi.toFixed(2)],
    }
  })
  console.log(JSON.stringify(rep, null, 1))
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

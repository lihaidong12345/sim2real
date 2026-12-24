// 票83 现场验尸:__THREE_DEVTOOLS__ 钩子抓 renderer→包 render 抓 scene→遍历大网格对象
// dump 每个的 rotation/position/matrixWorld 基向量/世界 bbox——直接看模型在运行时躺没躺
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
  const card = page.locator('text=SOUTH_BUILDING_RECON').first()
  if (await card.count()) await card.click()
  await page.waitForTimeout(12000)

  const report = await page.evaluate(async () => {
    const out = { rendererCount: window.__renderers.length }
    const r = window.__renderers[window.__renderers.length - 1]
    if (!r) return out
    // 包一层 render 抓 scene(下一帧由应用自己的循环触发)
    if (!r.__hooked) {
      r.__hooked = true
      const orig = r.render.bind(r)
      r.render = (sc, cam) => {
        window.__lastScene = sc
        window.__lastCam = cam
        return orig(sc, cam)
      }
    }
    await new Promise((res) => setTimeout(res, 800))
    const sc = window.__lastScene
    if (!sc) return { ...out, scene: false }
    out.scene = true
    // 找大网格
    const big = []
    sc.traverse((o) => {
      if (o.isMesh && o.geometry && o.geometry.attributes && o.geometry.attributes.position) {
        const n = o.geometry.attributes.position.count
        if (n > 20000) big.push(o)
      }
    })
    out.bigMeshes = big.map((o) => {
      const g = o.geometry
      g.computeBoundingBox()
      const bb = g.boundingBox
      const span = [bb.max.x - bb.min.x, bb.max.y - bb.min.y, bb.max.z - bb.min.z]
      const wb = new (o.position.constructor === Number ? Object : Object)()
      // 世界盒
      const box3 = null
      const m = o.matrixWorld
      const basis = {
        x: [m.elements[0], m.elements[1], m.elements[2]],
        y: [m.elements[4], m.elements[5], m.elements[6]],
        z: [m.elements[8], m.elements[9], m.elements[10]],
      }
      let chain = []
      let p = o
      while (p) {
        chain.push(`${p.name || p.type}(rot=${p.rotation ? [p.rotation.x, p.rotation.y, p.rotation.z].map((v) => +v.toFixed(3)).join(',') : '-'})`)
        p = p.parent
      }
      return {
        verts: o.geometry.attributes.position.count,
        name: o.name,
        localBBoxSpan: span.map((v) => +v.toFixed(2)),
        worldBasis: basis,
        rotEuler: [o.rotation.x, o.rotation.y, o.rotation.z].map((v) => +v.toFixed(4)),
        pos: [o.position.x, o.position.y, o.position.z].map((v) => +v.toFixed(2)),
        chain: chain.join(' <- '),
      }
    })
    // 相机位
    if (window.__lastCam) {
      out.cam = {
        pos: window.__lastCam.position.toArray().map((v) => +v.toFixed(1)),
        up: window.__lastCam.up.toArray(),
      }
    }
    return out
  })
  console.log(JSON.stringify(report, null, 1))
  await page.screenshot({ path: '../../.scratch/tmp/t83b-final.png' })
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

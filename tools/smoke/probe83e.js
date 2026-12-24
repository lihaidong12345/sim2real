// 票83 终局2:逐对象世界AABB——谁在「扁平环」体积里,谁就是躺倒物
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

  const report = await page.evaluate(async () => {
    const r = window.__renderers[window.__renderers.length - 1]
    if (!r.__hooked) {
      r.__hooked = true
      const orig = r.render.bind(r)
      r.render = (sc, cam) => {
        window.__lastScene = sc
        return orig(sc, cam)
      }
    }
    await new Promise((res) => setTimeout(res, 900))
    const sc = window.__lastScene
    const out = []
    sc.traverse((o) => {
      if (!o.isMesh || !o.geometry || !o.geometry.attributes || !o.geometry.attributes.position) return
      if (!o.visible) return
      const g = o.geometry
      g.computeBoundingBox()
      const bb = g.boundingBox
      const m = o.matrixWorld
      // 8 角变换到世界,取 AABB(纯数学,不依赖类)
      const corners = []
      for (const x of [bb.min.x, bb.max.x])
        for (const y of [bb.min.y, bb.max.y])
          for (const z of [bb.min.z, bb.max.z]) corners.push([x, y, z])
      const wx = []; const wy = []; const wz = []
      for (const [x, y, z] of corners) {
        const e = m.elements
        wx.push(e[0] * x + e[4] * y + e[8] * z + e[12])
        wy.push(e[1] * x + e[5] * y + e[9] * z + e[13])
        wz.push(e[2] * x + e[6] * y + e[10] * z + e[14])
      }
      const mm = (a) => [Math.min(...a), Math.max(...a)]
      const [x0, x1] = mm(wx); const [y0, y1] = mm(wy); const [z0, z1] = mm(wz)
      out.push({
        name: o.name || '(unnamed)',
        verts: g.attributes.position.count,
        world: { x: [+x0.toFixed(1), +x1.toFixed(1)], y: [+y0.toFixed(1), +y1.toFixed(1)], z: [+z0.toFixed(1), +z1.toFixed(1)] },
        span: { x: +(x1 - x0).toFixed(1), y: +(y1 - y0).toFixed(1), z: +(z1 - z0).toFixed(1) },
      })
    })
    out.sort((a, b) => b.span.x + b.span.z - (a.span.x + a.span.z))
    return { count: out.length, objects: out.slice(0, 12) }
  })
  console.log(JSON.stringify(report, null, 1))
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

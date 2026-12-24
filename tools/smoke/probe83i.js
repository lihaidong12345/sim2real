// 票83 全类型解剖:不筛 isMesh,任何 Object3D 都看;全量网络请求清单
const { chromium } = require('playwright-core')

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  const fetches = []
  page.on('response', (r) => {
    const u = r.url()
    if (!/\.(js|css|png|ico|svg|woff|html)(\?|$)/.test(u)) fetches.push(`${r.status()} ${u.slice(0, 120)}`)
  })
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
  await page.waitForTimeout(14000)

  const rep = await page.evaluate(async () => {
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
    sc.updateMatrixWorld(true)
    const objs = []
    sc.traverse((o) => {
      const hasGeo = o.geometry && o.geometry.attributes && o.geometry.attributes.position
      if (!hasGeo) return
      const g = o.geometry
      g.computeBoundingBox()
      const bb = g.boundingBox
      const m = o.matrixWorld
      const e = m.elements
      const ys = []
      const xs = []
      const zs = []
      const c = [
        [bb.min.x, bb.min.y, bb.min.z], [bb.max.x, bb.min.y, bb.min.z], [bb.min.x, bb.max.y, bb.min.z],
        [bb.min.x, bb.min.y, bb.max.z], [bb.max.x, bb.max.y, bb.min.z], [bb.max.x, bb.min.y, bb.max.z],
        [bb.min.x, bb.max.y, bb.max.z], [bb.max.x, bb.max.y, bb.max.z],
      ]
      for (const [x, y, z] of c) {
        xs.push(e[0] * x + e[4] * y + e[8] * z + e[12])
        ys.push(e[1] * x + e[5] * y + e[9] * z + e[13])
        zs.push(e[2] * x + e[6] * y + e[10] * z + e[14])
      }
      objs.push({
        cls: o.constructor.name,
        name: o.name || '(unnamed)',
        visible: o.visible,
        n: o.geometry.attributes.position.count,
        wy: [+Math.min(...ys).toFixed(1), +Math.max(...ys).toFixed(1)],
        wx: [+Math.min(...xs).toFixed(1), +Math.max(...xs).toFixed(1)],
        wz: [+Math.min(...zs).toFixed(1), +Math.max(...zs).toFixed(1)],
      })
    })
    objs.sort((a, b) => (b.wx[1] - b.wx[0]) - (a.wx[1] - a.wx[0]))
    return { total: objs.length, objs: objs.slice(0, 15) }
  })
  console.log('=== 场景对象(按水平尺寸排序,前15) ===')
  for (const o of rep.objs) {
    console.log(`${o.cls.padEnd(14)} ${o.name.padEnd(22)} vis=${String(o.visible).padEnd(5)} n=${String(o.n).padStart(7)} wx[${o.wx}] wy[${o.wy}] wz[${o.wz}]`)
  }
  console.log('=== 网络请求(非静态资源) ===')
  for (const f of fetches) console.log(' ', f)
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

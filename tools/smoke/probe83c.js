// 票83 终局对照:碰撞层 localStorage A/B + 全量对象解剖(不限顶点)
const { chromium } = require('playwright-core')

async function runPass(browser, tag, collisionOff) {
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  if (collisionOff) {
    await page.addInitScript(() => localStorage.setItem('sim2real.collision-mode', 'off'))
  }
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
    const r = window.__renderers[window.__renderers.length - 1]
    if (!r) return { err: 'no renderer' }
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
    if (!sc) return { err: 'no scene' }
    const groups = {}
    let total = 0
    sc.traverse((o) => {
      if (!o.isMesh || !o.geometry || !o.geometry.attributes || !o.geometry.attributes.position) return
      total += 1
      const base = (o.name || o.type).replace(/\d+.*$/, '') || o.type
      const g = (groups[base] = groups[base] || { n: 0, visible: 0, sample: null })
      g.n += 1
      if (o.visible) g.visible += 1
      if (!g.sample) {
        g.sample = {
          name: o.name,
          verts: o.geometry.attributes.position.count,
          visible: o.visible,
          parentRot: o.parent ? [o.parent.rotation.x, o.parent.rotation.y, o.parent.rotation.z].map((v) => +v.toFixed(3)) : null,
          parentName: o.parent ? o.parent.name || o.parent.type : null,
          worldPos: (() => {
            const v = new (o.position.constructor)(0, 0, 0).applyMatrix4(o.matrixWorld)
            return [v.x, v.y, v.z].map((x) => +x.toFixed(1))
          })(),
          worldBasisZ: [o.matrixWorld.elements[8], o.matrixWorld.elements[9], o.matrixWorld.elements[10]].map((x) => +x.toFixed(2)),
        }
      }
    })
    const cam = window.__lastCam
    return {
      totalMeshes: total,
      groups,
      camPos: cam ? cam.position.toArray().map((v) => +v.toFixed(1)) : null,
    }
  })
  console.log(`===== pass=${tag} collisionOff=${collisionOff} =====`)
  console.log(JSON.stringify(report, null, 1).slice(0, 3500))
  await page.screenshot({ path: `../../.scratch/tmp/t83c-${tag}.png` })
  await page.close()
}

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  await runPass(browser, 'default', false)
  await runPass(browser, 'nocollision', true)
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

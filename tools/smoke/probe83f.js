// 票83 终局3:同相机三连拍——全量/只主网格/只碰撞壳
const { chromium } = require('playwright-core')
const fs = require('fs')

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

  const res = await page.evaluate(async () => {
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
    await new Promise((res) => setTimeout(res, 900))
    const sc = window.__lastScene
    const cam = window.__lastCam
    const groups = { building: [], chunks: [], env: [] }
    sc.traverse((o) => {
      if (!o.isMesh) return
      const n = o.name || ''
      const p = o.parent ? o.parent.name || o.parent.type : ''
      if (n === 'bakedobj') groups.building.push(o)
      else if (n.startsWith('part_')) groups.chunks.push(o)
      else groups.env.push(o)
    })
    const setVis = (arr, v) => arr.forEach((o) => (o.visible = v))
    const savedCam = { pos: cam.position.toArray(), tgt: null }
    // 相机:近水平(类用户正视底部)
    cam.position.set(58, 9, 52)
    cam.lookAt(0, 6, 0)
    const shots = {}
    // 1 全量
    r.render(sc, cam)
    shots.all = r.domElement.toDataURL('image/png')
    // 2 只主网格
    setVis(groups.chunks, false); setVis(groups.env, false)
    r.render(sc, cam)
    shots.buildingOnly = r.domElement.toDataURL('image/png')
    // 3 只碰撞壳
    setVis(groups.building, false); setVis(groups.chunks, true)
    r.render(sc, cam)
    shots.chunksOnly = r.domElement.toDataURL('image/png')
    setVis(groups.building, true); setVis(groups.env, true)
    return {
      counts: { building: groups.building.length, chunks: groups.chunks.length, env: groups.env.length },
      camFov: cam.fov,
      savedCam,
      shots,
    }
  })
  console.log('counts:', JSON.stringify(res.counts), 'fov:', res.camFov)
  for (const [k, data] of Object.entries(res.shots)) {
    fs.writeFileSync(`../../.scratch/tmp/t83f-${k}.png`, Buffer.from(data.split(',')[1], 'base64'))
    console.log('saved', `t83f-${k}.png`)
  }
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

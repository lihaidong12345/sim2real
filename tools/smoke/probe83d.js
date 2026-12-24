// 票83 终局:注入世界轴标记线+手动相机两视角,数据URL存盘——零歧义判躺/站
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
  const card = page.locator('text=SOUTH_BUILDING_RECON').first()
  if (await card.count()) await card.click()
  await page.waitForTimeout(12000)

  const shots = await page.evaluate(async () => {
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
    await new Promise((res) => setTimeout(res, 900))
    const sc = window.__lastScene
    const cam = window.__lastCam
    if (!sc || !cam) return { err: 'no scene/cam' }

    // 借 GridHelper(LineSegments) 的类构造三条世界轴标记线
    let grid = null
    sc.traverse((o) => {
      if (!grid && o.isLineSegments) grid = o
    })
    if (!grid) return { err: 'no linesegments to borrow ctor' }
    const Geom = grid.geometry.constructor
    const Attr = grid.geometry.attributes.position.constructor
    const LineCtor = grid.constructor
    const MatCtor = grid.material.constructor
    function axisLine(from, to, color) {
      const g = new Geom()
      g.setAttribute('position', new Attr(new Float32Array([...from, ...to]), 3))
      const m = new MatCtor({ color, depthTest: false, transparent: true })
      const l = new LineCtor(g, m)
      l.renderOrder = 9999
      l.layers.enableAll ? l.layers.enableAll() : null
      sc.add(l)
      return l
    }
    const up = axisLine([0, 0, 0], [0, 28, 0], 0xff2222) // 红=世界竖直
    const east = axisLine([0, 0, 0], [28, 0, 0], 0x2255ff) // 蓝=世界X
    const north = axisLine([0, 0, 0], [0, 0, 28], 0x22cc44) // 绿=世界Z
    void up; void east; void north

    const shots = {}
    const views = {
      level: { pos: [58, 9, 52], tgt: [0, 7, 0] },   // 近水平,类用户正视
      high: { pos: [0.1, 72, 46], tgt: [0, 0, 0] },  // 高角俯视
    }
    for (const [k, v] of Object.entries(views)) {
      cam.position.set(...v.pos)
      cam.lookAt(...v.tgt)
      r.render(sc, cam)
      shots[k] = r.domElement.toDataURL('image/png')
    }
    return shots
  })

  if (shots.err) {
    console.log('ERR', shots.err)
  } else {
    for (const [k, data] of Object.entries(shots)) {
      const b64 = data.split(',')[1]
      const out = `../../.scratch/tmp/t83d-${k}.png`
      fs.writeFileSync(out, Buffer.from(b64, 'base64'))
      console.log('saved', out)
    }
  }
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

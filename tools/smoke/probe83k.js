// 票83 终章:纯网格+基准杆,人眼高度双方位+默认高机位对照
const { chromium } = require('playwright-core')
const fs = require('fs')
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  await page.addInitScript(() => {
    window.__renderers = []
    window.__THREE_DEVTOOLS__ = { dispatchEvent(e) { if (e && e.detail && e.detail.render) window.__renderers.push(e.detail) } }
  })
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 30000 })
  await page.waitForTimeout(2500)
  await page.locator('text=SOUTH_BUILDING_RECON').first().click()
  await page.waitForTimeout(12000)
  const res = await page.evaluate(async () => {
    const r = window.__renderers[window.__renderers.length - 1]
    if (!r.__hooked) { r.__hooked = true; const orig = r.render.bind(r); r.render = (sc, cam) => { window.__lastScene = sc; window.__lastCam = cam; return orig(sc, cam) } }
    await new Promise((res) => setTimeout(res, 800))
    const sc = window.__lastScene
    const cam = window.__lastCam
    window.requestAnimationFrame = () => 0
    sc.updateMatrixWorld(true)
    // 藏碰撞壳(去青罩),保留主网格+地面+网格线
    sc.traverse((o) => { if (o.isMesh && (o.name || '').startsWith('part_')) o.visible = false })
    // 基准杆:红竖12m 蓝/绿水平
    let proto = null; sc.traverse((o) => { if (!proto && o.isMesh && o.name === 'bakedobj') proto = o })
    const Geom = proto.geometry.constructor, MeshCtor = proto.constructor, MatCtor = proto.material.constructor, Attr = proto.geometry.attributes.position.constructor, Quat = proto.quaternion.constructor, Vec = proto.up.constructor
    function bar(from, to, color, thick) {
      const dx = to[0]-from[0], dy = to[1]-from[1], dz = to[2]-from[2]
      const len = Math.hypot(dx, dy, dz)
      const g = new Geom()
      const t = thick, h = len/2
      const pos = [[-t,-t,h],[t,-t,h],[t,t,h],[-t,t,h],[-t,-t,-h],[t,-t,-h],[t,t,-h],[-t,t,-h]]
      const idx = [0,1,2,0,2,3,4,5,6,4,6,7,0,1,5,0,5,4,2,3,7,2,7,6,0,3,7,0,7,4,1,2,6,1,6,5]
      g.setAttribute('position', new Attr(new Float32Array(pos.flat()), 3)); g.setIndex(idx)
      const m = new MeshCtor(g, new MatCtor({ color, emissive: color, emissiveIntensity: 1 }))
      m.position.set((from[0]+to[0])/2,(from[1]+to[1])/2,(from[2]+to[2])/2)
      const q = new Quat(); q.setFromUnitVectors(new Vec(0,0,1), new Vec(dx/len,dy/len,dz/len)); m.quaternion.copy(q)
      sc.add(m); return m
    }
    bar([0,0,0],[0,12,0],0xff2d2d,0.3)
    bar([0,0,0],[12,0,0],0x2d5bff,0.3)
    bar([0,0,0],[0,0,12],0x27c24c,0.3)
    const shots = {}
    const views = {
      eye_missingside: { pos: [34, 4, -26], tgt: [0, 7, 0] },  // 人眼4m,从北东侧看(缺照侧朝向存疑,取对角)
      eye_facade: { pos: [-30, 4, 28], tgt: [0, 7, 0] },       // 人眼4m,对面方位
      high_default: { pos: [10.1, 22.2, 18.2], tgt: [0, 1, 0] },
    }
    for (const [k, v] of Object.entries(views)) {
      cam.position.set(...v.pos); cam.lookAt(...v.tgt)
      r.render(sc, cam)
      shots[k] = r.domElement.toDataURL('image/png')
    }
    return shots
  })
  for (const [k, data] of Object.entries(res)) {
    fs.writeFileSync(`../../.scratch/tmp/t83k-${k}.png`, Buffer.from(data.split(',')[1], 'base64'))
    console.log('saved', `t83k-${k}.png`)
  }
  await browser.close()
})().catch((e) => { console.error('[probe] FAIL', e); process.exit(1) })

// 票83 高度染色终审:网格顶点按世界Y染色(蓝0m→绿9m→红18m),同机位重渲用户标注的两视角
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
    // 藏碰撞壳
    sc.traverse((o) => { if (o.isMesh && (o.name || '').startsWith('part_')) o.visible = false })
    // 主网格:换顶点色材质(世界Y→色相 240°蓝→0°红)
    let mesh = null
    sc.traverse((o) => { if (o.isMesh && o.name === 'bakedobj') mesh = o })
    const posAttr = mesh.geometry.attributes.position
    const N = posAttr.count
    const e = mesh.matrixWorld.elements
    const colors = new Float32Array(N * 3)
    const Y_MIN = -4, Y_MAX = 19
    for (let i = 0; i < N; i++) {
      const wy = e[1] * posAttr.getX(i) + e[5] * posAttr.getY(i) + e[9] * posAttr.getZ(i) + e[13]
      const t = Math.max(0, Math.min(1, (wy - Y_MIN) / (Y_MAX - Y_MIN)))
      // 蓝(0,0,1)→青→绿→黄→红(1,0,0):色相 240→0
      const hue = (1 - t) * 240
      const c = new (mesh.material.color.constructor)().setHSL(hue / 360, 1, 0.5)
      colors[i * 3] = c.r; colors[i * 3 + 1] = c.g; colors[i * 3 + 2] = c.b
    }
    mesh.geometry.setAttribute('color', new (posAttr.constructor)(colors, 3))
    const origMat = mesh.material
    const MatCtor = origMat.constructor
    mesh.material = new MatCtor({ vertexColors: true, side: 2 /* DoubleSide */ })
    // 基准杆沿用三色(与染色区分:杆用纯黑白条纹?保持红/蓝/绿杆会与染色混淆——改用黑+白杆)
    let proto = mesh
    const Geom = proto.geometry.constructor, MeshCtor = proto.constructor
    function bar(from, to, color, thick) {
      const dx = to[0]-from[0], dy = to[1]-from[1], dz = to[2]-from[2]
      const len = Math.hypot(dx, dy, dz)
      const g = new Geom(); const t = thick, h = len/2
      const pos = [[-t,-t,h],[t,-t,h],[t,t,h],[-t,t,h],[-t,-t,-h],[t,-t,-h],[t,t,-h],[-t,t,-h]]
      const idx = [0,1,2,0,2,3,4,5,6,4,6,7,0,1,5,0,5,4,2,3,7,2,7,6,0,3,7,0,7,4,1,2,6,1,6,5]
      g.setAttribute('position', new (posAttr.constructor)(new Float32Array(pos.flat()), 3)); g.setIndex(idx)
      const m = new MeshCtor(g, new MatCtor({ color }))
      m.position.set((from[0]+to[0])/2,(from[1]+to[1])/2,(from[2]+to[2])/2)
      const q = new (proto.quaternion.constructor)(); q.setFromUnitVectors(new (proto.up.constructor)(0,0,1), new (proto.up.constructor)(dx/len,dy/len,dz/len)); m.quaternion.copy(q)
      sc.add(m); return m
    }
    const bars = [bar([0,0,0],[0,12,0],0x000000,0.35), bar([0,0,0],[12,0,0],0x888888,0.35), bar([0,0,0],[0,0,12],0xcccccc,0.35)]
    const shots = {}
    const views = {
      eye_facade_hc: { pos: [-30, 4, 28], tgt: [0, 7, 0] },
      eye_missingside_hc: { pos: [34, 4, -26], tgt: [0, 7, 0] },
      high_default_hc: { pos: [10.1, 22.2, 18.2], tgt: [0, 1, 0] },
    }
    for (const [k, v] of Object.entries(views)) {
      cam.position.set(...v.pos); cam.lookAt(...v.tgt)
      r.render(sc, cam)
      shots[k] = r.domElement.toDataURL('image/png')
    }
    // 还原
    mesh.material = origMat
    bars.forEach((b) => sc.remove(b))
    return shots
  })
  for (const [k, data] of Object.entries(res)) {
    fs.writeFileSync(`../../.scratch/tmp/${k}.png`, Buffer.from(data.split(',')[1], 'base64'))
    console.log('saved', `${k}.png`)
  }
  await browser.close()
})().catch((e) => { console.error('[probe] FAIL', e); process.exit(1) })

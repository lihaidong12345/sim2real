// 票83 终局4:冻结 rAF,手动渲染真正的人眼高度视角(不被应用循环覆盖)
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
    // 冻结应用渲染循环:rAF 不再排队,画布归我
    window.__origRAF = window.requestAnimationFrame
    window.requestAnimationFrame = () => 0
    // 世界轴标记:三根粗盒(红=竖直6m,蓝=东,绿=北),借几何类构造
    let anyMesh = null
    sc.traverse((o) => { if (!anyMesh && o.isMesh) anyMesh = o })
    const Geom = anyMesh.geometry.constructor
    const MeshCtor = anyMesh.constructor
    const MatCtor = anyMesh.material.constructor
    function bar(from, to, color, thick) {
      const g = new Geom()
      const dx = to[0]-from[0], dy = to[1]-from[1], dz = to[2]-from[2]
      const len = Math.hypot(dx, dy, dz)
      const pos = [[-thick,-thick,len/2],[thick,-thick,len/2],[thick,thick,len/2],[-thick,thick,len/2],[-thick,-thick,-len/2],[thick,-thick,-len/2],[thick,thick,-len/2],[-thick,thick,-len/2]]
      const idx = [0,1,2,0,2,3, 4,5,6,4,6,7, 0,1,5,0,5,4, 2,3,7,2,7,6, 0,3,7,0,7,4, 1,2,6,1,6,5]
      g.setAttribute('position', new (anyMesh.geometry.attributes.position.constructor)(new Float32Array(pos.flat()), 3))
      g.setIndex(idx)
      const m = new MeshCtor(g, new MatCtor({ color, emissive: color, emissiveIntensity: 0.9 }))
      m.position.set((from[0]+to[0])/2, (from[1]+to[1])/2, (from[2]+to[2])/2)
      // 朝向:把本地 +Z 指向 to-from
      const q = new (anyMesh.quaternion.constructor)()
      q.setFromUnitVectors(new (anyMesh.up.constructor)(0, 0, 1), new (anyMesh.up.constructor)(dx/len, dy/len, dz/len))
      m.quaternion.copy(q)
      sc.add(m)
      return m
    }
    bar([0, 0, 0], [0, 12, 0], 0xff2d2d, 0.25) // 红=世界竖直 12m
    bar([0, 0, 0], [12, 0, 0], 0x2d5bff, 0.25) // 蓝=世界X
    bar([0, 0, 0], [0, 0, 12], 0x27c24c, 0.25) // 绿=世界Z
    const shots = {}
    const views = {
      eye5_close: { pos: [26, 5, 24], tgt: [0, 6, 0] },   // 人眼5m,26m外
      eye10_far: { pos: [48, 10, 44], tgt: [0, 8, 0] },   // 人眼10m,远处
      high_ref: { pos: [10.1, 22.2, 18.2], tgt: [0, 1, 0] }, // 默认高机位参照
    }
    for (const [k, v] of Object.entries(views)) {
      cam.position.set(...v.pos)
      cam.lookAt(...v.tgt)
      r.render(sc, cam)
      shots[k] = r.domElement.toDataURL('image/png')
    }
    return shots
  })
  for (const [k, data] of Object.entries(res)) {
    fs.writeFileSync(`../../.scratch/tmp/t83g-${k}.png`, Buffer.from(data.split(',')[1], 'base64'))
    console.log('saved', `t83g-${k}.png`)
  }
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

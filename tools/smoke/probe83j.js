// 票83 数学×像素对质:世界已知点→投影屏幕坐标→回读该像素颜色;dump 相机up/四元数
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
    await new Promise((res) => setTimeout(res, 800))
    const sc = window.__lastScene
    const cam = window.__lastCam
    window.requestAnimationFrame = () => 0 // 冻结循环,画布归我
    sc.updateMatrixWorld(true)

    const camInfo = {
      pos: cam.position.toArray().map((v) => +v.toFixed(1)),
      up: cam.up.toArray(),
      quat: [cam.quaternion.x, cam.quaternion.y, cam.quaternion.z, cam.quaternion.w].map((v) => +v.toFixed(3)),
      fov: cam.fov,
    }
    // 投影函数:世界→NDC→像素
    function project(p) {
      const v = new (cam.position.constructor)(p[0], p[1], p[2])
      v.project(cam)
      return { x: Math.round((v.x * 0.5 + 0.5) * r.domElement.clientWidth), y: Math.round((-v.y * 0.5 + 0.5) * r.domElement.clientHeight), z: +v.z.toFixed(3) }
    }
    // 渲一帧(冻结后由我渲染)
    r.render(sc, cam)
    // 回读像素:拷到2D canvas
    const cnv = r.domElement
    const c2 = document.createElement('canvas')
    c2.width = cnv.width; c2.height = cnv.height
    const ctx = c2.getContext('2d')
    ctx.drawImage(cnv, 0, 0)
    const px = (sx, sy) => {
      const d = ctx.getImageData(Math.round(sx * cnv.width / cnv.clientWidth), Math.round(sy * cnv.height / cnv.clientHeight), 1, 1).data
      return [d[0], d[1], d[2]]
    }
    const probes = {}
    const pts = {
      base_center: [0, 0, 0],       // 楼底中心(若站立=楼与地接触点)
      tower_top: [0, 18.7, 0],      // 塔顶(站立=空中;躺倒=地面附近)
      mid_sky_above_tower: [0, 30, 0],
      grid_far_east: [60, 0, 0],
      building_x_end_top: [0, 18.7, -9], // 站立时楼体最高角
    }
    for (const [k, p] of Object.entries(pts)) {
      const s = project(p)
      probes[k] = { world: p, screen: s, pixel: s.z < 1 ? px(s.x, s.y) : 'behind' }
    }
    return { camInfo, canvas: [cnv.width, cnv.height], probes }
  })
  console.log(JSON.stringify(rep, null, 1))
  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

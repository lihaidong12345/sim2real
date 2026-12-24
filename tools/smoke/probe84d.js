// 票84 v1.2 数值对质:显式机位(camera_enu/target_enu)fly-to 后相机/orbit中心 实况 vs meta
// 期望:cam = enuToWorld(camera_enu);target = 原位自转 pivot = cam + 0.4m 沿视线
// (viewpointFlyPose v1.2.1:target_enu 只定视线方向,orbit 中心=机位前方 ε)
const { chromium } = require('playwright-core')
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1200, height: 800 } })
  await page.goto('http://127.0.0.1:8421/scenes?debugCam=1', { waitUntil: 'networkidle', timeout: 90000 })
  await page.waitForTimeout(1500)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(20000)
  // enuToWorld(p) = (x, z, -y+0.07)(kannonzaki glb x 已居中,平移仅 z≈+0.07)
  const toW = ([x, y, z]) => [x, z, -y + 0.07]
  const names = ['砖隧道入口', '隧道内部', '砖隧道出口', '炮台遗迹', '遗址全景']
  const poses = [
    { cam: [64.0, -13.6, 2.4], tgt: [52.0, -13.8, 2.1] },
    { cam: [28.0, -12.5, 3.9], tgt: [0.0, -11.6, 3.85] },
    { cam: [-11.0, -9.5, 6.0], tgt: [-20.0, 0.5, 5.95] },
    { cam: [-38.0, 6.0, 10.8], tgt: [-48.0, 12.0, 9.8] },
    { cam: [0.0, -78.0, 82.0], tgt: [0.0, -4.0, 1.5] },
  ]
  const EPS = 0.4
  const TOL_CAM = 0.8
  const TOL_TGT = 0.25
  let fail = 0
  for (let i = 0; i < names.length; i++) {
    const cw = toW(poses[i].cam)
    const tw = toW(poses[i].tgt)
    const d = tw.map((n, k) => n - cw[k])
    const len = Math.hypot(...d)
    const pivot = cw.map((n, k) => n + (EPS * d[k]) / len)
    await page.locator('.vp-list button', { hasText: names[i] }).first().click()
    await page.waitForTimeout(1800)
    const st = await page.evaluate(() => window.__previewCam())
    const dCam = Math.hypot(st.cam[0] - cw[0], st.cam[1] - cw[1], st.cam[2] - cw[2])
    const dTgt = Math.hypot(st.target[0] - pivot[0], st.target[1] - pivot[1], st.target[2] - pivot[2])
    const ok = dCam <= TOL_CAM && dTgt <= TOL_TGT
    if (!ok) fail++
    console.log(
      `[84d] ${ok ? 'PASS' : 'FAIL'} ${names[i]}: dCam=${dCam.toFixed(2)} dPivot=${dTgt.toFixed(2)} ` +
        `cam=${JSON.stringify(st.cam)} tgt=${JSON.stringify(st.target)} 期望pivot=${pivot.map((n) => +n.toFixed(2))}`,
    )
  }
  await browser.close()
  if (fail) {
    console.error(`[84d] FAIL ${fail}/${names.length} 节点机位偏差超限`)
    process.exit(1)
  }
  console.log('[84d] done: 5 节点显式机位+原位自转 pivot 全部命中')
})().catch((e) => { console.error('[84d] FAIL', e); process.exit(1) })

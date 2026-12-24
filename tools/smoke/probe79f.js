// 票79 朝向对照三连拍:A=平台产物直接导入(无 RotX) B=平台产物+RotX(-90°) C=原始源档直接导入
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t79/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  page.on('console', (m) => { if (m.type() === 'error') console.log('[viewer-err]', m.text().slice(0, 200)) })
  page.on('response', (r) => { if (r.status() >= 400) console.log('[http-err]', r.status(), r.url()) })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 300)))
  page.on('console', (m) => { if (m.type() === 'warning' || m.type() === 'info') console.log('[console]', m.text().slice(0, 150)) })

  // A:平台产物,rot=0(直接导入,无旋转)
  await page.goto('http://127.0.0.1:8421/assets/probe79/viewer.html?src=/assets/replica/kannonzaki.glb&rot=0', { waitUntil: 'networkidle', timeout: 120000 })
  await page.waitForTimeout(22000)
  console.log('[A]', await page.locator('#info').textContent())
  await page.screenshot({ path: OUT + 'A-product-rot0.png' })

  // B:平台产物 + RotX(-90°)(平台链路)
  await page.click('#toggle')
  await page.waitForTimeout(1500)
  console.log('[B]', await page.locator('#info').textContent())
  await page.screenshot({ path: OUT + 'B-product-rot90.png' })

  // C:原始 Sketchfab 源档,rot=0(直接导入)
  await page.goto('http://127.0.0.1:8421/assets/probe79/viewer.html?src=/assets/probe79/src.glb&rot=0', { waitUntil: 'networkidle', timeout: 120000 })
  await page.waitForTimeout(22000)
  console.log('[C]', await page.locator('#info').textContent())
  await page.screenshot({ path: OUT + 'C-source-rot0.png' })

  // D:原始源档 + RotX(-90°)(若把平台旋转套到源档上)
  await page.click('#toggle')
  await page.waitForTimeout(1500)
  await page.screenshot({ path: OUT + 'D-source-rot90.png' })

  await browser.close()
  console.log('done')
})().catch((e) => { console.error('FAIL', e); process.exit(1) })

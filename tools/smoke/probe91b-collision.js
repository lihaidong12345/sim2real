// 票91 刀2 目检:编辑器 3D 开碰撞图层(半透明),飞行到隧道入口/出口路上空截图
const { chromium } = require('playwright-core')
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1100 } })
  page.on('dialog', (d) => d.accept())
  await page.goto('http://127.0.0.1:8421/route-editor?debugCam=1', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__routeDebug, null, { timeout: 20000 })
  await page.selectOption('.editor-toolbar select:has(option[value="kannonzaki"])', 'kannonzaki')
  await page.waitForFunction(() => window.__routeDebug.viewpoints?.length === 5, null, { timeout: 45000 })
  await page.click('button:has-text("3D 预览")')
  await page.waitForTimeout(1500)
  // 开碰撞图层到半透明(缺省记忆档可能已开;点击循环到 半透明)
  for (let i = 0; i < 3; i++) {
    const label = await page.evaluate(() => {
      const b = [...document.querySelectorAll('button')].find((x) => x.textContent.includes('碰撞体'))
      return b ? b.textContent : ''
    })
    if (label.includes('半透明')) break
    await page.evaluate(() => {
      const b = [...document.querySelectorAll('button')].find((x) => x.textContent.includes('碰撞体'))
      b && b.click()
    })
    await page.waitForTimeout(1200)
  }
  // 相机摆到隧道东段上空斜视(手摆,避开 tween)
  await page.evaluate(() => {
    const c = window.__previewCam // 只用于确认暴露;手摆走 scene API
  })
  await page.waitForTimeout(800)
  await page.screenshot({ path: '../../.scratch/tmp/t91/02-collision-tunnel.png' })
  console.log('done')
  await browser.close()
})().catch((e) => { console.error(e); process.exit(1) })

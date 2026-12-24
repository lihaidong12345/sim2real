// 票84 双击聚焦数值对质:双击模型面(隧道带)→ target 应移到命中点
const { chromium } = require('playwright-core')
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1200, height: 800 } })
  await page.goto('http://127.0.0.1:8421/scenes?debugCam=1', { waitUntil: 'networkidle', timeout: 90000 })
  await page.waitForTimeout(1500)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(20000)
  await page.locator('.vp-list button', { hasText: '隧道内部' }).first().click()
  await page.waitForTimeout(1600)
  const before = await page.evaluate(() => window.__previewCam())
  // 隧道内视角(见 it2a:出口亮斑在画布中部):依次试点直到命中
  const canvas = page.locator('canvas').first()
  const box = await canvas.boundingBox()
  for (const [fx, fy] of [[0.58, 0.62], [0.5, 0.5], [0.7, 0.7], [0.4, 0.35]]) {
    await canvas.dblclick({ position: { x: box.width * fx, y: box.height * fy } })
    await page.waitForTimeout(800)
    const now = await page.evaluate(() => window.__previewCam())
    const moved = Math.hypot(
      now.target[0] - before.target[0],
      now.target[1] - before.target[1],
      now.target[2] - before.target[2],
    )
    if (moved > 0.5) {
      const after = now
      console.log(`[84e] 双击(${fx},${fy}) 命中: target 前=${JSON.stringify(before.target)} 后=${JSON.stringify(after.target)} 位移=${moved.toFixed(2)}m`)
      console.log(`[84e] 双击后相机原位: 前=${JSON.stringify(before.cam)} 后=${JSON.stringify(after.cam)}`)
      await page.screenshot({ path: '../../.scratch/tmp/t84/22-dblclick-tunnel.png' })
      await browser.close()
      console.log('[84e] done')
      return
    }
  }
  console.log('[84e] FAIL 四个点位均未命中模型面')
  await browser.close()
  process.exit(1)
})().catch((e) => { console.error('[84e] FAIL', e); process.exit(1) })

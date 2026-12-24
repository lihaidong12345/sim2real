const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t79/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8421/replay', { waitUntil: 'networkidle', timeout: 60000 })
  await page.waitForTimeout(2500)
  const t79 = page.locator('text=t79 kannonzaki ring flight').first()
  if (await t79.count()) await t79.click().catch(() => {})
  await page.waitForTimeout(9000)
  const follow = page.locator('text=跟随机体').first()
  if (await follow.count()) await follow.click().catch(() => {})
  await page.waitForTimeout(1000)
  const canvas = page.locator('canvas').first()
  // 大幅拉远 + 上抬相机到俯角
  await canvas.hover()
  for (let i = 0; i < 14; i++) { await page.mouse.wheel(0, 400); await page.waitForTimeout(120) }
  await page.mouse.down(); await page.mouse.move(800, 900, { steps: 16 }); await page.mouse.up()
  await page.waitForTimeout(2000)
  await page.screenshot({ path: OUT + '09-replay-top.png' })
  await browser.close()
  console.log('[79e] done')
})().catch((e) => { console.error('[79e] FAIL', e); process.exit(1) })

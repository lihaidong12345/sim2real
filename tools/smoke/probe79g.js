// 票79 翻案复验:平台内(带 RotX(-90°))预览+回放,烘焙修复后应直立且 trace/场景对位
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t79/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 60000 })
  await page.waitForTimeout(2000)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(15000)
  const btn = page.locator('button', { hasText: '世界轴' }).first()
  if (await btn.count()) { await btn.click(); await page.waitForTimeout(1000) }
  await page.screenshot({ path: OUT + '10-platform-fixed-gizmo.png' })
  const canvas = page.locator('canvas').first()
  await canvas.hover()
  for (let i = 0; i < 8; i++) { await page.mouse.wheel(0, -240); await page.waitForTimeout(150) }
  await page.waitForTimeout(1000)
  await page.screenshot({ path: OUT + '11-platform-fixed-closeup.png' })
  await browser.close()

  const b2 = await chromium.launch({ channel: 'msedge', headless: true })
  const p2 = await b2.newPage({ viewport: { width: 1600, height: 900 } })
  await p2.goto('http://127.0.0.1:8421/replay', { waitUntil: 'networkidle', timeout: 60000 })
  await p2.waitForTimeout(2500)
  const t79 = p2.locator('text=t79 kannonzaki ring flight').first()
  if (await t79.count()) await t79.click().catch(() => {})
  await p2.waitForTimeout(12000)
  const follow = p2.locator('text=跟随机体').first()
  if (await follow.count()) await follow.click().catch(() => {})
  await p2.waitForTimeout(1000)
  const c2 = p2.locator('canvas').first()
  await c2.hover()
  for (let i = 0; i < 12; i++) { await p2.mouse.wheel(0, 380); await p2.waitForTimeout(120) }
  await p2.mouse.down(); await p2.mouse.move(800, 860, { steps: 14 }); await p2.mouse.up()
  await p2.waitForTimeout(1800)
  await p2.screenshot({ path: OUT + '12-replay-fixed.png' })
  await b2.close()
  console.log('[79g] done')
})().catch((e) => { console.error('[79g] FAIL', e); process.exit(1) })

// 票79 验收①-三视图段:回放视图加载 kannonzaki 场景 + t79 M3 trace 对位截图
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t79/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8421/replay', { waitUntil: 'networkidle', timeout: 60000 })
  await page.waitForTimeout(2500)
  // 任务下拉/列表里选 t79 任务(默认可能已是最新)
  const t79 = page.locator('text=t79 kannonzaki ring flight').first()
  console.log('[79c] 回放页 t79 任务可见:', await t79.count())
  if (await t79.count()) await t79.click().catch(() => {})
  await page.waitForTimeout(15000)
  await page.screenshot({ path: OUT + '07-replay.png' })
  await browser.close()
  console.log('[79c] done')
})().catch((e) => { console.error('[79c] FAIL', e); process.exit(1) })

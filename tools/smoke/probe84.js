// 票84 场景观察点浏览器验收:预览节点上屏/fly-to/双击聚焦 + Replay/Monitor 相机预设
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t84/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })

  // 1) 预览:场景管理 → kannonzaki → 观察点 chips 上屏
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 90000 })
  await page.waitForTimeout(1500)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(20000) // glb 装载
  const chips = page.locator('.vp-list button')
  const n = await chips.count()
  console.log('[84] 预览观察点 chips:', n)
  if (n < 5) console.log('[84] WARN chips<5')
  await page.screenshot({ path: OUT + '01-preview-nodes.png' })

  // 2) fly-to:点击「隧道段·东」chip,相机 tween 到位
  await page.locator('.vp-list button', { hasText: '隧道内部' }).first().click()
  await page.waitForTimeout(1500)
  await page.screenshot({ path: OUT + '02-preview-flyto.png' })

  // 3) 双击聚焦:双击画布中部(模型面)→ orbit target 移到命中点
  const canvas = page.locator('canvas').first()
  const box = await canvas.boundingBox()
  console.log('[84] 画布尺寸:', box && `${box.width}x${box.height}`)
  await canvas.dblclick({ position: { x: box ? box.width * 0.5 : 700, y: box ? box.height * 0.55 : 280 } })
  await page.waitForTimeout(1000)
  await page.screenshot({ path: OUT + '03-preview-dblclick.png' })

  // 4) Replay:t79b kannonzaki 任务 → 观察点 chips → 点「炮台」跳转
  const p2 = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await p2.goto('http://127.0.0.1:8421/replay', { waitUntil: 'networkidle', timeout: 90000 })
  await p2.waitForTimeout(2000)
  const t = p2.locator('text=t79b kannonzaki recentered ring').first()
  console.log('[84] t79b 任务可见:', await t.count())
  if (await t.count()) await t.click().catch(() => {})
  await p2.waitForTimeout(12000)
  const rchips = p2.locator('.status-item .vp-btn').filter({ hasText: /炮台|隧道|全景/ })
  console.log('[84] 回放观察点 chips:', await rchips.count())
  await p2.screenshot({ path: OUT + '04-replay.png' })
  const rp = p2.locator('.vp-btn', { hasText: '炮台遗迹' }).first()
  if (await rp.count()) {
    await rp.click()
    await p2.waitForTimeout(1500)
  }
  await p2.screenshot({ path: OUT + '05-replay-flyto.png' })

  // 5) Monitor:场景过滤 kannonzaki(无任务也装载)→ 观察点 chips → 点「东段树丛」
  const p3 = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await p3.goto('http://127.0.0.1:8421/monitor', { waitUntil: 'networkidle', timeout: 90000 })
  await p3.waitForTimeout(2500)
  await p3.locator('select.form-input').last().selectOption({ label: 'kannonzaki · 实景' }).catch(() => {})
  await p3.waitForTimeout(15000)
  await p3.screenshot({ path: OUT + '06-monitor.png' })
  const mp = p3.locator('.vp-btn', { hasText: '砖隧道入口' }).first()
  console.log('[84] 监控观察点 chips:', await mp.count())
  if (await mp.count()) {
    await mp.click()
    await p3.waitForTimeout(1500)
  }
  await p3.screenshot({ path: OUT + '07-monitor-flyto.png' })

  await browser.close()
  console.log('[84] done')
})().catch((e) => { console.error('[84] FAIL', e); process.exit(1) })

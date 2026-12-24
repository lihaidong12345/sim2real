// 票79 验收①-4k 段(续 probe79):route.fetch 穿缓存(不依赖 CDP setCacheDisabled),
// 确保 4k 真加载(资源记录应 ~66MB 而非 304 的 322B),近景截图,完了恢复 1k 正档。
const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
const { chromium } = require('playwright-core')
const fs = require('fs')
const OUT = '../../.scratch/tmp/t79/'
const pub = RP('code/platform/frontend/public/assets/replica/kannonzaki.glb')
const dist = RP('code/platform/frontend/dist/assets/replica/kannonzaki.glb')
const v4 = RP('assets/scenes/kannonzaki/visual_4k.glb')
const v1 = RP('assets/scenes/kannonzaki/visual.glb')

;(async () => {
  fs.copyFileSync(v4, pub)
  fs.copyFileSync(v4, dist) // 服务面=dist(票38),双副本都换
  console.log('[79b] 4k 已入 public+dist:', fs.statSync(pub).size, 'B')

  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 } })
  await ctx.route('**/assets/replica/kannonzaki.glb', async (route) => {
    const resp = await route.fetch() // 网络新鲜取,绕过 304
    await route.fulfill({ response: resp })
  })
  const page = await ctx.newPage()
  const t0 = Date.now()
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 120000 })
  await page.waitForTimeout(1500)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(20000)
  console.log('[79b] 4k 墙钟(点击到截图):', Date.now() - t0, 'ms')
  const res = await page.evaluate(() => {
    const e = performance.getEntriesByType('resource').filter(r => r.name.includes('kannonzaki'))
    return e.map(r => ({ f: r.name.split('/').pop(), ms: Math.round(r.duration), B: r.transferSize || r.encodedBodySize }))
  })
  console.log('[79b] 4k 资源记录:', JSON.stringify(res))
  await page.screenshot({ path: OUT + '05-4k-default.png' })
  const canvas = page.locator('canvas').first()
  await canvas.hover()
  for (let i = 0; i < 10; i++) { await page.mouse.wheel(0, -240); await page.waitForTimeout(150) }
  await page.waitForTimeout(1200)
  await page.screenshot({ path: OUT + '06-4k-closeup.png' })
  await browser.close()

  fs.copyFileSync(v1, pub)
  fs.copyFileSync(v1, dist)
  const ok = fs.readFileSync(pub).equals(fs.readFileSync(v1)) && fs.readFileSync(dist).equals(fs.readFileSync(v1))
  console.log('[79b] 已恢复 1k 正档(public+dist 字节一致):', ok)
})().catch((e) => { console.error('[79b] FAIL', e); process.exit(1) })

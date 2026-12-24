// 票79 验收①:kannonzaki 预览实机截图(票76 判据:纹理验收必须实机浏览器近景)
// 序列:默认全景 → 世界轴 gizmo 开(红=Y竖直物证) → 近景 → 低角墙根 → 4k 捣档近景+加载耗时
const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
const { chromium } = require('playwright-core')
const fs = require('fs')
const OUT = '../../.scratch/tmp/t79/'

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 30000 })
  await page.waitForTimeout(2000)
  const card = page.locator('text=/kannonzaki/i').first()
  console.log('[79] 卡片命中:', await card.count())
  await card.click()
  // 51MB glb 本地加载,等网格纹理就绪
  await page.waitForTimeout(12000)
  await page.screenshot({ path: OUT + '01-default.png' })
  console.log('[79] 01-default done')

  // 世界轴 gizmo(红=Y 竖直)做朝向物证
  const btn = page.locator('button', { hasText: '世界轴' }).first()
  if (await btn.count()) { await btn.click(); await page.waitForTimeout(1200) }
  console.log('[79] gizmo 文案:', await btn.textContent().catch(() => '?'))
  await page.screenshot({ path: OUT + '02-gizmo.png' })

  // 近景:滚轮放大 + 拖拽压低视角(墙根/贴地核验)
  const canvas = page.locator('canvas').first()
  await canvas.hover()
  for (let i = 0; i < 8; i++) { await page.mouse.wheel(0, -240); await page.waitForTimeout(150) }
  // 拖拽:绕到侧下方(向下拖=相机降低)
  await page.mouse.down()
  await page.mouse.move(800, 500, { steps: 12 })
  await page.mouse.move(700, 620, { steps: 12 })
  await page.mouse.up()
  await page.waitForTimeout(1200)
  await page.screenshot({ path: OUT + '03-closeup-low.png' })
  for (let i = 0; i < 4; i++) { await page.mouse.wheel(0, -260); await page.waitForTimeout(150) }
  await page.waitForTimeout(800)
  await page.screenshot({ path: OUT + '04-closeup-closer.png' })
  console.log('[79] 近景/低角 done')

  // 4k 捣档:换 public glb → 刷新 → 截图 + 资源加载耗时
  await page.evaluate(() => { localStorage.setItem('sim2real.world-gizmo', '0') })
  await browser.close()

  const pub = RP('code/platform/frontend/public/assets/replica/kannonzaki.glb')
  const v4 = RP('assets/scenes/kannonzaki/visual_4k.glb')
  const v1 = RP('assets/scenes/kannonzaki/visual.glb')
  fs.copyFileSync(pub, pub + '.1k-bak')
  fs.copyFileSync(v4, pub)
  console.log('[79] public 已换 4k:', fs.statSync(pub).size, 'B')

  const b2 = await chromium.launch({ channel: 'msedge', headless: true })
  const p2 = await b2.newPage({ viewport: { width: 1600, height: 900 } })
  // glb 响应无 Cache-Control(票73④),同 URL 会 304 吃旧缓存——4k 段禁缓存确保真加载
  const cdp = await b2.newCDPSession(p2)
  await cdp.send('Network.setCacheDisabled', { cacheDisabled: true })
  const t0 = Date.now()
  await p2.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 60000 })
  await p2.waitForTimeout(1500)
  await p2.locator('text=/kannonzaki/i').first().click()
  await p2.waitForTimeout(18000)
  const loadMs = Date.now() - t0
  const res = await p2.evaluate(() => {
    const e = performance.getEntriesByType('resource').filter(r => r.name.includes('kannonzaki'))
    return e.map(r => ({ url: r.name.split('/').pop(), ms: Math.round(r.duration), bytes: r.transferSize }))
  })
  console.log('[79] 4k 加载:', JSON.stringify(res), '墙钟', loadMs, 'ms')
  await p2.screenshot({ path: OUT + '05-4k-default.png' })
  const c2 = p2.locator('canvas').first()
  await c2.hover()
  for (let i = 0; i < 10; i++) { await p2.mouse.wheel(0, -240); await p2.waitForTimeout(150) }
  await p2.waitForTimeout(1000)
  await p2.screenshot({ path: OUT + '06-4k-closeup.png' })

  // 恢复 1k 正档
  await b2.close()
  fs.copyFileSync(v1, pub)
  const ok = fs.readFileSync(pub).equals(fs.readFileSync(v1))
  fs.unlinkSync(pub + '.1k-bak')
  console.log('[79] 已恢复 1k 正档,字节一致:', ok, fs.statSync(pub).size, 'B')
})().catch((e) => { console.error('[79] FAIL', e); process.exit(1) })

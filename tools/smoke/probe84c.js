// 票84 逐节点 fly-to 对质:5 节点各飞一轮截图 + 双击前后靶心对照
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t84/'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 90000 })
  await page.waitForTimeout(1500)
  await page.locator('text=/kannonzaki/i').first().click()
  await page.waitForTimeout(20000)
  const names = ['砖隧道入口', '隧道内部', '砖隧道出口', '炮台遗迹', '遗址全景']
  for (let i = 0; i < names.length; i++) {
    await page.locator('.vp-list button', { hasText: names[i] }).first().click()
    await page.waitForTimeout(1600)
    await page.screenshot({ path: OUT + `1${i}-fly-${i + 1}.png` })
  }
  // 双击聚焦:先飞到隧道内部,再对标记附近(画布中部)双击,前后对照
  await page.locator('.vp-list button', { hasText: '隧道内部' }).first().click()
  await page.waitForTimeout(1600)
  const canvas = page.locator('canvas').first()
  const box = await canvas.boundingBox()
  const cx = box.x + box.width * 0.5, cy = box.y + box.height * 0.5
  await canvas.dblclick({ position: { x: box.width * 0.5, y: box.height * 0.5 } })
  await page.waitForTimeout(900)
  await page.screenshot({ path: OUT + '20-dblclick-center.png' })
  // 双击后拖拽轨道:聚焦点应留在画面中心附近(target 已移到命中点)
  await page.mouse.move(cx, cy)
  await page.mouse.down()
  await page.mouse.move(cx + 180, cy - 60, { steps: 10 })
  await page.mouse.up()
  await page.waitForTimeout(800)
  await page.screenshot({ path: OUT + '21-dblclick-orbit.png' })
  await browser.close()
  console.log('[84c] done')
})().catch((e) => { console.error('[84c] FAIL', e); process.exit(1) })

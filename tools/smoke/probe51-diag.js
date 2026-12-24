const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 诊断:web 端 Mill19 可见性取证——场景库卡片 + 监控页场景下拉选项 + 场景库点卡片预览截图 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/tmp/mill19-judge/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  await page.goto('http://localhost:5173/scenes', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(5000)
  await page.waitForSelector('.scene-card', { timeout: 15000 }).catch(() => {})
  const cards = await page.evaluate(() => [...document.querySelectorAll('.scene-card')].map((c) => c.textContent.slice(0, 60)))
  console.log('场景库卡片:', JSON.stringify(cards, null, 1))
  await page.screenshot({ path: OUT + 'diag-scenes.png' })
  // 点 mill19 卡片预览
  await page.evaluate(() => {
    const cards = [...document.querySelectorAll('.scene-card')]
    cards.find((c) => c.textContent.includes('mill19'))?.click()
  })
  await page.waitForTimeout(12000)
  await page.screenshot({ path: OUT + 'diag-scenes-preview.png' })
  // 监控页场景下拉
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(6000)
  const opts = await page.evaluate(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('电力走廊')))
    return sel ? [...sel.options].map((o) => o.value + '|' + o.textContent) : ['NO-SELECT']
  })
  console.log('监控场景下拉:', JSON.stringify(opts))
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

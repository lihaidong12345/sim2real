const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49:训练位姿截图(poc13 过滤版) */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
  await page.goto('http://127.0.0.1:8423/poc17.html', { waitUntil: 'domcontentloaded' })
  for (let i = 0; i < 90; i++) {
    const ph = await page.evaluate(() => window.__poc ? window.__poc.phase : null)
    if (ph === 'rendered' || ph === 'error') break
    await page.waitForTimeout(2000)
  }
  const grid = [[0], [2], [5], [7]]
  for (let i = 0; i < grid.length; i++) {
    await page.evaluate((i) => window.__setTrainingCam(i), grid[i][0])
    await page.waitForTimeout(3000)
    await page.evaluate(() => { window.__poc.viewer.stop(); window.__poc.viewer.render() })
    await page.screenshot({ path: OUT + `wall-${String(grid[i]).padStart(2, '0')}.png`, timeout: 60000 })
    await page.evaluate(() => window.__poc.viewer.start())
    console.log('shot pose', grid[i])
  }
  await browser.close()
})().catch(e => { console.error('CRASH', String(e).slice(0, 300)); process.exit(1) })

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 机位网格扫描:headed 下逐机位截图 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({
    headless: false,
    executablePath: EXE,
    args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows', '--window-position=40,40'],
  })
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
  await page.goto('http://127.0.0.1:8423/poc13.html', { waitUntil: 'domcontentloaded' })
  for (let i = 0; i < 60; i++) {
    const p = await page.evaluate(() => window.__poc ? window.__poc.phase : null)
    if (p === 'rendered' || p === 'error') break
    await page.waitForTimeout(2000)
  }
  const shots = [0, 1, 2, 3, 4, 5, 6, 7]
  for (let i = 0; i < shots.length; i++) {
    const poseIdx = shots[i]
    const p2 = await browser.newPage({ viewport: { width: 1280, height: 800 } })
    await p2.goto('http://127.0.0.1:8423/poc13.html', { waitUntil: 'domcontentloaded' })
    for (let k = 0; k < 60; k++) {
      const ph = await p2.evaluate(() => window.__poc ? window.__poc.phase : null)
      if (ph === 'rendered' || ph === 'error') break
      await p2.waitForTimeout(2000)
    }
    await p2.evaluate((i) => window.__setTrainingCam(i), poseIdx)
    await p2.waitForTimeout(2500)
    await p2.screenshot({ path: OUT + `pose-${String(poseIdx).padStart(2, '0')}.png` })
    console.log('shot pose', poseIdx)
    await p2.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

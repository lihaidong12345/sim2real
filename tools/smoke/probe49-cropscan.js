const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 crop 资产 orbit 扫描:poc18-crop.html 逐机位截图 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
const SHOTS = [
  [0, 10, 2.6], [60, 10, 2.6], [120, 10, 2.6], [180, 10, 2.6], [240, 10, 2.6], [300, 10, 2.6],
  [30, 25, 3.2], [210, 5, 2.2],
]
;(async () => {
  const browser = await chromium.launch({
    headless: false,
    executablePath: EXE,
    args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows', '--window-position=40,40'],
  })
  for (let i = 0; i < SHOTS.length; i++) {
    const [az, el, dist] = SHOTS[i]
    const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
    page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
    await page.goto('http://127.0.0.1:8423/poc18-crop.html', { waitUntil: 'domcontentloaded' })
    let phase = null
    for (let k = 0; k < 45; k++) {
      phase = await page.evaluate(() => window.__poc ? window.__poc.phase : null)
      if (phase === 'rendered' || phase === 'error') break
      await page.waitForTimeout(2000)
    }
    if (phase !== 'rendered') { console.log('shot', i, 'PHASE=' + phase, await page.evaluate(() => window.__poc && window.__poc.err)); await page.close(); continue }
    await page.evaluate(([az, el, dist]) => window.__setCam(az, el, dist), [az, el, dist])
    await page.waitForTimeout(2500)
    const name = `crop-az${az}-el${el}-d${dist}.png`
    await page.screenshot({ path: OUT + name })
    const n = await page.evaluate(() => window.__poc.splatCount)
    console.log('shot', i, name, 'splats=' + n)
    await page.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

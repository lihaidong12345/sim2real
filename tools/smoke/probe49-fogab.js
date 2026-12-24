const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 条1a BOX放宽 A/B:对当前 south-crop.ksplat 跑指定机位集。
   用法: node probe49-fogab.js <前缀> "az,el,d;az,el,d;..." */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
const PREFIX = process.argv[2] || 'fogab'
const SHOTS = (process.argv[3] || '0,10,2.6;210,5,2.2').split(';').map((s) => s.split(',').map(Number))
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
    if (phase !== 'rendered') { console.log('shot', i, 'PHASE=' + phase); await page.close(); continue }
    await page.evaluate(([az, el, dist]) => window.__setCam(az, el, dist), [az, el, dist])
    await page.waitForTimeout(2500)
    const name = `${PREFIX}-az${az}-el${el}-d${dist}.png`
    await page.screenshot({ path: OUT + name })
    console.log('shot', i, name, 'splats=' + (await page.evaluate(() => window.__poc.splatCount)))
    await page.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

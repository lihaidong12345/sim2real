const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 验收修复扫描:屋顶区(高仰角+顶视)+底部(负仰角)双判据 orbit 扫描。
   用法: node probe49-roofscan.js <前缀>   截图落 evidence/t48-3dgs-pilot/<前缀>-az{az}-el{el}-d{dist}.png */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
const PREFIX = process.argv[2] || 'roof'
// 顶视/高仰角看屋顶区 junk;负仰角看底部悬浮;eye-level 保 facade 不回退
const SHOTS = [
  [0, 10, 2.6], [210, 5, 2.2],            // eye-level 基准(facade 完好性)
  [0, 25, 3.2], [120, 25, 3.2], [210, 30, 3.2], [300, 25, 3.2],  // 斜上视屋顶边缘
  [0, 45, 3.0], [90, 45, 3.0],            // 陡俯视屋顶区
  [0, -12, 2.6], [180, -12, 2.6],         // 仰视底部(项7)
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
    const name = `${PREFIX}-az${az}-el${el}-d${dist}.png`
    await page.screenshot({ path: OUT + name })
    const n = await page.evaluate(() => window.__poc.splatCount)
    console.log('shot', i, name, 'splats=' + n)
    await page.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

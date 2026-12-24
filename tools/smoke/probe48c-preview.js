const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票48:场景库预览默认角度 canvas 截图(南楼 mesh 平台呈现) */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: EXE })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  await page.goto('http://localhost:5173/scenes', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(3000)
  await page.evaluate(() => {
    const cards = [...document.querySelectorAll('.scene-card')]
    cards.find((c) => c.textContent.includes('south_building_recon')).click()
  })
  await page.waitForTimeout(12000)
  const box = await page.evaluate(() => {
    const cs = [...document.querySelectorAll('canvas')]
    let best = null, area = 0
    for (const c of cs) { const a = c.clientWidth * c.clientHeight; if (a > area) { area = a; best = c } }
    const r = best.getBoundingClientRect()
    return { x: r.x, y: r.y, width: r.width, height: r.height }
  })
  await page.screenshot({ path: RP('.scratch/evidence/t48-3dgs-pilot/mesh/mesh-preview-default.png'), clip: box })
  console.log('DONE')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

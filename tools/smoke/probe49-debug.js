const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49:抓 poc11 页内错误详情 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 400)))
  page.on('console', (m) => console.log('[console]', m.type(), m.text().slice(0, 250)))
  await page.goto('http://127.0.0.1:8423/poc13.html', { waitUntil: 'domcontentloaded' })
  for (let i = 0; i < 15; i++) {
    const poc = await page.evaluate(() => { const p = window.__poc; return p ? { phase: p.phase, err: p.err ? String(p.err).slice(0, 250) : null, splatCount: p.splatCount } : null })
    console.log('poll', JSON.stringify(poc))
    if (poc && (poc.phase === 'rendered' || poc.phase === 'error')) break
    await page.waitForTimeout(1500)
  }
  await page.screenshot({ path: RP('.scratch/evidence/t48-3dgs-pilot/syn-debug.png') })
  await browser.close()
})().catch(e => { console.error('CRASH', String(e).slice(0, 400)); process.exit(1) })

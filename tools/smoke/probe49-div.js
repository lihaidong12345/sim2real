/* 票49 探针:最小 DropInViewer 页面复现 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: EXE, args: ['--use-angle=d3d11'] })
  const page = await browser.newPage({ viewport: { width: 1000, height: 700 } })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e.stack || e).slice(0, 500)))
  await page.goto('http://localhost:5173/probe49-div.html', { waitUntil: 'domcontentloaded' })
  for (let i = 0; i < 20; i++) {
    const t = await page.evaluate(() => document.getElementById('st').textContent)
    if (t.includes('LOADED OK') || t.includes('LOAD-ERR')) { console.log(t.trim()); break }
    await page.waitForTimeout(1000)
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

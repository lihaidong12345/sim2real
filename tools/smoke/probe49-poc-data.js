/* 票49 黑帧诊断数据探针:playwright 读 window.__poc 数据态(canvas 黑帧不影响 JS 求值)。
 * 用法: node probe49-poc-data.js <url1> <url2> ... */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const urls = process.argv.slice(2)
  const browser = await chromium.launch({
    headless: (process.env.POC_HEADLESS ?? '1') === '1',
    executablePath: EXE,
    args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows'],
  })
  for (const url of urls) {
    const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
    page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
    await page.goto(url, { waitUntil: 'domcontentloaded' })
    let poc = null
    for (let i = 0; i < 90; i++) {
      poc = await page.evaluate(() => {
        const p = window.__poc ?? null
        if (!p) return null
        return { ...p, viewer: undefined }
      })
      if (poc && (poc.phase === 'rendered' || poc.phase === 'error')) break
      await page.waitForTimeout(2000)
    }
    console.log('=== ' + url)
    console.log(JSON.stringify(poc, null, 1))
    await page.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

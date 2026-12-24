/* 票49 探针:/scenes 南楼预览 splat 失败复现 + fetch/xhr 插桩 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: EXE, args: ['--use-angle=d3d11'] })
  const page = await browser.newPage({ viewport: { width: 1440, height: 900 } })
  await page.addInitScript(() => {
    const orig = window.fetch
    window.fetch = async function (...args) {
      const url = String(args[0])
      const res = await orig.apply(this, args)
      if (url.includes('.ksplat') || url.includes('.glb')) {
        const cl = res.headers.get('content-length')
        console.log('[fetch]', url.slice(0, 90), 'status=' + res.status, 'cl=' + cl, 'type=' + res.headers.get('content-type'))
      }
      return res
    }
    const XHR = window.XMLHttpRequest
    window.XMLHttpRequest = function () {
      const xhr = new XHR()
      const open = xhr.open.bind(xhr)
      xhr.open = function (method, url, ...rest) {
        if (String(url).includes('.ksplat')) console.log('[xhr.open]', String(url).slice(0, 90), method)
        return open(method, url, ...rest)
      }
      return xhr
    }
  })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e.stack || e).slice(0, 900)))
  page.on('console', (m) => {
    if (m.text().includes('[fetch]') || m.text().includes('[xhr')) console.log('[page]', m.text())
  })
  await page.goto('http://localhost:5173/scenes', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2500)
  await page.locator(':text("south_building_recon")').first().click()
  await page.waitForTimeout(10000)
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

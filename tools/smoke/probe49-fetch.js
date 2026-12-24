/* 票49 探针:页面内 fetch ksplat 验证字节完整性 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: EXE })
  const page = await browser.newPage()
  await page.goto('http://localhost:5173/', { waitUntil: 'domcontentloaded' })
  const r = await page.evaluate(async () => {
    const res = await fetch('/assets/replica/south_building_recon.ksplat')
    const buf = await res.arrayBuffer()
    return { status: res.status, len: buf.byteLength, cl: res.headers.get('content-length'), first16: [...new Uint8Array(buf.slice(0, 16))] }
  })
  console.log(JSON.stringify(r))
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

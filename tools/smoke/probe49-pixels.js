const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 像素级探针(headed):渲染后同步 toDataURL 统计非黑像素,绕开 headless 与 preserveDrawingBuffer 陷阱 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const urls = process.argv.slice(2)
  const browser = await chromium.launch({
    headless: (process.env.POC_HEADLESS ?? '0') === '1',
    executablePath: EXE,
    args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows', '--window-position=40,40'],
  })
  for (const url of urls) {
    const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
    page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
    await page.goto(url, { waitUntil: 'domcontentloaded' })
    let poc = null
    for (let i = 0; i < 90; i++) {
      poc = await page.evaluate(() => { const p = window.__poc ?? null; return p ? { ...p, viewer: undefined } : null })
      if (poc && (poc.phase === 'rendered' || poc.phase === 'error')) break
      await page.waitForTimeout(2000)
    }
    let info = null
    for (let i = 0; i < 60; i++) {
      info = await page.evaluate(() => {
        const v = window.__poc.viewer
        if (!v || !v.renderer) return null
        const m = v.renderer.info.render
        return { calls: m.calls, triangles: m.triangles, cam: v.camera ? [v.camera.position.x.toFixed(2), v.camera.position.y.toFixed(2), v.camera.position.z.toFixed(2)] : null }
      })
      if (info && info.calls > 0) break
      await page.waitForTimeout(1000)
    }
    console.log('render-info:', JSON.stringify(info))
    const px = await page.evaluate(() => {
      const v = window.__poc.viewer
      if (!v) return null
      v.render()
      const c = v.renderer.domElement
      const url = c.toDataURL('image/png')
      const img = new Image()
      return new Promise((resolve) => {
        img.onload = () => {
          const cv = document.createElement('canvas'); cv.width = img.width; cv.height = img.height
          const ctx = cv.getContext('2d'); ctx.drawImage(img, 0, 0)
          const d = ctx.getImageData(0, 0, cv.width, cv.height).data
          let nonBlack = 0
          for (let i = 0; i < d.length; i += 40) { if (d[i] > 8 || d[i + 1] > 8 || d[i + 2] > 8) nonBlack++ }
          resolve({ w: img.width, h: img.height, sampled: Math.floor(d.length / 40), nonBlack })
        }
        img.onerror = () => resolve({ err: 'img load fail', len: url.length })
        img.src = url
      })
    })
    console.log('=== ' + url)
    console.log('data:', JSON.stringify(poc))
    console.log('pixels:', JSON.stringify(px))
    await page.screenshot({ path: RP('.scratch/evidence/t48-3dgs-pilot/probe49-') + (url.includes('poc6') ? 'poc6' : 'poc7') + '-shot.png' })
    await page.close()
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

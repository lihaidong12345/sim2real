const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 矩阵对质:读 __splatDebug 四矩阵 + 回读实际 matrixWorld,页内重投影画线框定位错因。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(4000)
  await page.selectOption('select.form-input[style*="220px"]', 'south_building_recon')
  await page.waitForTimeout(7000)
  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  if (!(await btn.count())) { console.log('NO TOGGLE'); await browser.close(); return }
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(2500)
  const dump = await page.evaluate(() => {
    const d = window.__splatDebug
    if (!d) return { missing: true }
    const viewer = d.viewer
    const cam = window.__platDebug.view.camera.value
    return {
      full: d.full.map((n) => +n.toFixed(3)),
      viewerMatrix: viewer.matrix.elements.map((n) => +n.toFixed(3)),
      viewerMatrixWorld: viewer.matrixWorld.elements.map((n) => +n.toFixed(3)),
      viewerParentIsScene: !!viewer.parent,
      modelMatrixWorld: d.modelMatrixWorld.map((n) => +n.toFixed(3)),
      camPos: cam.position.toArray().map((n) => +n.toFixed(2)),
    }
  })
  console.log(JSON.stringify(dump, null, 1))
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

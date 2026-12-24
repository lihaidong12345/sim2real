const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 平台内屋顶区终验:toggle splat -> 45° 高角机位截图(应见干净平顶,无碎片/阴影 mush)。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  const errs = []
  page.on('pageerror', (e) => errs.push(String(e).slice(0, 120)))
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
  // 45° 高角机位:俯视屋顶区(dist≈52m, el≈45°, 方位=预设正立面方向)
  await page.evaluate(() => {
    const v = window.__platDebug.view
    v.controls.value.target.set(0, 12.4, 0)
    v.camera.value.position.set(-36, 48.5, -10)
    v.controls.value.update()
  })
  await page.waitForTimeout(2000)
  await page.screenshot({ path: OUT + 'plat-splat-roofcheck.png' })
  const n = await page.evaluate(() => {
    const v = window.__platDebug.view
    return { tgt: v.controls.value.target.toArray().map((x) => +x.toFixed(1)) }
  })
  console.log('roofcheck done', JSON.stringify(n), 'pageerrors:', errs.length ? errs : 'none')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 终审实验:仰角=0° 正对西立面的水平相机。站立建筑的窗排线在此视角必然严格水平。
   mesh/splat 各一帧 + 记录相机位。 */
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
  // 水平相机正对西立面:el=0°,dist=60m(中转站:先 orbit target 楼心)
  const setLevelFacade = () => page.evaluate(() => {
    const v = window.__platDebug.view
    v.controls.value.target.set(0, 12.4, 0)
    v.camera.value.position.set(-58.1, 12.4, -14.8)
    v.controls.value.update()
  })
  await setLevelFacade()
  await page.waitForTimeout(1500)
  await page.screenshot({ path: OUT + 'levelfacade-mesh.png' })
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(2500)
  await setLevelFacade()
  await page.waitForTimeout(1500)
  await page.screenshot({ path: OUT + 'levelfacade-splat.png' })
  console.log('done')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

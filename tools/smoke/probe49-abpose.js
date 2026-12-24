const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 A1:same-pose A/B 配准验证——同一相机位下 splat/mesh 各截一帧(叠加对比=配准实锤,回应"建筑竖着")。
   路径:选场景(splat 预设落位)→截 splat 帧→切回 mesh(相机不动,切回不打扰)→截 mesh 帧。 */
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
  await page.waitForTimeout(6000)
  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  if (!(await btn.count())) { console.log('NO TOGGLE'); await browser.close(); return }
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(3000)
  // 帧一:splat 就绪态(相机=splat 楼心预设)
  await page.screenshot({ path: OUT + 'ab-splat-pose.png' })
  // 帧二:切回 mesh,相机不被打扰(同位)
  await btn.click()
  await page.waitForTimeout(2500)
  await page.screenshot({ path: OUT + 'ab-mesh-pose.png' })
  // 记录相机位(证明同位)
  const cam = await page.evaluate(() => {
    const v = window.__platDebug && window.__platDebug.view
    if (!v) return null
    return {
      pos: v.camera.value.position.toArray().map((n) => +n.toFixed(2)),
      tgt: v.controls.value.target.toArray().map((n) => +n.toFixed(2)),
    }
  })
  console.log('camera:', JSON.stringify(cam))
  console.log('pageerrors:', errs.length ? errs : 'none')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

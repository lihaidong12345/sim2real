const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 探针:监控视图 south 任务 -> 呈现切换 -> mesh/splat A/B 截图 */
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
  // 场景过滤 -> south_building_recon(自动选最新 done 任务并装载场景)
  await page.selectOption('select.form-input[style*="220px"]', 'south_building_recon')
  await page.waitForTimeout(6000)
  // 等呈现按钮出现且非 disabled
  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  console.log('toggle visible:', await btn.count())
  if (!(await btn.count())) { console.log('NO TOGGLE'); await browser.close(); return }
  await page.screenshot({ path: OUT + 'plat-mesh.png' })
  await btn.click()
  // 等 splat 模式生效(加载中 -> splat)
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(3000)
  await page.screenshot({ path: OUT + 'plat-splat.png' })
  console.log('label now:', (await btn.textContent()).trim())
  console.log('pageerrors:', errs.length ? errs : 'none')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

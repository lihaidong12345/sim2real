const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 条1a 验收:平台(5173)底部悬空视角三连——用户标注同类高位斜视 + 平视 + 底角近景。
   用法: node probe49-gapcheck.js → evidence/t48-3dgs-pilot/gap-<名>.png */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
// [名, 相机 xyz, 目标 xyz]
const SHOTS = [
  ['elev', -53.6, 45.0, -52.5, 0, 10.0, 0],
  ['level', -38.2, 12.4, -64.5, 0, 12.4, 0],
  ['base', -30.0, 4.0, -35.0, 0, 8.0, 0],
]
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
  await page.waitForTimeout(3000)
  const box = await page.evaluate(() => {
    let best = null
    for (const c of document.querySelectorAll('canvas')) {
      const r = c.getBoundingClientRect()
      if (!best || r.width * r.height > best.w * best.h) best = { x: r.x, y: r.y, width: r.width, height: r.height, w: r.width, h: r.height }
    }
    return best
  })
  for (const [name, px, py, pz, tx, ty, tz] of SHOTS) {
    const st = await page.evaluate(([px, py, pz, tx, ty, tz]) => {
      const v = window.__platDebug.view
      v.controls.value.target.set(tx, ty, tz)
      v.camera.value.position.set(px, py, pz)
      v.controls.value.update()
      return v.camera.value.position.toArray().map((n) => +n.toFixed(1))
    }, [px, py, pz, tx, ty, tz])
    await page.waitForTimeout(1500)
    await page.screenshot({ path: OUT + `gap-${name}.png`, clip: box })
    console.log(name, JSON.stringify(st))
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 条1b 终审:同机位 mesh vs splat A/B(仰拍位姿,复现用户"俯视/自由视角"倾斜观感)。
   mesh=地面真值:同位姿下 splat 倾角≈mesh → 透视几何,无缺陷;|splat|≫|mesh| → 真残差,修 LIB_DATA_COMP。
   用法: node probe49-tiltab.js → evidence/t48-3dgs-pilot/tiltab-{splat,mesh}.png */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
// 低机位仰拍:相机高 3m,目标楼心偏上 → 复现用户"楼顶前倾"构图;另加一档更高仰角
const POSES = [
  ['A', -60.0, 3.0, -15.3, 0, 13.5, 0],
  ['B', -47.0, 2.5, -12.0, 0, 14.5, 0],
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
  const setPose = ([tag, px, py, pz, tx, ty, tz]) => page.evaluate(([px, py, pz, tx, ty, tz]) => {
    const v = window.__platDebug.view
    v.controls.value.target.set(tx, ty, tz)
    v.camera.value.position.set(px, py, pz)
    v.controls.value.update()
  }, [px, py, pz, tx, ty, tz])
  for (const [tag] of POSES) {
    await setPose(POSES.find((p) => p[0] === tag))
    await page.waitForTimeout(1500)
    await page.screenshot({ path: OUT + `tiltab-${tag}-splat.png`, clip: box })
    console.log(`pose ${tag} splat done`)
  }
  // 切回 mesh(再点一次 toggle),同位姿复拍
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('mesh') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(3000)
  for (const [tag] of POSES) {
    await setPose(POSES.find((p) => p[0] === tag))
    await page.waitForTimeout(1500)
    await page.screenshot({ path: OUT + `tiltab-${tag}-mesh.png`, clip: box })
    console.log(`pose ${tag} mesh done`)
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 条1b 残余倾斜测量:水平相机(el=0, roll=0)4 方位截帧。
   原理:针孔相机无俯仰时世界竖直线投影必严格竖直——屏面倾角≠0 即模型真倾斜。
   方位:正西(levelfacade 同位)/正南/正东/西南对角;同号同值=真倾斜,随方位变号=透视/轴残差。
   用法: node probe49-tiltmeasure.js  → evidence/t48-3dgs-pilot/tilt-<方位>.png */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
// [名字, x, z, R]——target 恒 (0,12.4,0),相机高 12.4(el=0)
const SHOTS = [
  ['W', -58.1, -14.8, 60],
  ['S', 14.8, -58.1, 60],
  ['E', 58.1, 14.8, 60],
  ['SWD', -38.2, -64.5, 75],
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
  // 3D 主视图 = 面积最大的 canvas(页面还有 FPV/minimap 小 canvas,canvas.first() 是小地图的坑)
  const box = await page.evaluate(() => {
    let best = null
    for (const c of document.querySelectorAll('canvas')) {
      const r = c.getBoundingClientRect()
      if (!best || r.width * r.height > best.w * best.h) best = { x: r.x, y: r.y, width: r.width, height: r.height, w: r.width, h: r.height }
    }
    return best
  })
  console.log('canvas box =', JSON.stringify(box))
  for (const [name, x, z, r] of SHOTS) {
    const st = await page.evaluate(([x, z]) => {
      const v = window.__platDebug.view
      v.controls.value.target.set(0, 12.4, 0)
      v.camera.value.position.set(x, 12.4, z)
      v.controls.value.update()
      const c = v.camera.value
      return {
        up: c.up.toArray().map((n) => +n.toFixed(3)),
        pos: c.position.toArray().map((n) => +n.toFixed(1)),
        tgt: v.controls.value.target.toArray().map((n) => +n.toFixed(1)),
      }
    }, [x, z])
    await page.waitForTimeout(1500)
    await page.screenshot({ path: OUT + `tilt-${name}.png`, clip: box })
    console.log(name, JSON.stringify(st))
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 Q 搜索:库内部隐式坐标变换 P 的经验搜索。
   viewer.matrix = full · Q 逐候选截图,Q ∈ {I, RotX±90, RotY±90, RotZ±90, RotX180},
   哪个候选把楼立起(底贴台座、檐口水平)即为 -P。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
const QS = {
  I: [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1],
  RotX90: [1,0,0,0, 0,0,1,0, 0,-1,0,0, 0,0,0,1],
  RotXm90: [1,0,0,0, 0,0,-1,0, 0,1,0,0, 0,0,0,1],
  RotY90: [0,0,-1,0, 0,1,0,0, 1,0,0,0, 0,0,0,1],
  RotYm90: [0,0,1,0, 0,1,0,0, -1,0,0,0, 0,0,0,1],
  RotZ90: [0,-1,0,0, 1,0,0,0, 0,0,1,0, 0,0,0,1],
  RotZm90: [0,1,0,0, -1,0,0,0, 0,0,1,0, 0,0,0,1],
  RotX180: [1,0,0,0, 0,-1,0,0, 0,0,-1,0, 0,0,0,1],
}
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
  // 相机:el 8° 斜视,距离 60m
  await page.evaluate(() => {
    const v = window.__platDebug.view
    v.controls.value.target.set(0, 12.4, 0)
    v.camera.value.position.set(-58, 21, -15)
    v.controls.value.update()
  })
  for (const [name, q] of Object.entries(QS)) {
    await page.evaluate(([name, q]) => {
      const d = window.__splatDebug
      if (!d) { console.log('no __splatDebug'); return }
      const M4 = d.viewer.matrix.constructor
      const m = new M4().fromArray(d.full)
      m.multiply(new M4().fromArray(q)) // full · Q
      d.viewer.matrix.copy(m)
      d.viewer.matrixWorld.copy(m)
    }, [name, q])
    await page.waitForTimeout(1200)
    await page.screenshot({ path: OUT + `q-${name}.png` })
    console.log('shot', name)
  }
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

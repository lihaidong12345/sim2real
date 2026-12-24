const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票51 执行单7 验收探针:mill19_building 纯 splat 场景三联动取证。
   1) 场景装载 + 呈现切 splat(crossOriginIsolated/splatReady 断言);
   2) 水平相机终审(el=0° 正对主立面,长立面檐口线/地坪线必水平,竖棱必竖直);
   3) orbit 扫描(4 方位 × el12° + 俯视)查雾/碎片/悬空。
   产物 .scratch/tmp/mill19-judge/*.png + 终端断言行。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/tmp/mill19-judge/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(4000)
  await page.selectOption('select.form-input[style*="220px"]', 'mill19_building')
  await page.waitForTimeout(8000)
  const iso = await page.evaluate(() => window.crossOriginIsolated)
  console.log('crossOriginIsolated =', iso, iso ? 'PASS' : 'FAIL(排序 worker 会死)')
  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  if (!(await btn.count())) { console.log('NO TOGGLE:呈现按钮未出现(mesh 门卫仍挡纯 splat 场景?)'); await browser.close(); return }
  // 票51:meshless 场景就绪后自动进 splat;仅当仍是 mesh 才点
  const label0 = await btn.textContent()
  if (label0.includes('呈现：mesh')) await btn.click()
  let ready = false
  for (let i = 0; i < 30; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) { ready = true; break }
    await page.waitForTimeout(1000)
  }
  console.log('splat ready =', ready, ready ? 'PASS' : 'FAIL')
  await page.waitForTimeout(4000)
  // 首帧取景(splatViewPreset 楼心预设)
  await page.screenshot({ path: OUT + 'mill19-preset.png' })
  // 水平相机终审:target 楼心(0,12,0),机位于 -across 侧水平望向长立面
  const setLevel = () => page.evaluate(() => {
    const v = window.__platDebug.view
    v.controls.value.target.set(0, 12, 0)
    v.camera.value.position.set(0, 12, -640)
    v.controls.value.update()
  })
  await setLevel()
  await page.waitForTimeout(1800)
  await page.screenshot({ path: OUT + 'mill19-levelfacade.png' })
  // orbit 扫描:4 方位 × el12°,dist 900;俯视 el55°
  const orbits = [
    ['az0', 0, 12], ['az90', 90, 12], ['az180', 180, 12], ['az270', 270, 12], ['top', 0, 55],
  ]
  for (const [name, az, el] of orbits) {
    await page.evaluate(([az, el]) => {
      const v = window.__platDebug.view
      const a = (az * Math.PI) / 180, e = (el * Math.PI) / 180, d = 900
      v.controls.value.target.set(0, 12, 0)
      v.camera.value.position.set(Math.sin(a) * Math.cos(e) * d, 12 + Math.sin(e) * d, -Math.cos(a) * Math.cos(e) * d)
      v.controls.value.update()
    }, [az, el])
    await page.waitForTimeout(1500)
    await page.screenshot({ path: `${OUT}mill19-orbit-${name}.png` })
  }
  const dbg = await page.evaluate(() => {
    const d = window.__splatDebug
    return d ? { full: d.full.slice(0, 16) } : null
  })
  console.log('splatDebug full =', dbg ? JSON.stringify(dbg.full.map((x) => +x.toFixed(3))) : 'null(dev hook 未挂)')
  console.log('done')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

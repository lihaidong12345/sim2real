const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 A2 验收:完整用户序列探针(教训:不能只"toggle 后立即截",必须经过其它流程再验)。
   序列:选任务→等回放 tick→toggle splat→等 8s(回放运行中)→截帧1
        →模拟拖转→截帧2→再等 5s→截帧3(相机不得漂移/拽回)
        →切到其它场景→切回 south→等装载→截帧4(场景重应用后仍须 splat 楼心取景)。
   断言:各时刻 orbit target.y(楼心高≈12.4m);mesh 预设 target.y≈1(陡俯视)=FAIL。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  const errs = []
  page.on('pageerror', (e) => errs.push(String(e).slice(0, 160)))
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(4000)
  await page.selectOption('select.form-input[style*="220px"]', 'south_building_recon')
  await page.waitForTimeout(7000) // 选任务+场景装载+回放 attach+若干 tick

  const camState = () => page.evaluate(() => {
    const v = window.__platDebug && window.__platDebug.view
    if (!v) return null
    return { tgtY: +v.controls.value.target.y.toFixed(2), pos: v.camera.value.position.toArray().map((n) => +n.toFixed(1)) }
  })
  console.log('[0] before toggle cam =', JSON.stringify(await camState()))

  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  if (!(await btn.count())) { console.log('NO TOGGLE'); await browser.close(); return }
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(8000) // 回放继续 tick——覆盖预设的流程在这里发生
  console.log('[1] 8s after toggle cam =', JSON.stringify(await camState()), 'label =', (await btn.textContent()).trim())
  await page.screenshot({ path: OUT + 'seq1-splat-settled.png' })

  // 模拟用户拖转(orbit)
  const box = await page.locator('canvas').first().boundingBox()
  const cx = box.x + box.width / 2, cy = box.y + box.height / 2
  await page.mouse.move(cx, cy)
  await page.mouse.down()
  for (let i = 1; i <= 10; i++) await page.mouse.move(cx + i * 18, cy - i * 3, { steps: 2 })
  await page.mouse.up()
  await page.waitForTimeout(1500)
  console.log('[2] after drag cam =', JSON.stringify(await camState()))
  await page.screenshot({ path: OUT + 'seq2-after-drag.png' })

  await page.waitForTimeout(5000) // 拖转后静置——不得被任何链路拽回
  console.log('[3] 5s idle cam =', JSON.stringify(await camState()))
  await page.screenshot({ path: OUT + 'seq3-idle.png' })

  // 场景重应用陷阱:切其它场景再切回(loadReplicaScene→switchMode('replica') 重应用链路)
  const others = await page.evaluate(() => {
    const sel = document.querySelector('select.form-input[style*="220px"]')
    return sel ? [...sel.options].map((o) => o.value).filter((v) => v && v !== 'south_building_recon') : []
  })
  let reapply = 'skipped(no other scene)'
  if (others.length) {
    await page.selectOption('select.form-input[style*="220px"]', others[0])
    await page.waitForTimeout(6000)
    await page.selectOption('select.form-input[style*="220px"]', 'south_building_recon')
    await page.waitForTimeout(9000) // 换景+splat 补载
    reapply = await camState()
  }
  console.log('[4] after scene re-apply cam =', JSON.stringify(reapply), 'label =', (await btn.textContent()).trim())
  await page.screenshot({ path: OUT + 'seq4-scene-reapply.png' })
  console.log('pageerrors:', errs.length ? errs : 'none')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

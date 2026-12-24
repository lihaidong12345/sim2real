// 票88 狗训练回放冒烟:真实 app 视图 /dog-replay(dist 构建)
// 装载零错误 + 双窗 canvas + 8 ckpt chips + 曲线三块渲染 + 播放/倍速/seek + L1/L2/L3 切换
// + 学习曲线点选切主 ckpt + 关节层级 glb 载入(12/12) + DPR1.25 画布=容器回归 + 截图
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t88/'
const URL = 'http://127.0.0.1:8421/dog-replay'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  const infos = []
  page.on('console', (m) => {
    if (m.type() === 'error') errors.push(m.text())
    if (m.type() === 'info') infos.push(m.text())
  })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))

  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p88 && window.__p88.windows().some((n) => n > 0), null, { timeout: 30000 })
  await page.waitForTimeout(2500) // glb 载入+首帧渲染
  await page.screenshot({ path: OUT + '01-default.png' })
  console.log('[88] 视图装载:', 'OK')

  const glb = infos.find((t) => t.includes('层级载入'))
  console.log('[88] 层级 glb 载入断言(12/12):', glb ?? '(无 info)', /关节 12\/12/.test(glb ?? '') ? 'OK' : 'FAIL')

  // 双窗+chips+曲线
  const dom = await page.evaluate(() => ({
    canvases: document.querySelectorAll('.stage-box canvas').length,
    chips: document.querySelectorAll('.ckpt-chips button').length,
    svgPaths: document.querySelectorAll('.curves-panel svg path').length,
    selects: document.querySelectorAll('.tp-select option').length,
  }))
  console.log('[88] 双窗/chips/曲线断言:', JSON.stringify(dom),
    dom.canvases === 2 && dom.chips === 8 && dom.svgPaths > 0 && dom.selects >= 8 ? 'OK' : 'FAIL')

  // 播放断言:帧推进
  const f0 = await page.evaluate(() => window.__p88.frame)
  await page.click('.tp-play')
  await page.waitForTimeout(1200)
  const f1 = await page.evaluate(() => window.__p88.frame)
  console.log('[88] 播放断言(帧推进):', f0, '→', f1, f1 > f0 ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '02-playing.png' })

  // 站立朝上断言(帧共轭修复回归):主窗 ckpt_4000000((success 站立跑)机体 up 的世界 y≈1
  const upY = await page.evaluate(() => window.__p88.dogDebug().upY)
  console.log('[88] 站立朝上断言(upY):', upY.toFixed(3), upY > 0.85 ? 'OK' : 'FAIL(侧躺=基座换轴回归)')

  // 关节动画断言:两帧间 FL_thigh 局部四元数必变(轴换轴/rest 预乘修复回归)
  await page.evaluate(() => { window.__p88.seek(40) })
  await page.waitForTimeout(250)
  const j1 = await page.evaluate(() => window.__p88.dogDebug().joint)
  await page.evaluate(() => { window.__p88.seek(240) })
  await page.waitForTimeout(250)
  const j2 = await page.evaluate(() => window.__p88.dogDebug().joint)
  const qd = j1 && j2 ? Math.abs(j1[0]-j2[0])+Math.abs(j1[1]-j2[1])+Math.abs(j1[2]-j2[2])+Math.abs(j1[3]-j2[3]) : -1
  console.log('[88] 关节动画断言(FL_thigh Δq):', qd.toFixed(4), qd > 1e-3 ? 'OK' : 'FAIL')

  // 倍速断言:4x 1s 增量 > 150 帧(50Hz×4)
  await page.click('.tp-speed button:has-text("4x")')
  const f2 = await page.evaluate(() => window.__p88.frame)
  await page.waitForTimeout(1000)
  const f3 = await page.evaluate(() => window.__p88.frame)
  console.log('[88] 倍速断言(4x 增量):', f3 - f2, '帧/1s', f3 - f2 > 150 ? 'OK' : 'FAIL')
  await page.click('.tp-play') // 暂停:seek/步进断言需确定性
  await page.waitForTimeout(200)
  await page.evaluate(() => { window.__p88.seek(0) })

  // seek 断言:T+6.0s
  await page.evaluate(() => { window.__p88.seek(300) })
  await page.waitForTimeout(200)
  const tl = await page.locator('.tp-time').innerText()
  console.log('[88] seek 断言:', tl, /T\+6\.0s/.test(tl) ? 'OK' : 'FAIL')

  // 三档切换断言
  for (const t of ['L1', 'L2', 'L3']) {
    await page.click(`.tier-switch button:has-text("${t}")`)
    const cur = await page.evaluate(() => window.__p88.tier)
    if (cur !== t) console.log('[88] 三档断言:', t, 'FAIL')
  }
  console.log('[88] 三档断言(L1→L2→L3):', 'OK')

  // 学习曲线点选切主 ckpt(直接调钩子等价 UI click)
  const before = await page.evaluate(() => window.__p88.mainId)
  await page.evaluate(() => window.__p88.pickLearn(0.25))
  const after = await page.evaluate(() => window.__p88.mainId)
  console.log('[88] 学习曲线点选断言:', before.split('/')[1], '→', after.split('/')[1], before !== after ? 'OK' : 'FAIL')

  // 步进断言:±1 帧
  await page.evaluate(() => { window.__p88.seek(100) })
  await page.click('button[title="单帧步进 +1"]')
  const f4 = await page.evaluate(() => window.__p88.frame)
  console.log('[88] 步进断言(100→+1):', f4, f4 === 101 ? 'OK' : 'FAIL')

  // 通用回放断言:对比窗下拉含网关任务产物(_gateway)——刀4
  const hasGateway = await page.evaluate(() =>
    Array.from(document.querySelectorAll('.tp-select option')).some((o) => o.textContent.includes('网关任务')))
  console.log('[88] 刀4 通用回放断言(_gateway 在列):', hasGateway ? 'OK' : 'FAIL(无网关任务产物)')

  console.log('[88] 控制台错误数:', errors.length, errors.slice(0, 5))

  // DPR 1.25 回归:canvas CSS = 容器(票82 教训姊妹断言)
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.goto(URL, { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => window.__p88 && window.__p88.windows().some((n) => n > 0), null, { timeout: 30000 })
  await p2.waitForTimeout(2000)
  const dims = await p2.evaluate(() => window.__p88.canvasCss())
  const sizeOK = dims.every((d) => Math.abs(d.w - d.cw) < 3 && Math.abs(d.h - d.ch) < 3)
  console.log('[88] DPR1.25 画布=容器断言:', JSON.stringify(dims), sizeOK ? 'OK' : 'FAIL')
  await p2.screenshot({ path: OUT + '03-dpr125.png' })
  await ctx.close()

  await browser.close()
  const ok = dom.canvases === 2 && dom.chips === 8 && dom.svgPaths > 0 && f1 > f0 && f3 - f2 > 150 &&
    /T\+6\.0s/.test(tl) && before !== after && f4 === 101 && sizeOK && errors.length === 0 &&
    /关节 12\/12/.test(glb ?? '') && upY > 0.85 && qd > 1e-3
  if (!ok) process.exit(1)
  console.log('[88] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

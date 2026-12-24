// 项6 全库重构冒烟探针(S1-S6 后端到前端全链):17 页全goto + console/pageerror 收集
// + 三个改造页行为断言(编辑器 V 键飞行往返=flyCam 生产路径 / 狗回放双舞台=gridStage /
// 监控页装配+诊断助手)。跑法:node tools/smoke/probe-rework-smoke.js(需 8421+dist 就绪)。
const { chromium } = require('playwright-core')

const BASE = 'http://127.0.0.1:8421'
const PAGES = [
  '/', '/scenes', '/training', '/monitor', '/dog-replay', '/yolo-effect',
  '/dog-teleop', '/drone-teleop', '/strategy', '/devices', '/replay',
  '/evidence', '/route-editor', '/defects-report', '/industry', '/compute', '/ai-tasks',
]

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1720, height: 1080 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(`[console] ${m.text()}`) })
  page.on('pageerror', (e) => errors.push(`[pageerror] ${e.message}`))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' : ''}${detail}`)
  }

  for (const p of PAGES) {
    const before = errors.length
    await page.goto(BASE + p, { waitUntil: 'domcontentloaded' })
    await page.waitForTimeout(1800)
    ok(`page ${p}`, errors.length === before, errors.slice(before).join(' | ').slice(0, 200))
  }

  // 行为断言①:编辑器 V 键飞行往返(S5 flyCam 生产路径;code-review 修正:真断言,非恒真)
  await page.goto(BASE + '/route-editor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2000)
  // 飞行 enabled 门=3D 预览态(mode3d)——先点「3D 预览」切态,等 renderer 建立
  await page.getByRole('button', { name: '3D 预览', exact: true }).click()
  await page.waitForTimeout(2500)
  const flyLabel = () => page.evaluate(() => {
    const el = Array.from(document.querySelectorAll('div,span')).find((e) => e.textContent.includes('飞行相机·'))
    return el ? el.textContent : null
  })
  await page.keyboard.press('KeyV')
  await page.waitForTimeout(900)
  const afterOn = await flyLabel()
  await page.keyboard.press('KeyV')
  await page.waitForTimeout(600)
  const afterOff = await flyLabel()
  ok('route-editor V-key toggle (flyCam)',
    !!afterOn && afterOn.includes('飞行中') && !!afterOff && !afterOff.includes('飞行中'),
    `V后="${(afterOn || '').slice(0, 40)}" 再V后="${(afterOff || '').slice(0, 40)}"`)

  // 行为断言②:狗回放双舞台(S5 gridStage 提取)——两块 canvas 均应建立
  await page.goto(BASE + '/dog-replay', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2500)
  const dogCanvas = await page.evaluate(() => document.querySelectorAll('canvas').length)
  ok('dog-replay dual stage (gridStage)', dogCanvas >= 2, `canvas count=${dogCanvas}`)

  // 行为断言③:监控页(MonitorView S6 composable 抽离)——任务下拉数据 + 诊断按钮在
  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2500)
  const mon = await page.evaluate(() => ({
    hasDiagBtn: !!Array.from(document.querySelectorAll('button')).find((b) => b.textContent.includes('AI 过程诊断')),
    canvases: document.querySelectorAll('canvas').length,
  }))
  ok('monitor assembly (composables)', mon.hasDiagBtn, `diag button=${mon.hasDiagBtn}, canvas=${mon.canvases}`)

  // API 直验(S3 后端拆分新模块路由)
  const apis = ['/api/system/health', '/api/scene-assets', '/api/waypoints', '/api/devices', '/api/policies', '/api/evidence', '/api/industry', '/api/m4/runs', '/api/tasks?limit=1']
  for (const a of apis) {
    const r = await page.evaluate(async (u) => {
      const res = await fetch(u)
      return res.status
    }, BASE + a)
    ok(`api ${a}`, r === 200, `status=${r}`)
  }

  await browser.close()
  const fail = results.filter((x) => !x).length
  console.log(`\n== rework smoke: ${results.length - fail}/${results.length} PASS, errors=${errors.length} ==`)
  if (errors.length) console.log(errors.slice(0, 10).join('\n'))
  process.exit(fail ? 1 : 0)
})().catch((e) => { console.error('PROBE ERROR', e); process.exit(2) })

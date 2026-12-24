// 票90 刀1 拍摄点(route viewpoint)冒烟:真实 app 视图 /route-editor(dist 构建),REST 全 mock
// (照 probe94 mock 惯例;corridor 场景免 glb)断言:打开文件→三语义解析+2D 菱形/面板 → 3D 锥标
// → 拾取目标(按钮态 2D 禁用/3D 可用+真点击地面写 TGT) → 加点×2 → 2D 拖拽自由点移位+拖远>25m
// 失效标红 → 保存 PUT body 序列化(PUT 截获) → roundtrip(GET 换截获文本重开逐字段一致)
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t90/'
const URL = 'http://127.0.0.1:8421/route-editor'
const SAMPLE_TEXT = [
  '# 平台航线编辑器导出 · p90-probe',
  '# SCENE kannonzaki',
  'ORIGIN 30.0 114.0 50.0',
  'TAKEOFF_ALT 20',
  'SPEED_DEFAULT 8',
  'WP 0 0 20 0',
  'WP 40 0 20 3',
  '# PHOTO P1 T 0.5 TGT 12.0 4.0 8.0 TRIG arrive',
  '# PHOTO P2 FREE 5 3 12 YAW 90 PITCH -15 TRIG hover P 4',
  '# PHOTO P3 T 0.9 YAW 180 PITCH 0 TRIG timer P 2.5',
].join('\n') + '\n'
const STATS = { n_wp: 2, total_length_m: 40, est_time_s: 5, alt_min_m: 20, alt_max_m: 20, bounds: { x: [0, 40], y: [0, 0] } }
let fileText = SAMPLE_TEXT // roundtrip 阶段换成 PUT 截获文本(GET 同一 handler 读变量)

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1200 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }
  let putBody = null

  // REST mock(先注册 catch-all,后注册具体=LIFO 具体优先)
  await page.route('**/api/**', (r) => r.fulfill({ json: {} }))
  await page.route('**/api/scene-assets', (r) => r.fulfill({ json: [
    { id: 'kannonzaki', name: 'kannonzaki', source: 'local', path: null, status: 'ready',
      meta: { renderer: 'corridor' }, created_at: null },
  ] }))
  await page.route('**/api/waypoints', (r) => r.fulfill({ json: [
    { name: 'p90-route', size: fileText.length, mtime: Date.now() / 1000, scene: 'kannonzaki' },
  ] }))
  await page.route('**/api/waypoints/p90-route', (r) => {
    if (r.request().method() === 'PUT') {
      putBody = r.request().postDataJSON()
      return r.fulfill({ json: { name: 'p90-route', text: putBody.text, stats: STATS } })
    }
    return r.fulfill({ json: { name: 'p90-route', text: fileText, stats: STATS } })
  })

  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(
    () => window.__routeDebug && window.__routeDebug.route && window.__routeDebug.route.photos?.length > 0,
    null, { timeout: 20000 },
  )
  console.log('[90] 视图装载+自动打开 p90-route:', 'OK')

  // A1 三语义解析(P1 插值+TGT / P2 自由+YAW+hover / P3 timer)
  const ph = await page.evaluate(() => window.__routeDebug.route.photos)
  const a1 = ph.length === 3 &&
    ph[0].place.mode === 'interp' && ph[0].place.t === 0.5 && ph[0].aim.mode === 'tgt' &&
    ph[0].aim.x === 12 && ph[0].aim.y === 4 && ph[0].aim.z === 8 && ph[0].trig === 'arrive' &&
    ph[1].place.mode === 'free' && ph[1].place.x === 5 && ph[1].place.y === 3 && ph[1].place.z === 12 &&
    ph[1].aim.mode === 'yaw' && ph[1].aim.yaw === 90 && ph[1].aim.pitch === -15 &&
    ph[1].trig === 'hover' && ph[1].period === 4 &&
    ph[2].place.mode === 'interp' && ph[2].place.t === 0.9 &&
    ph[2].aim.mode === 'yaw' && ph[2].aim.yaw === 180 && ph[2].trig === 'timer' && ph[2].period === 2.5
  ok('A1 三语义解析(插值/自由/TGT/YAW/trig+P)', a1, JSON.stringify(ph))
  const diamonds = await page.evaluate(() => document.querySelectorAll('svg rect[transform="rotate(45)"]').length)
  const tgts = await page.evaluate(() => [...document.querySelectorAll('svg text')].filter((t) => t.textContent.includes('P1·TGT')).length)
  const panelRows = await page.evaluate(() => document.body.innerText.match(/拍摄点\(3\)/) !== null)
  ok('A2 2D 标记(菱形3+TGT十字+面板行)', diamonds === 3 && tgts >= 1 && panelRows, `菱形=${diamonds} TGT牌=${tgts}`)
  await page.screenshot({ path: OUT + '01-2d-photos.png' })

  // A3 3D 锥标
  await page.click('button:has-text("3D 预览")')
  await page.waitForFunction(() => window.__routeDebug.phMeshes.length === 3, null, { timeout: 15000 })
  ok('A3 3D 锥标数=3', true)
  await page.waitForTimeout(1200)
  await page.screenshot({ path: OUT + '02-3d-photos.png' })

  // A4 拾取目标:选 P3(yaw)→切 TGT(默认目视前下)→3D 下按钮可用→点击进拾取态→点地面写入
  await page.locator('.config-section .stat-sub span', { hasText: 'P3 ·' }).first().click()
  const aimSel = page.locator('.config-section:has-text("拍摄点属性") select').first()
  await aimSel.selectOption('tgt')
  const aimDefault = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P3').aim)
  const pickBtn = page.locator('button', { hasText: '拾取' }).first() // 匹配「🎯 拾取目标」与「拾取中…」两态
  const enabled3d = await pickBtn.isEnabled()
  await pickBtn.click()
  const picking = await page.evaluate(() => document.body.innerText.includes('拾取中'))
  const box = await page.locator('.preview3d').boundingBox()
  await page.mouse.click(box.x + box.width / 2, box.y + box.height - 40) // 底边中点=相机前方地面(实测 z=0 稳定命中)
  await page.waitForFunction(() => {
    const p3 = window.__routeDebug.route.photos.find((p) => p.id === 'P3')
    return p3.aim.mode === 'tgt' && p3.aim.z === 0
  }, null, { timeout: 8000 })
  const picked = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P3').aim)
  const btnBack = (await pickBtn.innerText()).includes('拾取目标') && !(await page.evaluate(() => document.body.innerText.includes('拾取中')))
  ok('A4 拾取目标(默认TGT→拾取态→点地面 z=0→退出拾取态)',
    aimDefault.mode === 'tgt' && aimDefault.z === 12 && enabled3d && picking && picked.z === 0 && btnBack,
    `默认TGT=${JSON.stringify(aimDefault)} 拾取后=${JSON.stringify(picked)}`)
  await page.screenshot({ path: OUT + '03-picked.png' })

  // A5 加点×2(插值 t=0.5 arrive + 自由 last+8,+8,+2 hover P4)
  await page.click('button:has-text("+ 插值机位")')
  await page.click('button:has-text("+ 自由机位")')
  await page.waitForFunction(() => window.__routeDebug.phMeshes.length === 5, null, { timeout: 8000 })
  const added = await page.evaluate(() => window.__routeDebug.route.photos.map((p) => [p.id, p.place.mode, p.place.t ?? p.place.x, p.trig, p.period]))
  ok('A5 加点×2(锥标同步5)',
    added.length === 5 && added[3][0] === 'P4' && added[3][1] === 'interp' && added[3][2] === 0.5 && added[3][3] === 'arrive' &&
    added[4][0] === 'P5' && added[4][1] === 'free' && added[4][2] === 28 && added[4][3] === 'hover' && added[4][4] === 4,
    JSON.stringify(added))
  await page.screenshot({ path: OUT + '04-added-5.png' })

  // A6 2D 拖拽自由点:移位 → 拖远 >25m 失效标红;2D 下拾取按钮禁用
  await page.click('button:has-text("切回 2D 编辑")')
  await page.locator('.config-section .stat-sub span', { hasText: 'P3 ·' }).first().click()
  const disabled2d = await page.locator('button:has-text("拾取目标")').first().isDisabled()
  ok('A6a 2D 下拾取按钮禁用', disabled2d)
  const diamRect = () => page.evaluate(() => {
    const g = [...document.querySelectorAll('svg g')].find(
      (g) => g.querySelector('rect[transform="rotate(45)"]') && g.textContent.trim().startsWith('P2'))
    const r = g.querySelector('rect').getBoundingClientRect() // 菱形本体中心(g 含上方文字牌,bbox 会偏)
    return { x: r.x + r.width / 2, y: r.y + r.height / 2 }
  })
  const d0 = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P2').place)
  const pxPerM = await page.evaluate(() => {
    const tx = (id) => {
      const g = [...document.querySelectorAll('svg g')].find(
        (g) => g.querySelector('rect[transform="rotate(45)"]') && g.textContent.trim().startsWith(id))
      return parseFloat(/translate\(([\d.]+),/.exec(g.getAttribute('transform'))[1])
    }
    const svg = document.querySelector('svg.route-svg')
    // P1(插值 t=0.5 → x=20m)与 P2(x=5m)的 svg 单位差=15m → 实测标定(包络 scale 随布局)
    const svgPerM = Math.abs(tx('P1') - tx('P2')) / 15
    return (svg.getBoundingClientRect().width / 720) * svgPerM
  })
  let r0 = await diamRect()
  await page.mouse.move(r0.x, r0.y)
  await page.mouse.down()
  await page.mouse.move(r0.x + Math.ceil(2 * pxPerM), r0.y, { steps: 6 }) // 移位 2m(仍有效)
  await page.mouse.up()
  await page.waitForTimeout(200)
  const d1 = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P2').place)
  const moved = d1.x > d0.x + 1 && Math.abs(d1.y - d0.y) <= 0.2 && d1.z === d0.z // y 容差=0.1m 取整边界
  r0 = await diamRect()
  await page.mouse.move(r0.x, r0.y)
  await page.mouse.down()
  await page.mouse.move(r0.x + Math.ceil(62 * pxPerM), r0.y, { steps: 12 }) // 拖远 ~62m:x≈69,y=3 → 距航线 ≈29m > 25
  await page.mouse.up()
  await page.waitForTimeout(200)
  const far = await page.evaluate(() => {
    const p = window.__routeDebug.route.photos.find((q) => q.id === 'P2').place
    const t = Math.max(0, Math.min(40, p.x)) // 航线水平段 (0,0)→(40,0)
    return { place: p, dist: Math.hypot(p.x - t, p.y) }
  })
  const invalidDom = await page.evaluate(() => document.body.innerText.includes('P2·失效') && document.body.innerText.includes('>25m 失效'))
  ok('A6b 2D 拖拽自由点(移位+拖远失效标红)', moved && far.dist > 25 && invalidDom,
    `${JSON.stringify(d0)}→${JSON.stringify(d1)}→${JSON.stringify(far)} dom失效=${invalidDom}`)
  await page.screenshot({ path: OUT + '05-invalid.png' })

  // A7 保存→PUT 截获序列化(PUT body 含 # PHOTO 三语义+加点,不含 # 意外行)
  await page.click('button:has-text("保存")')
  await page.waitForTimeout(800)
  const lines = putBody ? putBody.text.split('\n') : []
  const photoLines = lines.filter((l) => l.startsWith('# PHOTO'))
  const a7 = putBody !== null &&
    photoLines.some((l) => l === '# PHOTO P1 T 0.5 TGT 12 4 8 TRIG arrive') &&
    photoLines.some((l) => l.startsWith('# PHOTO P2 FREE ') && l.endsWith('YAW 90 PITCH -15 TRIG hover P 4')) &&
    photoLines.some((l) => l.startsWith('# PHOTO P3 T 0.9 TGT ') && l.endsWith('TRIG timer P 2.5')) &&
    photoLines.some((l) => l === '# PHOTO P4 T 0.5 YAW 0 PITCH 0 TRIG arrive') &&
    photoLines.some((l) => l === '# PHOTO P5 FREE 28 8 22 YAW 0 PITCH 0 TRIG hover P 4') &&
    photoLines.length === 5
  ok('A7 序列化 PUT body(# PHOTO×5 三语义+拾取值)', a7, JSON.stringify(photoLines, null, 0))

  // A8 roundtrip:GET 换截获文本→重开文件→逐字段一致
  const before = await page.evaluate(() => JSON.stringify(window.__routeDebug.route.photos))
  fileText = putBody.text
  await page.selectOption('select:has(option[value="p90-route"])', 'p90-route')
  await page.waitForTimeout(800)
  const after = await page.evaluate(() => JSON.stringify(window.__routeDebug.route.photos))
  ok('A8 roundtrip 重开逐字段一致', before === after, before === after ? '' : `\n前=${before}\n后=${after}`)

  console.log('[90] 控制台错误数:', errors.length, errors.slice(0, 5))
  await browser.close()
  const allPass = results.every(Boolean) && errors.length === 0
  console.log(`===== probe90 GATE:${results.filter(Boolean).length}/${results.length} PASS =====`)
  if (!allPass) process.exit(1)
  console.log('[90] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

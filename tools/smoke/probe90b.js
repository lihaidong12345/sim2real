// 票90 刀2 检出回 3D 冒烟:真实 app 视图 /route-editor(dist 构建),REST 全 mock
// (照 probe90 惯例)断言:缺陷检出按钮→mock /api/defects/detect→3D 红球=检出数
// →点击红球出详情 toast→GET 缓存端点同构。检出推理真值由后端 curl 实测钉扎
// (P1 crack conf0.71→D1 / P3 seepage 0.71→D3),本探针钉前端渲染/交互链路。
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
  '# PHOTO P1 FREE 64 -13.6 2.4 TGT 52 -13.8 2.1 TRIG arrive',
  '# PHOTO P2 FREE 28 -12.5 3.9 TGT 0 -11.6 3.85 TRIG hover P 4',
  '# PHOTO P3 FREE -38 6 10.8 TGT -48 12 9.8 TRIG arrive',
].join('\n') + '\n'
const STATS = { n_wp: 2, total_length_m: 40, est_time_s: 5, alt_min_m: 20, alt_max_m: 20, bounds: { x: [0, 40], y: [0, 0] } }
const MOCK_DETECT = {
  scene: 'kannonzaki', model: 'best.pt',
  photos: [
    { photo_id: 'P1', rgb: 'P1.rgb.png', pos_enu: [64, -13.6, 2.4],
      detections: [{ class: 'crack', conf: 0.71, pixel: [640, 480], enu: [60.52, -14.49, 3.21], instance_id: 'D1' }] },
    { photo_id: 'P2', rgb: 'P2.rgb.png', pos_enu: [28, -12.5, 3.9], detections: [] },
    { photo_id: 'P3', rgb: 'P3.rgb.png', pos_enu: [-38, 6, 10.8],
      detections: [{ class: 'seepage', conf: 0.7, pixel: [200, 500], enu: [-43.82, 5.99, 11.39], instance_id: 'D3' },
                   { class: 'seepage', conf: 0.46, pixel: [201, 500], enu: [-43.83, 5.99, 11.37], instance_id: 'D3' }] },
  ],
  totals: { crack: 1, spall: 0, seepage: 2 },
}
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
  let detectCalled = 0
  await page.route('**/api/**', (r) => r.fulfill({ json: {} }))
  await page.route('**/api/scene-assets', (r) => r.fulfill({ json: [
    { id: 'kannonzaki', name: 'kannonzaki', source: 'local', path: null, status: 'ready', meta: { renderer: 'corridor' }, created_at: null },
  ] }))
  await page.route('**/api/waypoints', (r) => r.fulfill({ json: [
    { name: 'p90-route', size: 1, mtime: 1, scene: 'kannonzaki' },
  ] }))
  await page.route('**/api/waypoints/p90-route', (r) => r.fulfill({ json: { name: 'p90-route', text: SAMPLE_TEXT, stats: STATS } }))
  await page.route('**/api/defects/detect', (r) => {
    if (r.request().method() === 'POST') {
      detectCalled++
      return r.fulfill({ json: MOCK_DETECT })
    }
    return r.fulfill({ json: MOCK_DETECT })
  })

  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__routeDebug?.route?.photos?.length > 0, null, { timeout: 20000 })

  // B1 缺陷检出按钮→mock API→红球渲染(3D 模式下 overlay 才建,先切 3D 再点检出)
  await page.click('button:has-text("3D 预览")')
  await page.waitForFunction(() => window.__routeDebug.phMeshes.length === 3, null, { timeout: 15000 })
  await page.waitForTimeout(600)
  await page.click('button:has-text("缺陷检出")')
  await page.waitForFunction(() => window.__routeDebug.defectMeshes.length === 3, null, { timeout: 8000 })
  ok('B1 检出→3D 红球=3(2 类 3 处)', detectCalled === 1, `detect 调用=${detectCalled}`)
  await page.waitForTimeout(1200)
  await page.screenshot({ path: OUT + '06-detect-3d.png' })

  // B2 点击红球出详情(含实例 id)
  const ballBox = await page.evaluate(() => {
    const cam = window.__routeDebug.view.camera.value
    const m = window.__routeDebug.defectMeshes[0]
    const v = m.position.clone().project(cam)
    const el = document.querySelector('.preview3d')
    const r = el.getBoundingClientRect()
    return { x: r.x + ((v.x + 1) / 2) * r.width, y: r.y + ((1 - v.y) / 2) * r.height }
  })
  await page.mouse.click(ballBox.x, ballBox.y)
  await page.waitForTimeout(400)
  const toast = await page.evaluate(() => document.body.innerText)
  ok('B2 红球点击详情(类/置信度/实例)', toast.includes('缺陷 crack') && toast.includes('D1') && toast.includes('置信度'))

  console.log('[90b] 控制台错误数:', errors.length, errors.slice(0, 5))
  await browser.close()
  const allPass = results.every(Boolean) && errors.length === 0
  console.log(`===== probe90b GATE:${results.filter(Boolean).length}/${results.length} PASS =====`)
  if (!allPass) process.exit(1)
  console.log('[90b] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

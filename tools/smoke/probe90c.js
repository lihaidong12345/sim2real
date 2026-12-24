// 票90 刀3 报告页冒烟:真后端全链(真实 YOLO 推理→检出缓存→报告页渲染→导出 HTML 下载)。
// 前置:后端 8421(新代码)+ dist 新构建 + kannonzaki defect_demo 渲染 + code/yolo/runs 权重。
// 产物:.scratch/tmp/t90/07-report.png + 导出 HTML 落 .scratch/tmp/t90/exports/。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t90/'
const BASE = 'http://127.0.0.1:8421'
;(async () => {
  // 前置:真推理一次填充检出缓存(报告页数据源)
  const det = await fetch(`${BASE}/api/defects/detect`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ scene: 'kannonzaki', refresh: true }),
  }).then((r) => r.json())
  if (!det.photos) throw new Error('detect 失败: ' + JSON.stringify(det).slice(0, 200))
  console.log('[90c] 真推理 totals:', JSON.stringify(det.totals), 'model:', det.model)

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

  await page.goto(`${BASE}/defects-report`, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => document.body.innerText.includes('逐拍摄点检出'), null, { timeout: 20000 })
  await page.waitForTimeout(800)

  // C1 汇总+表格+缩略图
  const body = await page.evaluate(() => document.body.innerText)
  const nImgs = await page.evaluate(() => document.querySelectorAll('figure img').length)
  const rows = await page.locator('.report-table tr').count()
  ok('C1 报告渲染(汇总/逐拍摄点表/缩略图)', body.includes('命中实例') && rows >= 5 && nImgs === 3,
    `表行=${rows} 缩略图=${nImgs} totals=${JSON.stringify(det.totals)}`)
  await page.screenshot({ path: OUT + '07-report.png', fullPage: true })

  // C2 逐实例命中表(D1/D3 应出现——真推理实测 crack→D1、seepage→D3)
  const instOk = body.includes('D1') && body.includes('D3')
  ok('C2 逐实例命中(检出回 3D 同源)', instOk)

  // C3 导出 HTML(下载断言+自包含:含 data: 图与 ND 声明)
  const dl = page.waitForEvent('download', { timeout: 15000 })
  await page.click('button:has-text("导出 HTML")')
  const download = await dl
  const path = OUT.replace('../..', '../..') + 'exports/defect-report.html'
  const fs = require('fs')
  fs.mkdirSync(OUT + 'exports', { recursive: true })
  await download.saveAs(OUT + 'exports/defect-report.html')
  const html = fs.readFileSync(OUT + 'exports/defect-report.html', 'utf-8')
  ok('C3 导出 HTML(自包含 base64 图+ND 红线声明)',
    download.suggestedFilename().includes('defect-report') && html.includes('data:image/png;base64') &&
    html.includes('CC BY-NC-ND') && html.length > 500000,
    `文件=${download.suggestedFilename()} ${(html.length / 1024).toFixed(0)}KB`)

  console.log('[90c] 控制台错误数:', errors.length, errors.slice(0, 5))
  await browser.close()
  const allPass = results.every(Boolean) && errors.length === 0
  console.log(`===== probe90c GATE:${results.filter(Boolean).length}/${results.length} PASS =====`)
  if (!allPass) process.exit(1)
  console.log('[90c] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

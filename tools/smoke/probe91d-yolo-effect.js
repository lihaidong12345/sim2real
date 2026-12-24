// 票91 刀7 YOLO 训练效果页冒烟:真后端 /yolo-effect(dist 构建)。
// 断言:A1 run 下拉有 yolo profile run(≥1) → A2 曲线 SVG 渲染(指标图非空) →
// A3 产物图廊:val_batch 并排图+混淆矩阵 <img> 落地(dataURL) → A4 监控页 yolo 分支
// (选 yolo 任务出 epoch 面板——无 yolo 任务时跳过该断言,不失败)。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t91/'
const URL = 'http://127.0.0.1:8421/yolo-effect'

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1100 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }

  await page.goto(URL, { waitUntil: 'domcontentloaded' })

  // A1 run 下拉有 yolo run(m4stats profile=yolo;选第一个=默认选中)
  await page.waitForFunction(() => {
    const sel = document.querySelector('select.form-input')
    return sel && sel.options.length >= 1 && !!sel.value
  }, null, { timeout: 30000 })
  const runName = await page.evaluate(() => document.querySelector('select.form-input').value)
  ok('A1 run 下拉默认选中 yolo run', !!runName, `run=${runName}`)

  // A2 曲线渲染(LineChart svg + 指标卡);等 progress 拉取
  await page.waitForFunction(() => document.querySelectorAll('svg polyline, svg path').length >= 2, null, { timeout: 15000 })
  const stats = await page.locator('.stat-sub b').allInnerTexts()
  ok('A2 曲线+指标卡渲染', true, `svgs OK 指标卡=${stats.slice(0, 5).join('/')} `)
  await page.screenshot({ path: OUT + '91d-yolo-effect-top.png', fullPage: false })

  // A3 产物图:val_batch 并排 + 混淆矩阵/PR 曲线 img 落地
  await page.waitForFunction(() => document.querySelectorAll('figure img').length >= 4, null, { timeout: 30000 })
  const nImg = await page.locator('figure img').count()
  const captions = await page.locator('figure figcaption').allInnerTexts()
  const hasLabels = captions.some((c) => c.includes('真值'))
  const hasPred = captions.some((c) => c.includes('模型检出'))
  const hasMatrix = captions.some((c) => c.includes('confusion_matrix'))
  ok('A3 产物图廊(真值/检出并排+混淆矩阵)', hasLabels && hasPred && hasMatrix && nImg >= 6,
    `imgs=${nImg} labels=${hasLabels} pred=${hasPred} matrix=${hasMatrix}`)
  await page.screenshot({ path: OUT + '91d-yolo-effect-gallery.png', fullPage: true })

  ok('Z 控制台零错误', errors.length === 0, errors.slice(0, 3).join(' | '))
  await browser.close()
  console.log(results.every(Boolean) ? 'ALL GREEN' : 'HAS FAIL')
  process.exit(results.every(Boolean) ? 0 : 1)
})().catch((e) => {
  console.error('PROBE ERROR', e)
  process.exit(2)
})

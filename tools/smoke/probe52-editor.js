/* probe52-editor.js —— 票52 取证:编辑器复用碰撞图层(航线×凸包净空对照)+ 报告面板。
 * 前提:后端 8421(含 manifest.report)+ Vite 5173。用法:node probe52-editor.js
 * 产物:.scratch/evidence/t50-collision-overlay/editor-*.png(票52 归档同目录)。 */
const { chromium } = require('playwright-core')
const fs = require('fs')
const path = require('path')

const BASE = 'http://localhost:5173'
const OUT = path.join(__dirname, '..', '..', '.scratch', 'evidence', 't50-collision-overlay')

;(async () => {
  fs.mkdirSync(OUT, { recursive: true })
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  const errs = []
  page.on('pageerror', (e) => errs.push(String(e)))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push({ name, pass })
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }

  // —— 编辑器:打开 hotel 航线 → 3D 预览 → 碰撞体半透明(净空对照主照) ——
  await page.goto(BASE + '/route-editor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2000)
  await page.selectOption('select:has(option[value="t33-hotel-route"])', 't33-hotel-route')
  await page.waitForTimeout(1500)
  const bound = await page.evaluate(() => document.body.innerText.includes('replica_hotel_0'))
  ok('E1 打开 t33-hotel-route 且坐标系=hotel', bound)
  await page.click('button:has-text("3D 预览")')
  await page.waitForTimeout(6000) // hotel glb + splat 后台

  const btn = page.locator('button', { hasText: '碰撞体' })
  await btn.click()
  await page.waitForTimeout(3000)
  const label1 = (await btn.innerText()).trim()
  ok('E2 编辑器图层档1=半透明', label1.includes('半透明'), label1)
  const panelOn = await page.evaluate(() => document.body.innerText.includes('碰撞几何 · replica_hotel_0'))
  ok('E3 报告面板出现(含 CoACD 统计)', panelOn)
  // 净空对照两连拍:①场景 bbox 楼心近观(凸包细节)②产品自带「适配场景(F)」全景(航线×场景对照)
  await page.evaluate(() => {
    const d = window.__editorDebug
    const bb = d.sceneBbox.value
    const cam = d.view.camera.value
    const ctl = d.view.controls.value
    const cx = (bb.min.x + bb.max.x) / 2, cy = (bb.min.y + bb.max.y) / 2, cz = (bb.min.z + bb.max.z) / 2
    const span = Math.max(bb.max.x - bb.min.x, bb.max.z - bb.min.z)
    ctl.target.set(cx, cy, cz)
    cam.position.set(cx + span * 0.7, cy + span * 0.5, cz + span * 0.7)
  })
  await page.waitForTimeout(1200)
  await page.screenshot({ path: path.join(OUT, 'editor-hotel-closeup.png') })
  await page.click('button:has-text("适配场景")')
  await page.waitForTimeout(1500)
  await page.screenshot({ path: path.join(OUT, 'editor-hotel-transparent.png') })

  // 线框 + 报告面板清单特写
  await btn.click()
  await page.waitForTimeout(800)
  const label2 = (await btn.innerText()).trim()
  ok('E4 编辑器图层档2=线框', label2.includes('线框'), label2)
  await page.screenshot({ path: path.join(OUT, 'editor-hotel-wireframe.png') })
  await btn.click() // 回关
  await page.waitForTimeout(400)
  const panelOff = await page.evaluate(() => !document.body.innerText.includes('碰撞几何 · replica_hotel_0'))
  ok('E5 回关后报告面板消失', panelOff)

  // —— 监控页:报告面板 + 图层同屏(hotel) ——
  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2500)
  await page.selectOption('select:has(option[value="replica_hotel_0"])', 'replica_hotel_0')
  await page.waitForTimeout(7000)
  const mbtn = page.locator('button', { hasText: '碰撞体' })
  await mbtn.click()
  await page.waitForTimeout(3000)
  const mPanel = await page.evaluate(() => document.body.innerText.includes('碰撞几何 · replica_hotel_0'))
  ok('E6 监控页报告面板出现', mPanel)
  await page.screenshot({ path: path.join(OUT, 'monitor-hotel-report-panel.png') })

  ok('E7 全程零页面错误', errs.length === 0, errs.join(' | ').slice(0, 200))

  const nPass = results.filter((r) => r.pass).length
  console.log(`\n===== probe52 GATE:${nPass}/${results.length} PASS =====`)
  await browser.close()
  process.exit(nPass === results.length ? 0 : 1)
})()

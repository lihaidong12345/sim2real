/* probe50-collision.js —— 票50 碰撞体叠加图层取证(2026-09-20)。
 * 前提:后端 8421 + Vite 5173 在跑。用法:node probe50-collision.js
 * 流程:monitor 切 hotel → 开碰撞体(半透明)默认机位 → 摆外斜机位半透明/线框 → 三档循环回关。
 * 产物:.scratch/evidence/t50-collision-overlay/*.png + 控制台 PASS/FAIL 摘要。 */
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

  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(2500)

  // 切 hotel(场景下拉 = 票40 级联一级,hotel 有 done 任务,自动选中并换景)
  const sceneSelect = page.locator('select:has(option[value="replica_hotel_0"])')
  await sceneSelect.selectOption('replica_hotel_0')
  await page.waitForTimeout(7000) // glb + splat 后台
  const sceneBound = await page.evaluate(() => document.body.innerText.includes('replica_hotel_0'))
  ok('E1 场景切到 replica_hotel_0', sceneBound)

  const btn = page.locator('button', { hasText: '碰撞体' })

  // 档1:半透明,默认陡俯视机位
  await btn.click()
  await page.waitForTimeout(3000) // manifest + 47 obj
  const label1 = (await btn.innerText()).trim()
  ok('E2 开关档1=半透明', label1.includes('半透明'), label1)
  await page.screenshot({ path: path.join(OUT, 'hotel-transparent-topview.png') })

  // 摆外斜机位(楼心 target + 东南上 45°),看凸包壳与实景对位
  // 先关跟随机体:跟随每帧把相机拽回机体旁,与手工机位冲突(票49 同款交互)
  const followBtn = page.locator('button', { hasText: '跟随机体' })
  if ((await followBtn.innerText()).includes('开')) await followBtn.click()
  await page.waitForTimeout(300)
  await page.evaluate(() => {
    const d = window.__platDebug
    const cam = d.view.camera.value
    const ctl = d.view.controls.value
    const { min, max } = d.bbox
    const cx = (min.x + max.x) / 2, cy = (min.y + max.y) / 2, cz = (min.z + max.z) / 2
    const span = Math.max(max.x - min.x, max.z - min.z)
    ctl.target.set(cx, cy, cz)
    cam.position.set(cx + span * 0.8, cy + span * 0.55, cz + span * 0.8)
  })
  await page.waitForTimeout(1200)
  await page.screenshot({ path: path.join(OUT, 'hotel-transparent-oblique.png') })

  // 档2:线框(X-ray)
  await btn.click()
  await page.waitForTimeout(600)
  const label2 = (await btn.innerText()).trim()
  ok('E3 开关档2=线框', label2.includes('线框'), label2)
  await page.screenshot({ path: path.join(OUT, 'hotel-wireframe-oblique.png') })

  // 档3:回关(三档循环闭合)
  await btn.click()
  await page.waitForTimeout(400)
  const label3 = (await btn.innerText()).trim()
  ok('E4 三档循环回关', label3.includes('关') && !label3.includes('半') && !label3.includes('线'), label3)

  ok('E5 全程零页面错误', errs.length === 0, errs.join(' | ').slice(0, 200))

  const nPass = results.filter((r) => r.pass).length
  console.log(`\n===== probe50 GATE:${nPass}/${results.length} PASS =====`)
  await browser.close()
  process.exit(nPass === results.length ? 0 : 1)
})()

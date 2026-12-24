// 票91 刀1 航线编辑器场景观察点接线冒烟:真后端 /route-editor(dist 构建,?debugCam=1 暴露
// __previewCam)。断言:kannonzaki 切入 → 5 观察点 chips 渲染+名称 → 点 chip1 fly-to 相机
// tween 到显式机位(camera_enu(64,-13.6,2.4)/target_enu(52,-13.8,2.1) 经装载矩阵落世界系,
// bbox 对称居中偏移≈0 → world≈(e,z,−n)) → 换走廊场景观察点清空+chips 消失。
// 观察点数据链/节点拾取/双击聚焦本体=票84 probe84 已钉,本探针只钉编辑器接线。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t91/'
const URL = 'http://127.0.0.1:8421/route-editor?debugCam=1'

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1200 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  page.on('dialog', (d) => d.accept()) // 换坐标系场景清空航点确认框
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }

  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__routeDebug, null, { timeout: 20000 })

  // A1 切 kannonzaki → 观察点接入(数据来自 /api/scene-assets meta.viewpoints,票84 5 点)
  await page.selectOption('select:has(option[value="kannonzaki"])', 'kannonzaki')
  await page.waitForFunction(() => window.__routeDebug.viewpoints?.length === 5, null, { timeout: 45000 })
  const vps = await page.evaluate(() => window.__routeDebug.viewpoints.map((v) => v.name))
  const chips = await page.locator('.editor-toolbar .vp-btn').count()
  const firstName = await page.locator('.editor-toolbar .vp-btn').first().innerText()
  ok('A1 kannonzaki 观察点接入(节点5+chips5+首名称)',
    vps.length === 5 && chips === 5 && firstName.includes('砖隧道入口'),
    `viewpoints=${JSON.stringify(vps)} chips=${chips} 首=${firstName.trim()}`)

  // A2 点 chip1 → fly-to 显式机位:相机 tween 到 camera_enu(64,-13.6,2.4) 世界系
  // ≈(64,2.4,13.6);orbit target=机位前 0.4m pivot(票84 v1.2 原位自转定案,非 look 点)
  await page.locator('.editor-toolbar .vp-btn').first().click()
  await page.waitForFunction(() => {
    const c = window.__previewCam && window.__previewCam()
    if (!c) return false
    const near = (p, t, tol) => Math.hypot(p[0] - t[0], p[1] - t[1], p[2] - t[2]) < tol
    return near(c.cam, [64, 2.4, 13.6], 1.0) && Math.hypot(c.target[0] - c.cam[0], c.target[1] - c.cam[1], c.target[2] - c.cam[2]) < 1.5
  }, null, { timeout: 12000 })
  const camAfter = await page.evaluate(() => window.__previewCam())
  ok('A2 chip1 fly-to 显式机位到位', true,
    `cam=${JSON.stringify(camAfter.cam)} target=${JSON.stringify(camAfter.target)}`)
  await page.waitForTimeout(600)
  await page.screenshot({ path: OUT + '01-editor-vp-fly.png' })

  // A3 换无观察点场景(replica_office_0) → 观察点清空+chips 消失(防上一景残留)
  await page.selectOption('.editor-toolbar select:has(option[value="kannonzaki"])', 'replica_office_0')
  await page.waitForFunction(() => window.__routeDebug.viewpoints?.length === 0, null, { timeout: 30000 })
  const chipsAfter = await page.locator('.editor-toolbar .vp-btn').count()
  ok('A3 换景观察点清空(chips 消失)', chipsAfter === 0, `chips=${chipsAfter}`)

  // A4 刀3:出生点标记随场景 spawn_enu——kannonzaki=(56,-10)(迁隧道口);office 自带 (1,0)
  await page.selectOption('.editor-toolbar select:has(option[value="kannonzaki"])', 'kannonzaki')
  await page.waitForFunction(() => window.__routeDebug.viewpoints?.length === 5, null, { timeout: 45000 })
  const sp1 = await page.evaluate(() => window.__routeDebug.spawnEnu)
  ok('A4a kannonzaki 出生点=(56,-10)', sp1[0] === 56 && sp1[1] === -10, JSON.stringify(sp1))
  await page.selectOption('.editor-toolbar select:has(option[value="kannonzaki"])', 'replica_office_0')
  await page.waitForFunction(() => window.__routeDebug.spawnEnu?.[0] === 1 && window.__routeDebug.spawnEnu?.[1] === 0, null, { timeout: 30000 })
  ok('A4b office 出生点=自带 spawn_enu(1,0)', true)

  console.log('[91] 控制台错误数:', errors.length, errors.slice(0, 5))
  await browser.close()
  const allPass = results.every(Boolean) && errors.length === 0
  console.log(`===== probe91 GATE:${results.filter(Boolean).length}/${results.length} PASS =====`)
  if (!allPass) process.exit(1)
  console.log('[91] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

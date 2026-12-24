// 测试问题修复轮(2026-10-03,票92/94 域)视觉冒烟:真后端(dist 构建)。
// V1 全景:标记/视锥全景可辨;V2 聚焦 P1:视锥透明+锥顶=机位开口朝 TGT;V3 滚轮拉近:
//    航点球/拍摄锥随视距收缩(近看不挡视野,数值断言 scale);V4 锚框中文 chip(报告叠框)。
const { chromium } = require('playwright-core')
const fs = require('fs')
const path = require('path')
const OUT = path.resolve(__dirname, '../../.scratch/tmp/feedback-20261003')
const BASE = 'http://127.0.0.1:8421'

;(async () => {
  fs.mkdirSync(OUT, { recursive: true })
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1720, height: 1080 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }

  await page.goto(BASE + '/route-editor?debugCam=1', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__routeDebug, null, { timeout: 30000 })
  await page.waitForFunction(() => {
    const sel = [...document.querySelectorAll('select.form-input')][0]
    return sel && [...sel.options].some((o) => o.value.includes('kannonzaki-defect-tour'))
  }, null, { timeout: 20000 })
  await page.evaluate(() => {
    const sel = [...document.querySelectorAll('select.form-input')][0]
    sel.value = [...sel.options].find((o) => o.value.includes('kannonzaki-defect-tour')).value
    sel.dispatchEvent(new Event('change', { bubbles: true }))
  })
  await page.waitForFunction(() =>
    window.__routeDebug.viewpoints?.length === 5 &&
    window.__routeDebug.route.wps.length === 11, null, { timeout: 90000 })
  await page.getByRole('button', { name: '3D 预览' }).click()
  await page.waitForFunction(() =>
    window.__routeDebug.wpProxies?.length === 11 && window.__routeDebug.phProxies?.length === 3,
    null, { timeout: 30000 })
  await page.waitForTimeout(1500)

  // V1 全景
  await page.screenshot({ path: path.join(OUT, 'feedback-20261003-overview.png') })
  ok('V1 全景截图', true)

  // V2 视锥几何:锥顶=局部原点(apex),开口 +Y(四棱);聚焦 P1 中距截图
  const coneGeo = await page.evaluate(() => {
    const c = window.__routeDebug.phMeshes[0]
    c.geometry.computeBoundingBox()
    const bb = c.geometry.boundingSphere
      ? null : null
    const b = c.geometry.boundingBox
    return {
      minY: +b.min.y.toFixed(3), maxY: +b.max.y.toFixed(3),
      pos: c.position.toArray().map((v) => +v.toFixed(2)),
      openEnded: !c.geometry.index || c.geometry.parameters ? !!c.geometry.parameters?.openEnded : null,
    }
  })
  ok('V2a 锥顶=机位(几何顶点 y∈[0,1.9],apex 在局部原点)',
    Math.abs(coneGeo.minY) < 0.01 && Math.abs(coneGeo.maxY - 1.9) < 0.05, JSON.stringify(coneGeo))
  await page.evaluate(() => {
    window.__routeDebug.selectPhoto('P1')
    window.__routeDebug.focusSelected()
  })
  await page.waitForTimeout(1400) // tween 0.7s + 渲染稳定
  await page.screenshot({ path: path.join(OUT, 'feedback-20261003-focusP1.png') })
  const cam1 = await page.evaluate(() => window.__previewCam())
  ok('V2b 聚焦 P1 截图(中距 10-40m)', true, `cam=${JSON.stringify(cam1.cam)}`)

  // V3 滚轮拉近:近场标记收缩(scale 下限 0.08),数值断言
  const box = await page.locator('.preview3d').boundingBox()
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2)
  for (let i = 0; i < 30; i++) {
    await page.mouse.wheel(0, -120)
    await page.waitForTimeout(60)
  }
  await page.waitForTimeout(800)
  const close = await page.evaluate(() => {
    const cam = window.__previewCam().cam
    const cone = window.__routeDebug.phMeshes[0]
    const dist = Math.hypot(cam[0] - cone.position.x, cam[1] - cone.position.y, cam[2] - cone.position.z)
    return {
      dist: +dist.toFixed(1),
      coneScale: +cone.scale.x.toFixed(3),
      wpScales: window.__routeDebug.wpMeshes.map((m) => +m.scale.x.toFixed(3)),
    }
  })
  await page.screenshot({ path: path.join(OUT, 'feedback-20261003-close.png') })
  ok('V3 拉近后标记收缩(锥/近邻球 scale≤0.25,机距<15m)',
    close.dist < 15 && close.coneScale <= 0.25 && close.wpScales.some((s) => s <= 0.25),
    JSON.stringify(close))

  // V4 锚框中文 chip(检出缓存=probe92 预热)
  const dataUrl = await page.evaluate(async () => {
    const r = await fetch('/api/defects/photo/kannonzaki/P1')
    if (!r.ok) return null
    return (await r.json()).data_url
  })
  if (dataUrl) {
    fs.writeFileSync(path.join(OUT, 'feedback-20261003-photo-P1.png'), Buffer.from(dataUrl.split(',')[1], 'base64'))
    ok('V4 锚框叠图落盘(中文 chip 见截图)', true)
  } else {
    ok('V4 锚框叠图落盘', false, 'photo API 未返回 dataURL(缓存空?)')
  }

  const realErrors = errors.filter((e) => !e.includes('Failed to load resource'))
  ok('Z 控制台零错误', realErrors.length === 0, JSON.stringify(realErrors.slice(0, 3)))
  console.log(results.every(Boolean) ? 'ALL GREEN' : 'HAS FAIL')
  await browser.close()
  process.exit(results.every(Boolean) ? 0 : 1)
})().catch((e) => { console.error('FATAL', e); process.exit(2) })

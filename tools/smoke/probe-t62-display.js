// 日期制修复轮(2026-10-04,t62 出生点显示假象)视觉冒烟:真后端(dist 构建)。
// R1 回放页:failed 任务入列且可回放,出生点读数=真实 spawn(东56/北−10),非场景原点。
// R2 监控页:failed 任务进回放分支(相位非「无遥测」),轨迹画在洞口而非地图中心。
const { chromium } = require('playwright-core')
const fs = require('fs')
const path = require('path')
const OUT = path.resolve(__dirname, '../../.scratch/tmp/t62-display')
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

  // R1 回放页
  await page.goto(BASE + '/replay', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('实飞验证') || o.textContent.includes('t62')))
    return !!sel
  }, null, { timeout: 30000 })
  const failedListed = await page.evaluate(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('t62') || o.textContent.includes('实飞验证')))
    return [...sel.options].filter((o) => o.textContent.includes('失败')).map((o) => o.textContent.trim())
  })
  ok('R1a 回放页列出失败任务(带·失败标)', failedListed.length > 0, JSON.stringify(failedListed.slice(0, 3)))
  // 选中一个 t62 失败任务,读 ENU 读数
  await page.evaluate(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('t62') || o.textContent.includes('实飞验证')))
    const opt = [...sel.options].find((o) => o.textContent.includes('失败'))
    sel.value = opt.value
    sel.dispatchEvent(new Event('change', { bubbles: true }))
  })
  await page.waitForFunction(() => {
    const items = [...document.querySelectorAll('.status-item .val')]
    return items.some((el) => /^\s*-?\d+(\.\d+)? m?$/.test(el.textContent))
  }, null, { timeout: 30000 })
  // 回拖到首样本(出生点):range 滑杆置 0
  await page.evaluate(() => {
    const r = document.querySelector('input[type="range"]')
    if (r) {
      const setter = Object.getOwnPropertyDescriptor(window.HTMLInputElement.prototype, 'value').set
      setter.call(r, '0')
      r.dispatchEvent(new Event('input', { bubbles: true }))
      r.dispatchEvent(new Event('change', { bubbles: true }))
    }
  })
  await page.waitForTimeout(1200)
  // R1b:HUD 数值条=本地系原始样本(票67 口径:平移只进 3D 场景),出生点位置断言走
  // 截图+visual-judge(轨迹起点应画在东侧洞口,非地图中心)。这里只断言回放确实在播。
  const playingOk = await page.evaluate(() => {
    const it = [...document.querySelectorAll('.status-item')].find((el) => el.textContent.includes('样本'))
    return !!it && /\d+\/\d+/.test(it.textContent)
  })
  await page.screenshot({ path: path.join(OUT, 't62-replay-failed.png') })
  ok('R1b 失败任务回放在播(轨迹画进 3D,截图供判)', playingOk)

  // R2 监控页
  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('t62')))
    return !!sel
  }, null, { timeout: 30000 })
  await page.evaluate(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('t62')))
    const opt = [...sel.options].filter((o) => o.textContent.includes('t62')).pop()
    sel.value = opt.value
    sel.dispatchEvent(new Event('change', { bubbles: true }))
  })
  await page.waitForTimeout(4000) // 场景装载+回放起播
  const phase = await page.evaluate(() => {
    const el = [...document.querySelectorAll('*')].find((n) => n.children.length === 0 && /无遥测|相位|fly|TRACK|HOLD/.test(n.textContent) && n.textContent.length < 40)
    return el ? el.textContent.trim() : document.body.textContent.includes('无遥测') ? '无遥测' : 'n/a'
  })
  await page.screenshot({ path: path.join(OUT, 't62-monitor-failed.png') })
  ok('R2 监控页失败任务进回放(相位非「无遥测」)', phase !== '无遥测', `phase=${phase}`)

  ok('Z 控制台零错误', errors.length === 0, errors.slice(0, 2).join(' | '))
  const pass = results.filter(Boolean).length
  console.log(`\n${pass === results.length ? 'ALL GREEN' : 'FAILED'} ${pass}/${results.length}`)
  await browser.close()
  process.exit(pass === results.length ? 0 : 1)
})().catch((e) => { console.error('PROBE ERROR', e); process.exit(2) })

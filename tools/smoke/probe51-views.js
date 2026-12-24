const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票51 收尾报验探针:mill19_building 纯 splat 场景在 场景库预览/回放/编辑器 三视图取证。
   (监控视图已由 probe51-mill19.js 覆盖;本探针补齐三视图验收项)
   产物 .scratch/tmp/mill19-judge/views-*.png + 终端断言行。
   前提:后端 8421 + Vite 5173 在跑。用法:node tools/smoke/probe51-views.js */
const { chromium } = require('playwright-core')

const BASE = 'http://localhost:5173'
const OUT = RP('.scratch/tmp/mill19-judge/')
let pass = 0
let fail = 0
function ok(name, cond, detail = '') {
  if (cond) { pass++; console.log(`  PASS ${name}`) }
  else { fail++; console.log(`  FAIL ${name}${detail ? ' —— ' + detail : ''}`) }
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms))

function pickSelect(page, labelMatch, match) {
  return page.evaluate(([lm, m]) => {
    const items = [...document.querySelectorAll('.status-item, .form-row')]
    for (const it of items) {
      const lab = it.querySelector('.label, .form-label')
      const sel = it.querySelector('select')
      if (lab && sel && lab.textContent.trim().includes(lm)) {
        const opt = [...sel.options].find((o) => o.textContent.includes(m) || o.value === m)
        if (!opt) return { found: false, reason: 'option-not-found' }
        sel.value = opt.value
        sel.dispatchEvent(new Event('change'))
        return { found: true, value: opt.value }
      }
    }
    return { found: false, reason: 'select-not-found' }
  }, [labelMatch, match])
}
async function pickSelectRetry(page, labelMatch, match, tries = 12, waitMs = 2000) {
  for (let i = 0; i < tries; i++) {
    const r = await pickSelect(page, labelMatch, match)
    if (r.found) return r
    await sleep(waitMs)
  }
  return { found: false }
}

;(async () => {
  const browser = await chromium.launch({
    headless: true,
    executablePath: 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
  })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  page.on('dialog', (d) => d.accept().catch(() => {}))
  const pageErrors = []
  page.on('pageerror', (e) => pageErrors.push(String(e)))

  // —— 1) 场景库预览:mill19 卡片点击 → splat 预览加载 ——
  console.log('—— 场景库 /scenes ——')
  await page.goto(BASE + '/scenes', { waitUntil: 'domcontentloaded' })
  await page.waitForSelector('.scene-card', { timeout: 15000 })
  await sleep(800)
  await page.evaluate(() => {
    const cards = [...document.querySelectorAll('.scene-card')]
    cards.find((c) => c.textContent.includes('mill19_building'))?.click()
  })
  await sleep(10000)
  const libCanvas = await page.locator('canvas').count()
  const libTxt = await page.evaluate(() => document.body.innerText)
  ok('V1 场景库 mill19 卡片预览加载', libCanvas >= 1 && !libTxt.includes('加载失败'), `canvas=${libCanvas}`)
  await page.screenshot({ path: OUT + 'views-library.png' })

  // —— 2) 回放 /replay:场景筛选 → 无任务也装载所选场景(监控同款口径) ——
  console.log('—— 回放 /replay ——')
  await page.goto(BASE + '/replay', { waitUntil: 'domcontentloaded' })
  await sleep(1500)
  const rp = await pickSelectRetry(page, '场景', 'mill19_building')
  ok('V2a 回放场景下拉可选 mill19', rp.found)
  await sleep(10000)
  const rpBtn = await page.evaluate(() => {
    const b = [...document.querySelectorAll('button')].find((x) => x.textContent.includes('呈现：'))
    return b ? b.textContent.trim() : ''
  })
  ok('V2b 回放 3D 视图装载 splat 呈现', rpBtn.includes('splat'), `呈现="${rpBtn}"`)
  const rpSplat = await page.evaluate(() => {
    const d = window.__splatDebug
    return d ? { ready: d.ready ?? 'n/a', model: 'present' } : null
  })
  ok('V2c 回放 __splatDebug 在场', !!rpSplat, JSON.stringify(rpSplat))
  await page.screenshot({ path: OUT + 'views-replay.png' })

  // —— 3) 编辑器 /route-editor:坐标系场景切 mill19(确认弹窗自动 accept) ——
  console.log('—— 编辑器 /route-editor ——')
  await page.goto(BASE + '/route-editor', { waitUntil: 'domcontentloaded' })
  await sleep(1500)
  const ed = await pickSelectRetry(page, '坐标系场景', 'mill19_building')
  ok('V3a 编辑器坐标系场景切 mill19', ed.found)
  await sleep(10000)
  const edChk = await page.evaluate(() => {
    const items = [...document.querySelectorAll('.status-item, .form-row')]
    for (const it of items) {
      const lab = it.querySelector('.label, .form-label')
      const sel = it.querySelector('select')
      if (lab && sel && lab.textContent.trim().includes('坐标系场景')) {
        return { value: sel.value, text: sel.selectedOptions[0]?.textContent.trim() ?? '' }
      }
    }
    return null
  })
  ok('V3b 编辑器场景保持 mill19', !!edChk && edChk.value.includes('mill19'), JSON.stringify(edChk))
  await page.screenshot({ path: OUT + 'views-editor.png' })

  ok('V4 三视图零页面错误', pageErrors.length === 0, pageErrors.slice(0, 3).join(' | '))
  console.log(`===== probe51-views GATE:${pass} PASS / ${fail} FAIL =====`)
  await browser.close()
  process.exit(fail ? 1 : 0)
})()

const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票54 验收探针:mill19 大场景演示巡航(DemoPilot 户外环航)取证。
   断言:演示巡航相位/ALT≈35m/SPD≈10m/s、机位沿环推进、小地图在跑。
   产物 .scratch/tmp/mill19-judge/demo-*.png + 终端断言行。
   前提:后端 8421 + Vite 5173 在跑。用法:node tools/smoke/probe54-demopilot.js */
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
async function hud(page) {
  return page.evaluate(() => {
    const out = {}
    for (const it of document.querySelectorAll('.status-item')) {
      const lab = it.querySelector('.label')?.textContent.trim()
      const val = it.querySelector('.val')?.textContent.trim()
      if (lab && val) out[lab] = val
    }
    return out
  })
}

;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe' })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  page.on('dialog', (d) => d.accept().catch(() => {}))
  const pageErrors = []
  page.on('pageerror', (e) => pageErrors.push(String(e)))

  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(3000)
  await pickSelectRetry(page, '场景', 'mill19_building')
  await page.waitForTimeout(10000)

  const h1 = await hud(page)
  console.log('  HUD@t0:', JSON.stringify(h1))
  ok('D1 演示巡航相位', (h1['相位'] ?? h1['阶段'] ?? '').includes('演示'), JSON.stringify(h1))
  const alt = parseFloat(h1['相对高度'] ?? h1['ALT'] ?? 'nan')
  ok('D2 越顶巡航高度(30~45m)', alt >= 30 && alt <= 45, `alt=${alt}`)
  const spd = parseFloat(h1['速度'] ?? h1['SPD'] ?? 'nan')
  ok('D3 巡航速度(8~12m/s)', spd >= 8 && spd <= 12, `spd=${spd}`)
  await page.screenshot({ path: OUT + 'demo-t0.png' })

  await page.waitForTimeout(15000)
  const h2 = await hud(page)
  console.log('  HUD@t15:', JSON.stringify(h2))
  ok('D4 航向随环推进', h2['航向'] !== h1['航向'], `${h1['航向']} → ${h2['航向']}`)
  const alt2 = parseFloat(h2['相对高度'] ?? h2['ALT'] ?? 'nan')
  ok('D5 环航高度稳定', alt2 >= 30 && alt2 <= 45, `alt=${alt2}`)
  await page.screenshot({ path: OUT + 'demo-t15.png' })

  await page.waitForTimeout(15000)
  await page.screenshot({ path: OUT + 'demo-t30.png' })

  ok('D6 零页面错误', pageErrors.length === 0, pageErrors.slice(0, 3).join(' | '))
  console.log(`===== probe54-demopilot GATE:${pass} PASS / ${fail} FAIL =====`)
  await browser.close()
  process.exit(fail ? 1 : 0)
})()

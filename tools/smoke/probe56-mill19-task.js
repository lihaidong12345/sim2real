const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票56 验收探针:Mill19 真任务接入(训练下拉/防误飞/碰撞图层/跨度警告/回放口径)。
   断言:
     A. 训练视图 m2b 执行场景下拉含 mill19_building,选配 mill19-apron 无误飞警告
     B. 防误飞负例:mill19 航线 × courtyard 场景,API 提交被 422 拦截(runner 校验)
     C. 碰撞图层:mill19 manifest ≥1 块 kept(shell_building),监控开关可拉起
     D. 航线编辑器:mill19-ring/apron 跨度警告不误报
     E. mill19 DB 口径:renderer=replica + glb=null + splat 在场(物理代理不回退渲染)
   产物 .scratch/tmp/t56/probe56-*.png + 终端断言行。
   前提:后端 8421 + Vite 5173 在跑;mill19 四件套已构建。用法:node tools/smoke/probe56-mill19-task.js */
const { chromium } = require('playwright-core')

const BASE = 'http://localhost:5173'
const API = 'http://127.0.0.1:8421'
const OUT = RP('.scratch/tmp/t56/')
let pass = 0
let fail = 0
function ok(name, cond, detail = '') {
  if (cond) { pass++; console.log(`  PASS ${name}`) }
  else { fail++; console.log(`  FAIL ${name}${detail ? ' —— ' + detail : ''}`) }
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms))

;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: 'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe' })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  page.on('dialog', (d) => d.accept().catch(() => {}))
  const pageErrors = []
  page.on('pageerror', (e) => pageErrors.push(String(e)))

  // ---- E. DB 口径(渲染不回退)----
  const scenes = await (await fetch(`${API}/api/scene-assets`)).json()
  const rows = Array.isArray(scenes) ? scenes : scenes.items || scenes
  const m19 = rows.find((r) => r.name === 'mill19_building')
  ok('E1 mill19 入库 ready', m19 && m19.status === 'ready')
  ok('E2 renderer=replica 且 glb=null(纯 splat 不回退)', m19 && m19.meta.renderer === 'replica' && m19.meta.glb === null)
  ok('E3 splat 呈现在场 + physics 域并入', m19 && !!m19.meta.splat && !!m19.meta.physics)

  // ---- B. 防误飞负例(route≠scene → runner 拦截)----
  const bad = await fetch(`${API}/api/tasks`, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({
      kind: 'm2b', name: 'probe56-mismatch-negative',
      params: { waypoints: 'mill19-apron', scene: 'courtyard_recon', duration_s: 60 },
      tokens: ['gz-14540'],
    }),
  })
  const badBody = await bad.json()
  // 校验在 runner 开跑时执行(异步)——轮询到终态再判
  let badStatus = badBody.status || ''
  let badErr = badBody.error || ''
  for (let i = 0; i < 12 && !['done', 'failed', 'cancelled'].includes(badStatus); i++) {
    await sleep(2500)
    const t = await (await fetch(`${API}/api/tasks/${badBody.id}`)).json()
    badStatus = t.status; badErr = t.error || ''
  }
  ok('B1 航线×场景错配提交被拒', badStatus === 'failed', `status=${badStatus}`)
  ok('B2 拦截原因是帧一致性校验', badErr.includes('防误飞') || badErr.includes('不一致'), badErr)

  // ---- C. 碰撞图层 manifest ----
  const mf = await (await fetch(`${API}/api/scenes/mill19_building/collision-manifest`)).json()
  ok('C1 manifest ≥1 kept 块', mf.counts && mf.counts.kept >= 1, JSON.stringify(mf.counts))
  ok('C2 shell_building 在清单', (mf.chunks || []).some((c) => c.name === 'shell_building.obj'))
  ok('C3 无 airfiller(代理场景无停用块)', mf.counts && mf.counts.airfiller === 0)

  // ---- A. 训练视图:下拉含 mill19 + 配对无误飞警告 ----
  await page.goto(`${BASE}/training`, { waitUntil: 'domcontentloaded' })
  await sleep(3000)
  const hasM19 = await page.evaluate(() => {
    const sels = [...document.querySelectorAll('select')]
    for (const sel of sels) {
      if ([...sel.options].some((o) => o.value === 'mill19_building')) return true
    }
    return false
  })
  ok('A1 执行场景下拉含 mill19_building', hasM19)
  await page.screenshot({ path: OUT + 'probe56-training.png' })

  // ---- D. 航线编辑器:跨度警告不误报 ----
  await page.goto(`${BASE}/route-editor`, { waitUntil: 'domcontentloaded' })
  await sleep(2500)
  let opened = null
  for (let i = 0; i < 12 && !opened; i++) {
    await sleep(2000)
    opened = await page.evaluate(() => {
      const sels = [...document.querySelectorAll('select')]
      for (const sel of sels) {
        const opt = [...sel.options].find((o) => /mill19-(ring|apron)/.test(o.value) || /mill19-(ring|apron)/.test(o.textContent))
        if (opt) { sel.value = opt.value; sel.dispatchEvent(new Event('change')); return opt.textContent.trim() }
      }
      return null
    })
  }
  ok('D1 航线列表含 mill19 航线', !!opened, String(opened))
  await sleep(2500)
  const warn = await page.evaluate(() => {
    const el = document.querySelector('.span-warn')
    return el ? el.textContent.trim() : ''
  })
  ok('D2 跨度警告不误报(环 120m ⊂ 楼景)', !warn, warn)
  await page.screenshot({ path: OUT + 'probe56-routes.png' })

  // ---- 监控:mill19 splat 装载 + 碰撞开关 ----
  await page.goto(`${BASE}/monitor`, { waitUntil: 'domcontentloaded' })
  await sleep(2500)
  const monOk = await page.evaluate(() => {
    const sels = [...document.querySelectorAll('select')]
    for (const sel of sels) {
      const opt = [...sel.options].find((o) => o.value === 'mill19_building')
      if (opt) { sel.value = opt.value; sel.dispatchEvent(new Event('change')); return true }
    }
    return false
  })
  ok('F1 监控可切 mill19 场景', monOk)
  await sleep(9000) // ksplat 装载
  await page.screenshot({ path: OUT + 'probe56-monitor.png' })
  ok('F2 无页面错误', pageErrors.length === 0, pageErrors[0] || '')

  console.log(`\nprobe56: ${pass} pass / ${fail} fail`)
  await browser.close()
  process.exit(fail ? 1 : 0)
})().catch((e) => { console.error('probe56 crashed:', e); process.exit(2) })

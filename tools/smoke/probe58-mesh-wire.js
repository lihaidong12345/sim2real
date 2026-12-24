const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票58 验收探针:Mill19 mesh 呈现(从无到有)+ mesh 线框三档(mesh|splat|wireframe)。
   断言:
     A. DB 口径:mill19 glb=/assets/replica/mill19_building.glb + meta.mesh(三变体/splat 默认/
        recenter=false/obb_check 记录) + splat 域原样(regen 天主不被 mesh_build 触碰)
     B. 监控:mill19 装载自动进 splat(默认档);三档循环 splat→mesh→线框;线框档粗/中/细可切
     C. 对位截图:线框=网格三角线叠 splat(三视角,50m 视距三角形可辨判据素材)
     D. mesh/splat 单档截图(档案)
   产物 .scratch/tmp/t58/probe58-*.png + 终端断言行。
   前提:后端 8421 + Vite 5173 在跑;visual.glb 已构建(mill19_mesh_build.py 两段)。
   用法:node tools/smoke/probe58-mesh-wire.js */
const { chromium } = require('playwright-core')

const BASE = 'http://localhost:5173'
const API = 'http://127.0.0.1'
const API_PORT = '8421'
const OUT = RP('.scratch/tmp/t58/')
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

  // ---- A. DB 口径 ----
  const scenes = await (await fetch(`${API}:${API_PORT}/api/scene-assets`)).json()
  const rows = Array.isArray(scenes) ? scenes : scenes.items || scenes
  const m19 = rows.find((r) => r.name === 'mill19_building')
  ok('A1 mill19 ready 且 glb 指向 public 副本', m19 && m19.status === 'ready' && m19.meta.glb === '/assets/replica/mill19_building.glb', JSON.stringify(m19 && m19.meta.glb))
  const mesh = m19 && m19.meta.mesh
  ok('A2 meta.mesh 三变体且命名正确', !!mesh && JSON.stringify((mesh.variants || []).map((v) => v.name)) === JSON.stringify(['variant_coarse', 'variant_mid', 'variant_fine']), JSON.stringify(mesh && mesh.variants))
  ok('A3 splat 默认档 + 不重定心', !!mesh && mesh.present && mesh.present.default === 'splat' && mesh.present.recenter === false, JSON.stringify(mesh && mesh.present))
  ok('A4 obb_check 已记录(框架级非错位)', !!mesh && mesh.obb_check && mesh.obb_check.frame_error_suspect === false && mesh.obb_check.worst_abs_m <= 15, JSON.stringify(mesh && mesh.obb_check && mesh.obb_check.worst_abs_m))
  ok('A5 splat 域原样(align/physics/flight 不被 mesh_build 触碰)', m19 && !!m19.meta.splat && !!m19.meta.splat.align && !!m19.meta.physics && !!m19.meta.flight)

  // ---- B/C/D. 监控三档 + 截图 ----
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
  ok('B1 监控可切 mill19 场景', monOk)
  await sleep(11000) // ksplat 后台装载(自动进 splat)

  const presentLabel = () => page.evaluate(() => {
    const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('呈现：'))
    return btn ? btn.textContent.trim() : ''
  })
  const lbl0 = await presentLabel()
  ok('B2 装载后默认 splat(票58 拍板不回退)', lbl0.includes('splat'), lbl0)
  await page.screenshot({ path: OUT + 'probe58-splat.png' })

  // 三档循环:splat→mesh
  await page.evaluate(() => {
    const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('呈现：'))
    btn?.click()
  })
  await sleep(2500)
  ok('B3 切 mesh 档', (await presentLabel()).includes('mesh'), await presentLabel())
  await page.screenshot({ path: OUT + 'probe58-mesh.png' })

  // mesh→线框
  await page.evaluate(() => {
    const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('呈现：'))
    btn?.click()
  })
  await sleep(2500)
  const lblWire = await presentLabel()
  ok('B4 切线框档', lblWire.includes('线框'), lblWire)
  const segOk = await page.evaluate(() => {
    const seg = document.querySelector('.status-item .seg-switch')
    if (!seg) return null
    const labels = [...seg.querySelectorAll('button')].map((b) => b.textContent.trim())
    return labels.join(',')
  })
  ok('B5 线框变体粗/中/细可切', segOk === '粗,中,细', String(segOk))

  // ---- C. 线框三视角(50m 视距判据素材;楼心取自 __platDebug.bbox) ----
  const bbox = await page.evaluate(() => window.__platDebug?.bbox ?? null)
  ok('C0 platDebug bbox 在场', !!bbox && !!bbox.min)
  if (bbox) {
    const cx = (bbox.min.x + bbox.max.x) / 2
    const cy = (bbox.min.y + bbox.max.y) / 2
    const cz = (bbox.min.z + bbox.max.z) / 2
    const span = Math.max(bbox.size.x, bbox.size.z)
    // 50m 视距=距墙面 50m(楼半宽 ~27m → 距楼心 ~77m;票58 判据口径)
    const views = [
      { name: 'wire-50m-side', pos: [cx + 20, cy + 12, cz + 77], tgt: [cx + 20, cy + 12, cz] },
      { name: 'wire-50m-corner', pos: [cx + 55, cy + 30, cz + 55], tgt: [cx, cy + 8, cz] },
      { name: 'wire-overview', pos: [cx + span * 0.35, cy + span * 0.28, cz + span * 0.35], tgt: [cx, cy, cz] },
    ]
    for (const v of views) {
      await page.evaluate(([p, t]) => {
        const dbg = window.__platDebug
        const cam = dbg.view.camera.value
        const ctl = dbg.view.controls.value
        ctl.target.set(t[0], t[1], t[2])
        cam.position.set(p[0], p[1], p[2])
        ctl.update()
      }, [v.pos, v.tgt])
      await sleep(1200)
      await page.screenshot({ path: OUT + `probe58-${v.name}.png` })
      console.log(`  shot probe58-${v.name}.png`)
    }
    // 粗档对比(30k 面:远景/可辨度参照)
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.seg-switch button')].find((b) => b.textContent.trim() === '粗')
      btn?.click()
    })
    await sleep(1500)
    await page.screenshot({ path: OUT + 'probe58-wire-coarse-50m.png' })
    console.log('  shot probe58-wire-coarse-50m.png')
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.seg-switch button')].find((b) => b.textContent.trim() === '中')
      btn?.click()
    })
    ok('C1 线框三视角+粗档对比截图落盘', true)
  }

  ok('D1 无页面错误', pageErrors.length === 0, pageErrors[0] || '')

  console.log(`\nprobe58: ${pass} pass / ${fail} fail`)
  await browser.close()
  process.exit(fail ? 1 : 0)
})().catch((e) => { console.error('probe58 crashed:', e); process.exit(2) })

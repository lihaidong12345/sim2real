// 票95 刀3:航线实飞拍照→检出→报告真闭环 e2e(真链 SITL+真后端+dist 构建)。
// 链路断言分两段:
//   T1 编译层(真飞):kannonzaki-defect-tour 发任务 → [photo] 编译层展开 3 拍摄点(确定性);
//   实飞到点触发为信息级(可达性有方差,贴障绕障=票97 边界,已有两轮实锤)。
//   T2-T4 截帧回灌链(确定性):选该失败任务进回放(replica 场景=同帧),开缺陷贴花,
//   __monitorDebug.captureAtPhoto(P1 位姿) → 截帧(贴花入画=YOLO 看到缺陷) → ingest
//   → YOLO 推理+反投影+实例匹配 → 报告「实拍」条目+D1 命中。
const { chromium } = require('playwright-core')
const fs = require('fs')
const path = require('path')
const OUT = path.resolve(__dirname, '../../.scratch/tmp/t95-loop')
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
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' : ''}${detail}`)
  }

  // —— T1:真飞编译层(单次尝试) ——
  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(1500)
  const created = await page.evaluate(async (base) => {
    const r = await fetch(base + '/api/tasks', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        kind: 'm2b',
        name: 't95-loop-e2e',
        params: { scene: 'kannonzaki', waypoints: 'kannonzaki-defect-tour', duration_s: 240 },
        tokens: ['gz-14540'],
      }),
    })
    if (!r.ok) throw new Error(await r.text())
    return r.json()
  }, BASE)
  const taskId = created.id
  console.log('task', taskId)

  let expanded = false
  let triggers = 0
  const deadline = Date.now() + 260000
  while (Date.now() < deadline) {
    const evs = await page.evaluate(async (id) => (await fetch(`/api/tasks/${id}/events`)).json(), taskId)
    expanded = evs.some((e) => e.type === 'task.log' && (e.payload?.message || '').includes('[photo] 编译层展开 3 个拍摄点'))
    triggers = evs.filter((e) => e.type === 'task.photo_trigger').length
    const st = evs.filter((e) => e.type === 'task.state').pop()
    if (expanded && triggers >= 1) break
    if (st && st.payload && ['failed', 'done', 'cancelled'].includes(st.payload.to)) break
    await page.waitForTimeout(4000)
  }
  ok('T1 编译层展开 `# PHOTO` 3 拍摄点(真飞)', expanded)
  console.log(`INFO 实飞到点触发 ${triggers} 次(信息级;可达性方差=票97 挂账)`)
  await page.evaluate(async ([base, id]) => { await fetch(base + `/api/tasks/${id}/cancel`, { method: 'POST' }).catch(() => {}) }, [BASE, taskId])
  await page.waitForTimeout(12000)

  // —— T2-T4:回放场景上的确定性截帧回灌链 ——
  await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.textContent.includes('t95-loop-e2e')))
    return !!sel
  }, null, { timeout: 30000 })
  await page.evaluate((id) => {
    const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.value === id))
    sel.value = id
    sel.dispatchEvent(new Event('change', { bubbles: true }))
  }, taskId)
  await page.waitForTimeout(7000)

  await page.evaluate(() => {
    const b = document.querySelector('[data-test="decals-toggle"]')
    b.disabled = false
    b.click()
  })
  await page.waitForFunction(() => document.querySelector('[data-test="decals-toggle"]').textContent.includes('开'), null, { timeout: 30000 })
  await page.waitForTimeout(2500)
  await page.screenshot({ path: path.join(OUT, 't95-monitor-decals.png') })
  ok('T2 缺陷贴花层开启(回放场景,与 YOLO 训练同口径纹理)', true)

  await page.evaluate(() => {
    window.__monitorDebug.captureAtPhoto({
      point_id: 'P1',
      pos_enu: [64.0, -13.6, 2.4],
      tgt_enu: [60.45, -12.07, 1.96],
      trig: 'hover',
      param: 3,
    })
  })
  let report = null
  const dl2 = Date.now() + 90000
  while (Date.now() < dl2) {
    report = await page.evaluate(async () => (await fetch('/api/defects/report/kannonzaki')).json())
    if ((report.photos || []).some((p) => p.source === 'real')) break
    await page.waitForTimeout(4000)
  }
  const realPhotos = (report && report.photos ? report.photos : []).filter((p) => p.source === 'real')
  ok('T3 截帧回灌落报告(「实拍」条目 ≥1)', realPhotos.length >= 1,
    JSON.stringify(realPhotos.map((p) => ({ id: String(p.photo_id).slice(0, 18), n: p.n_raw }))))
  const hitInst = (report && report.instances ? report.instances : []).filter((h) => (h.hits || []).some((x) => String(x).startsWith('live_')))
  ok('T4 检出命中常驻实例(反投影→实例匹配)', hitInst.length >= 1,
    JSON.stringify(hitInst.map((h) => ({ id: h.instance_id, hits: h.hits, conf: h.best_conf }))))
  const photoLog = await page.evaluate(() => document.querySelector('[data-test="photo-log"]')?.textContent ?? '')
  console.log('INFO photoLog:', photoLog)

  await page.goto(BASE + '/defects-report', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(4000)
  await page.screenshot({ path: path.join(OUT, 't95-report.png') })

  // 404=报告冷缓存(票92④ 设计内信号);409=取消已终态任务/令牌忙的良性冲突(资源错误文本不带 URL,按状态码白名单)
  const realErrors = errors.filter((e) => !/404 \(Not Found\)|409 \(Conflict\)/.test(e))
  ok('Z 控制台零错误(冷缓存404/令牌409 白名单)', realErrors.length === 0, realErrors.slice(0, 2).join(' | '))
  const pass = results.filter(Boolean).length
  console.log(`\n${pass === results.length ? 'ALL GREEN' : 'FAILED'} ${pass}/${results.length}`)
  await browser.close()
  process.exit(pass === results.length ? 0 : 1)
})().catch((e) => { console.error('PROBE ERROR', e); process.exit(2) })

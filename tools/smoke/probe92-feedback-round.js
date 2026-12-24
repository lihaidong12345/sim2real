// 票92 用户反馈轮冒烟:真后端(dist 构建,6 断言组)。
// B 航线编辑器(kannonzaki-defect-tour):节点/代理结构 + 观察点 fly-to + 点面加点 + 拾取目标 + yaw 把手 + 键盘微调
// M 训练监控:yolo 任务双视口 stage 隐藏,无人机任务恢复
// R 缺陷报告:检出缓存空(后端刚重启)自动重跑检出 → 报告落表
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t92/'
const BASE = 'http://127.0.0.1:8421'

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1720, height: 1080 } })
  const errors = []
  const notFound = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  page.on('response', (r) => { if (r.status() === 404) notFound.push(r.url()) })
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }
  // 票92:状态翻转按钮(点了就变文案)用 DOM click——playwright click 遇文案变化会重试=二次点击
  const domClick = (matcher) => page.evaluate((m) => {
    const el = [...document.querySelectorAll('button')].find((x) => m.test(x.textContent || ''))
    if (!el) return false
    el.click()
    return true
  }, matcher)

  /* —— B 航线编辑器 —— */
  await page.goto(BASE + '/route-editor', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__routeDebug, null, { timeout: 30000 })
  // B1 打开 kannonzaki-defect-tour(坐标系场景=kannonzaki,观察点 5,拍摄点 3)
  // 注:overlay 节点(锥/代理)只在 3D 模式构建(rebuildOverlay 有 mode3d 守卫),此处先断数据层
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
    window.__routeDebug.route.wps.length === 11 &&
    window.__routeDebug.route.photos.length === 3, null, { timeout: 90000 })
  const counts = await page.evaluate(() => ({
    vp: window.__routeDebug.viewpoints.length,
    ph: window.__routeDebug.route.photos.length,
    wp: window.__routeDebug.route.wps.length,
  }))
  ok('B1 航线打开:11 航点/3 拍摄点/5 观察点', counts.wp === 11 && counts.ph === 3 && counts.vp === 5, JSON.stringify(counts))

  // B2 3D 模式 + 观察点 fly-to + 点面加点(点击模型面落点,面高+1.5)
  await page.getByRole('button', { name: '3D 预览' }).click()
  await page.waitForFunction(() =>
    window.__routeDebug.wpProxies?.length === 11 &&
    window.__routeDebug.phProxies?.length === 3 &&
    window.__routeDebug.tgtMarks?.length === 3, null, { timeout: 30000 })
  const counts3d = await page.evaluate(() => ({
    ph: window.__routeDebug.phMeshes.length,
    wp: window.__routeDebug.wpProxies.length,
    tgt: window.__routeDebug.tgtMarks.length,
    aim: window.__routeDebug.aimHandles.length,
  }))
  ok('B1b 3D overlay:代理 11+3/TGT 十字 3/把手 0(全 TGT 态)', counts3d.wp === 11 && counts3d.ph === 3 && counts3d.tgt === 3 && counts3d.aim === 0, JSON.stringify(counts3d))
  await page.locator('.vp-btn').first().click() // 1 号观察点 砖隧道入口 fly-to
  await page.waitForTimeout(1600) // tween 0.9s
  await domClick(/点面加点/)
  const nWpBefore = await page.evaluate(() => window.__routeDebug.route.wps.length)
  const box = await page.locator('.preview3d').boundingBox()
  await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2)
  await page.mouse.down()
  await page.mouse.up()
  await page.waitForTimeout(400)
  const added = await page.evaluate(() => {
    const w = window.__routeDebug.route.wps
    return { n: w.length, last: w[w.length - 1] }
  })
  ok('B2 点面加点:模型面落航点(面高+1.5m)', added.n === nWpBefore + 1 && added.last.z >= 1.5 && added.last.z < 12,
    `wp ${nWpBefore}→${added.n} 新点=(${added.last.x},${added.last.y},${added.last.z})`)
  await domClick(/点面加点中/) // 关闭
  await page.screenshot({ path: OUT + '92-editor-3d.png' })

  // B3 拾取目标:P1 选中 → D1 投影到屏幕 → 点它 → TGT≈D1(60.45,-12.07,1.96)
  // (中心射线指向隧道纵深而非 D1——拾取语义=点哪指哪,断言用 D1 屏幕坐标)
  await page.evaluate(() => window.__routeDebug.selectPhoto('P1'))
  const dpt = await page.evaluate(() => {
    const cv = document.querySelector('.preview3d canvas')
    cv.scrollIntoView({ block: 'center' })
    const ndc = window.__routeDebug.worldToScreen(60.45, 1.96, 12.07)
    const r = cv.getBoundingClientRect()
    return { x: r.x + (ndc[0] + 1) / 2 * r.width, y: r.y + (1 - ndc[1]) / 2 * r.height, onscreen: Math.abs(ndc[0]) < 1 && Math.abs(ndc[1]) < 1 }
  })
  await domClick(/拾取目标/)
  await page.mouse.click(dpt.x, dpt.y)
  await page.waitForTimeout(300)
  const aim = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P1').aim)
  const dD1 = Math.hypot(aim.x - 60.45, aim.y - -12.07, aim.z - 1.96)
  ok('B3 朝向拾取:点 D1 屏幕→TGT 落在 D1 附近(≤3m)', dpt.onscreen && aim.mode === 'tgt' && dD1 <= 3,
    `点击@(${dpt.x | 0},${dpt.y | 0}) TGT=(${aim.x},${aim.y},${aim.z}) 距D1=${dD1.toFixed(2)}m`)

  // B4 yaw 把手:切手动朝向 → 把手出现;把手投影到屏幕坐标后拖拽(增量)断言
  // 先拉回全景:B3 拾取后相机停在 VP1 机位=P1 机位本体,把手(机位前 5m)贴脸投影会爆
  await page.evaluate(() => window.__routeDebug.fitCameraToPlanning())
  await page.waitForTimeout(400)
  await page.evaluate(() => {
    const panels = [...document.querySelectorAll('.config-section')]
    const aimSel = panels.map((p) => p.querySelector('select')).filter(Boolean).find((s) => [...s.options].some((o) => o.value === 'yaw'))
    aimSel.value = 'yaw'
    aimSel.dispatchEvent(new Event('change', { bubbles: true }))
  })
  await page.waitForFunction(() => window.__routeDebug.aimHandles.length === 1, null, { timeout: 5000 })
  const yawBefore = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P1').aim.yaw)
  // 把手世界坐标 → NDC(app 侧 project) → 画布像素;先滚动画布入视(mouse 是视口坐标)
  const hpt = await page.evaluate(() => {
    const cv = document.querySelector('.preview3d canvas')
    cv.scrollIntoView({ block: 'center' })
    const p = window.__routeDebug.aimHandles[0].position
    const ndc = window.__routeDebug.worldToScreen(p.x, p.y, p.z)
    const r = cv.getBoundingClientRect()
    return { x: r.x + (ndc[0] + 1) / 2 * r.width, y: r.y + (1 - ndc[1]) / 2 * r.height }
  })
  const cbox = await page.locator('.preview3d canvas').boundingBox()
  await page.mouse.move(hpt.x, hpt.y)
  await page.mouse.down()
  await page.mouse.move(hpt.x + 120, hpt.y, { steps: 5 })
  await page.mouse.up()
  await page.waitForTimeout(300)
  const yawAfter = await page.evaluate(() => window.__routeDebug.route.photos.find((p) => p.id === 'P1').aim.yaw)
  ok('B4 朝向把手:拖拽 120px → yaw 增 ~48°', Math.abs(yawAfter - yawBefore) >= 40,
    `yaw ${yawBefore}→${yawAfter} 把手@(${hpt.x.toFixed(0)},${hpt.y.toFixed(0)}) 画布@${cbox.x.toFixed(0)},${cbox.y.toFixed(0)}`)

  // B5 键盘微调:取消拍摄点选中 → 选 WP0 → ArrowRight +0.5m,Shift+ArrowUp +2m(北)
  await page.evaluate(() => {
    window.__routeDebug.selectPhoto('')
    window.__routeDebug.select(0)
  })
  const wp0 = await page.evaluate(() => window.__routeDebug.route.wps[0])
  await page.keyboard.press('ArrowRight')
  await page.keyboard.press('Shift+ArrowUp')
  const wp0b = await page.evaluate(() => window.__routeDebug.route.wps[0])
  ok('B5 方向键微调:+东0.5 +北2(Shift×4)',
    Math.abs(wp0b.x - wp0.x - 0.5) < 0.01 && Math.abs(wp0b.y - wp0.y - 2) < 0.01,
    `(${wp0.x},${wp0.y})→(${wp0b.x},${wp0b.y})`)

  /* —— M 训练监控:yolo 任务隐藏双视口 —— */
  const yoloTask = await page.evaluate(async () => {
    const r = await fetch('/api/tasks?limit=200')
    const tasks = await r.json()
    return (tasks.filter((t) => t.kind === 'yolo_finetune').at(-1) || {}).id ?? ''
  })
  if (yoloTask) {
    await page.goto(`${BASE}/monitor?task=${yoloTask}`, { waitUntil: 'domcontentloaded' })
    await page.waitForSelector('.status-bar select.form-input', { timeout: 30000 })
    await page.waitForTimeout(2500) // 任务级联+面板挂载
    const yoloState = await page.evaluate(() => {
      const stage = document.querySelector('.panel.stage')
      return {
        hidden: !stage || getComputedStyle(stage).display === 'none' || stage.offsetHeight === 0,
        yoloPanel: !!document.querySelector('.panel .router-link-active') || document.body.innerText.includes('YOLO 微调遥测'),
      }
    })
    ok('M1 yolo 任务:双视口 stage 隐藏+YOLO 面板在场', yoloState.hidden && yoloState.yoloPanel, JSON.stringify(yoloState))
    // 切回无人机任务 → stage 恢复
    await page.evaluate(() => {
      const sel = document.querySelector('.status-bar select.form-input')
      const drone = [...sel.options].find((o) => o.value && !o.textContent.includes('yolo'))
      sel.value = drone.value
      sel.dispatchEvent(new Event('change', { bubbles: true }))
    })
    await page.waitForTimeout(2000)
    const droneState = await page.evaluate(() => {
      const stage = document.querySelector('.panel.stage')
      return stage ? stage.offsetHeight > 100 : false
    })
    ok('M2 无人机任务:双视口 stage 恢复', droneState)
    await page.screenshot({ path: OUT + '92-monitor-drone.png' })
  } else {
    ok('M1 yolo 任务(无 yolo 任务,跳过)', true, 'no yolo task')
    ok('M2 无人机任务恢复(跳过)', true)
  }

  /* —— R 缺陷报告:缓存空自动重跑检出 —— */
  await page.goto(BASE + '/defects-report', { waitUntil: 'domcontentloaded' })
  // 后端刚重启缓存必空 → 页面自动 detect → 报告表出现(模型加载+3 图推理,给足 120s)
  await page.waitForSelector('.report-table', { timeout: 120000 })
  const rep = await page.evaluate(() => document.body.innerText.slice(0, 600))
  const hasP = /P1|P2|P3/.test(rep)
  ok('R1 缺陷报告:缓存空自动检出→报告落表(P1/P2/P3)', hasP, rep.slice(0, 120).replace(/\n/g, ' '))
  await page.screenshot({ path: OUT + '92-report.png', fullPage: true })

  ok('Z 控制台零错误', errors.length === 0, errors.slice(0, 3).join(' | '))
  if (notFound.length) console.log('404 URLs:', [...new Set(notFound)].slice(0, 5).join(' , '))
  await browser.close()
  console.log(results.every(Boolean) ? 'ALL GREEN' : 'HAS FAIL')
  process.exit(results.every(Boolean) ? 0 : 1)
})().catch((e) => {
  console.error('PROBE ERROR', e)
  process.exit(2)
})

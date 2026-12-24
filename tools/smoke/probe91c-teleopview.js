// 票91 刀4 遥测视图冒烟(无 SITL,REST 全 mock——真 /api/teleop/start 会拉真链,首版踩过):
// /drone-teleop 装载 → 1k 降载档 glb 命中(kannonzaki_1k.glb 200,64MB 默认档不拉)→ 同帧取像
// 非纯色(场景真出图)→ mock WS 推 state(围栏矩形透传+HUD 节流落地)→ 0 控制台错误。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t91/'
const SESSION = { status: 'running', robot: 'x500', port: 14740, policy: 'manual/VelocityNedYaw', started_at: Date.now() / 1000, pid: 12345, scene: 'kannonzaki', fence: 125.9 }
const IDLE = { status: 'idle', robot: null, port: 14740, policy: null, started_at: null, pid: null }

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1440, height: 900 } })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  const results = []
  const ok = (name, pass, detail = '') => {
    results.push(pass)
    console.log(`${pass ? 'PASS' : 'FAIL'} ${name}${detail ? ' — ' + detail : ''}`)
  }

  const glbHits = []
  page.on('response', (r) => {
    if (r.url().includes('kannonzaki')) glbHits.push(`${r.url().split('/').pop()}:${r.status()}`)
  })
  // REST mock:遥测会话端点全 mock(真 start 会拉 SITL 链)
  await page.route('**/api/teleop/status', (r) => r.fulfill({ json: IDLE }))
  await page.route('**/api/teleop/start', (r) => r.fulfill({ json: SESSION }))
  await page.route('**/api/teleop/stop', (r) => r.fulfill({ json: IDLE }))
  // WS mock:state 帧带围栏矩形(须 goto 前注册,实测 goto 后注册拦截不生效)
  await page.routeWebSocket(/\/ws\/control/, (ws) => {
    let i = 0
    ws.onMessage(() => {
      i++
      const x = 56 + i * 0.1
      ws.send(JSON.stringify({ type: 'state', state: {
        x, y: -10, z: 2 + i * 0.05, vx: 0.1, vy: 0, vz: 0,
        quat: [1, 0, 0, 0], fsm: 'ENGAGED', armed: true,
        manual_cmd: [0, 0, 0, 0], watchdog_zeroed: false, fence_hit: false,
        fence: 125.9, fence_box: { n: [-19.5, 39.5], e: [-125.9, 13.9] },
        spawn_enu: [56, -10, 0.3],
      } }))
    })
  })

  await page.goto('http://127.0.0.1:8421/drone-teleop?scene=kannonzaki', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p94, null, { timeout: 20000 })
  // 等 glb 网络静止(1k 档 50MB 本地秒级)
  await page.waitForTimeout(6000)
  const hit1k = glbHits.some((h) => h.startsWith('kannonzaki_1k.glb:200'))
  const hit4k = glbHits.some((h) => h.startsWith('kannonzaki.glb:200'))
  ok('A1 遥测降载档(1k 命中 200,4k 默认档不拉)', hit1k && !hit4k, glbHits.join(' '))

  // A2 同帧取像非纯色(preserveDrawingBuffer 关闭,须同任务 render+读)
  const px = await page.evaluate(() => {
    const g = window.__p94.gl()
    if (!g) return null
    g.renderer.render(g.scene, g.camera)
    const c = g.renderer.domElement
    const t = document.createElement('canvas')
    t.width = 64; t.height = 36
    const ctx = t.getContext('2d')
    ctx.drawImage(c, 0, 0, 64, 36)
    const d = ctx.getImageData(0, 0, 64, 36).data
    const uniq = new Set()
    for (let i = 0; i < d.length; i += 40) uniq.add(`${d[i] >> 4},${d[i + 1] >> 4},${d[i + 2] >> 4}`)
    return uniq.size
  })
  ok('A2 画布渲染非纯色(场景出图)', px !== null && px > 3, `uniq=${px}`)
  await page.screenshot({ path: OUT + '03-teleop-1k.png' })

  // A3 mock WS 已在 goto 前注册;此处只进会话
  await page.evaluate(() => window.__p94.enter())
  await page.waitForTimeout(4000)
  const st = await page.evaluate(() => ({ last: window.__p94.lastState(), frames: window.__p94.frames() }))
  ok('A3 mock state 驱动(lastState 落地+围栏矩形透传)', !!st.last && st.frames > 0 && st.last.fence_box?.e?.[1] === 13.9,
    `frames=${st.frames} fsm=${st.last?.fsm} fence_box=${JSON.stringify(st.last?.fence_box)}`)
  await page.screenshot({ path: OUT + '04-teleop-state.png' })
  await page.evaluate(() => window.__p94.exit())

  console.log('[91c] 控制台错误数:', errors.length, errors.slice(0, 5))
  await browser.close()
  const allPass = results.every(Boolean) && errors.length === 0
  console.log(`===== probe91c GATE:${results.filter(Boolean).length}/${results.length} PASS =====`)
  if (!allPass) process.exit(1)
  console.log('[91c] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

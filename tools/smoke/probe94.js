// 票94 无人机手柄遥操作冒烟:真实 app 视图 /drone-teleop(dist 构建),REST+WS 全 mock
// (码+stub 先行拍板:SITL 真机 e2e 由用户在场时跑;本探针钉视图/信道/三相机/拍照/录制/HUD)
// mock 信道:REST /api/teleop/*(idle/running)+ routeWebSocket /ws/control(下行合成 state 帧
// 30Hz 环飞位姿,上行 cmd 帧记录+mode 帧 ack)——与 DroneSession/mavsdk_io 协议同形。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t94/'
const URL = 'http://127.0.0.1:8421/drone-teleop'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  page.on('console', (m) => {
    if (m.type() === 'error') errors.push(m.text())
  })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))

  // REST mock
  const SESSION = { status: 'running', robot: 'x500', port: 14740, policy: 'manual/VelocityNedYaw',
    started_at: 1, renewals: 0, pid: null, scene: 'kannonzaki', fence: 30.0, fsm: 'ENGAGED' }
  const IDLE = { status: 'idle', robot: null, port: 14740, policy: null, started_at: null, renewals: 0, pid: null }
  await page.route('**/api/teleop/status', (r) => r.fulfill({ json: IDLE }))
  await page.route('**/api/teleop/start', (r) => r.fulfill({ json: SESSION }))
  await page.route('**/api/teleop/stop', (r) => r.fulfill({ json: IDLE }))

  // WS mock:合成 state 帧(绕圈爬升),记录 cmd/mode
  const seen = { cmds: [], modes: [] }
  await page.routeWebSocket('**/ws/control', (ws) => {
    const server = ws // 全 mock:WSRoute 自身即服务端(不连真后端,后端会话恒 idle 会拒)
    let t = 0
    let lastCmd = { vx: 0, vy: 0, vz: 0, wyaw: 0 }
    const timer = setInterval(() => {
      t += 0.033
      const ang = t * 0.4
      // 后端信封同形:{"type":"state","state":{...}}(ws_control 层嵌套下发)
      server.send(JSON.stringify({ type: 'state', state: {
        t: +t.toFixed(3), fsm: seen.modes.at(-1) === 'manual' ? 'MANUAL' : 'ENGAGED',
        x: +(Math.cos(ang) * 20).toFixed(2), y: +(Math.sin(ang) * 20).toFixed(2), z: 8,
        vx: 0.5, vy: 0, vz: 0, quat: [1, 0, 0, 0],
        cmd_vx: lastCmd.vx, cmd_vy: lastCmd.vy, cmd_vz: lastCmd.vz, cmd_wyaw: lastCmd.wyaw,
        manual_cmd: [lastCmd.vx, lastCmd.vy, lastCmd.vz, lastCmd.wyaw],
        watchdog_zeroed: false, fence_hit: false, fence: 30,
      } }))
    }, 33)
    ws.onMessage((msg) => {
      try {
        const pkt = JSON.parse(msg)
        if (pkt.type === 'cmd') { seen.cmds.push(pkt); lastCmd = pkt }
        if (pkt.type === 'mode') {
          seen.modes.push(pkt.on ? 'manual' : 'auto')
          server.send(JSON.stringify({ type: 'mode', ok: true, reason: null }))
        }
        if (pkt.type === 'exit') clearInterval(timer)
      } catch { /* 非 JSON */ }
    })
  })

  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p94 && window.__p94.canvasCss(), null, { timeout: 30000 })
  await page.waitForTimeout(800)
  await page.screenshot({ path: OUT + '01-idle.png' })
  console.log('[94] 视图装载:', 'OK')

  // 进入会话(mock 拉起)→ WS 连 → state 帧流(实况 3D 数据源)
  await page.evaluate(() => window.__p94.enter())
  await page.waitForFunction(() => window.__p94.session().status === 'running', null, { timeout: 15000 })
  await page.waitForFunction(() => window.__p94.ws() && window.__p94.frames() > 5, null, { timeout: 15000 })
  const st0 = await page.evaluate(() => window.__p94.lastState())
  console.log('[94] 会话+帧流断言(quat/fsm/围栏):',
    Array.isArray(st0.quat) && st0.quat.length === 4 && st0.fsm && st0.fence === 30 ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '02-running.png' })

  // MANUAL 接管:mode 帧→ack→模式 chip 变
  await page.evaluate(() => window.__p94.manual())
  await page.waitForFunction(() => window.__p94.fsm() === 'MANUAL', null, { timeout: 5000 })
  console.log('[94] MANUAL 接管断言(mode 帧+ack):', 'OK')

  // 键盘驱动:Q 升降 → 转发的 cmd 帧含 vz>0;W 前进 → vx>0
  await page.keyboard.down('KeyQ')
  await page.waitForFunction(() => (window.__p94.lastState()?.cmd_vz ?? 0) > 0.2, null, { timeout: 8000 })
  await page.keyboard.up('KeyQ')
  await page.keyboard.down('KeyW')
  await page.waitForFunction(() => (window.__p94.lastState()?.cmd_vx ?? 0) > 0.2, null, { timeout: 8000 })
  await page.keyboard.up('KeyW')
  const vzOk = seen.cmds.some((c) => c.vz > 0.2)
  const vxOk = seen.cmds.some((c) => c.vx > 0.2)
  console.log('[94] 键盘驱动断言(Q=vz/W=vx 到达 WS):', vzOk && vxOk ? 'OK' : `FAIL(vz=${vzOk},vx=${vxOk})`)

  // 三相机切换(82 定案):追尾→FPV→环绕 + 环绕拖拽/滚轮不炸
  await page.evaluate(() => window.__p94.setCam('fpv'))
  await page.waitForTimeout(200)
  const c1 = await page.evaluate(() => window.__p94.cam())
  await page.click('.hud-bl button:has-text("环绕")')
  await page.waitForTimeout(200)
  const c2 = await page.evaluate(() => window.__p94.cam())
  await page.mouse.move(800, 450)
  await page.mouse.down()
  await page.mouse.move(900, 500, { steps: 4 })
  await page.mouse.up()
  await page.mouse.wheel(0, 240)
  await page.waitForTimeout(300)
  console.log('[94] 三相机断言:', c1 === 'fpv' && c2 === 'orbit' ? 'OK' : `FAIL(${c1}/${c2})`)
  await page.screenshot({ path: OUT + '03-orbit.png' })

  // 拍照(机载云台语义):toBlob 出图+计数;录制→帧数增长→导出
  await page.evaluate(() => window.__p94.photo())
  await page.waitForTimeout(400)
  const ops1 = await page.evaluate(() => window.__p94.ops())
  await page.evaluate(() => window.__p94.rec())
  await page.waitForTimeout(700)
  const ops2 = await page.evaluate(() => window.__p94.ops())
  await page.evaluate(() => window.__p94.rec())
  const recOk = ops2.recFrames > ops1.recFrames && ops2.recFrames > 5
  console.log('[94] 拍照断言:', ops1.photo >= 1 ? 'OK' : 'FAIL', '| 录制断言(帧数增长):', recOk ? 'OK' : `FAIL(${JSON.stringify(ops2)})`)

  // 交还自动+一键退出
  await page.evaluate(() => window.__p94.manual())
  await page.waitForFunction(() => window.__p94.fsm() === 'ENGAGED', null, { timeout: 5000 })
  await page.evaluate(() => window.__p94.exit())
  await page.waitForFunction(() => window.__p94.session().status === 'idle' && !window.__p94.ws(), null, { timeout: 15000 })
  console.log('[94] 交还+退出断言(idle+WS 断):', 'OK')

  console.log('[94] 控制台错误数:', errors.length, errors.slice(0, 5))

  // DPR 1.25 回归:canvas CSS = 容器(票82 教训)
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.route('**/api/teleop/status', (r) => r.fulfill({ json: IDLE }))
  await p2.goto(URL, { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => window.__p94 && window.__p94.canvasCss(), null, { timeout: 30000 })
  await p2.waitForTimeout(1200)
  const dims = await p2.evaluate(() => window.__p94.canvasCss())
  const sizeOK = !!dims && Math.abs(dims.w - dims.cw) < 3 && Math.abs(dims.h - dims.ch) < 3
  console.log('[94] DPR1.25 画布=容器断言:', JSON.stringify(dims), sizeOK ? 'OK' : 'FAIL')
  await p2.screenshot({ path: OUT + '04-dpr125.png' })
  await ctx.close()

  await browser.close()
  const ok = st0 && Array.isArray(st0.quat) && vzOk && vxOk && c1 === 'fpv' && c2 === 'orbit' &&
    ops1.photo >= 1 && recOk && sizeOK && errors.length === 0
  if (!ok) process.exit(1)
  console.log('[94] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

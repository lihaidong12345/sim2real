// 票89 狗端手柄遥操作冒烟:真实 app 视图 /dog-teleop(dist 构建)+真链路 e2e
// 进入会话(后端拉起 gateway_velocity 子进程+部署 m4_vel_b2_v1)→ state 帧流(实况 3D)
// → 键盘兜底驱动 cmd_vx>0(真 MuJoCo 行走)→ 松开回零(双层看门狗)→ 转向 → FPS/Mode2 切换
// → 退出会话(WS 断+进程收) + DPR1.25 画布=容器回归 + 截图 → .scratch/tmp/t89/
// 前置:后端 8421(新代码)+ dist 新构建 + code/.venv(mujoco) + m4_vel_b2_v1/policy.npz
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t89/'
const URL = 'http://127.0.0.1:8421/dog-teleop'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  const infos = []
  page.on('console', (m) => {
    if (m.type() === 'error') errors.push(m.text())
    if (m.type() === 'info') infos.push(m.text())
  })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))

  // 会话卫生:上轮崩溃可能残留 running 会话(enter() 幂等早退=永不连 WS)→ 起手先停
  try {
    const st = await fetch('http://127.0.0.1:8421/api/teleop/status').then((r) => r.json())
    if (st.status === 'running') await fetch('http://127.0.0.1:8421/api/teleop/stop', { method: 'POST' })
  } catch { /* 后端未起:后续断言会失败 */ }
  await page.goto(URL, { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p89 && window.__p89.canvasCss(), null, { timeout: 30000 })
  await page.waitForTimeout(1500)
  await page.screenshot({ path: OUT + '01-idle.png' })
  console.log('[89] 视图装载:', 'OK')

  // 进入会话(真链路:后端 spawn gateway_velocity + deploy + task;MuJoCo 冷起≈5-8s)
  await page.evaluate(() => window.__p89.enter())
  await page.waitForFunction(() => window.__p89 && window.__p89.session().status === 'running', null, { timeout: 60000 })
  console.log('[89] 会话开启断言(running):', 'OK', JSON.stringify(await page.evaluate(() => window.__p89.session())))

  // WS 连接 + state 帧流(实况 3D 数据源)
  await page.waitForFunction(() => window.__p89.ws() && window.__p89.frames() > 5, null, { timeout: 20000 })
  const st0 = await page.evaluate(() => window.__p89.lastState())
  console.log('[89] state 帧流断言(12 关节+quat):',
    Array.isArray(st0.joint_pos) && st0.joint_pos.length === 12 && Array.isArray(st0.quat) && st0.quat.length === 4 ? 'OK' : 'FAIL')

  // 站立朝上(帧共轭回归,零指令站立态)
  const upY0 = await page.evaluate(() => window.__p89.upY())
  console.log('[89] 站立断言(upY):', upY0.toFixed(3), upY0 > 0.85 ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '02-running.png' })

  // 关节 glb 载入(info 惯例)
  const glb = infos.find((t) => t.includes('层级载入'))
  console.log('[89] 层级 glb 断言(12/12):', /关节 12\/12/.test(glb ?? '') ? 'OK' : `FAIL(${glb})`)

  // 键盘兜底驱动:W 前进 → cmd_vx>0.3 且狗真走(x 增大;低通 0.2s+策略响应≈1s)
  const x0 = st0.x ?? 0
  await page.keyboard.down('KeyW')
  await page.waitForFunction(() => (window.__p89.lastState()?.cmd_vx ?? 0) > 0.3, null, { timeout: 8000 })
  await page.waitForTimeout(2500)
  const stW = await page.evaluate(() => window.__p89.lastState())
  console.log('[89] 键盘驱动断言(cmd_vx):', stW.cmd_vx.toFixed(2),
    stW.cmd_vx > 0.3 && stW.x > x0 + 0.05 ? `OK(位移 ${x0.toFixed(2)}→${stW.x.toFixed(2)})` : `FAIL(x=${stW.x})`)
  await page.screenshot({ path: OUT + '03-walking.png' })
  await page.keyboard.up('KeyW')

  // 回零断言(双层看门狗:WS 500ms+网关 500ms):松开 1.2s 后 cmd_vx==0
  await page.waitForTimeout(1200)
  const stStop = await page.evaluate(() => window.__p89.lastState())
  console.log('[89] 超时回零断言:', stStop.cmd_vx.toFixed(2), stStop.cmd_vx === 0 ? 'OK' : 'FAIL')

  // 转向断言:→ wyaw>0.3
  await page.keyboard.down('ArrowRight')
  await page.waitForFunction(() => (window.__p89.lastState()?.cmd_wyaw ?? 0) > 0.3, null, { timeout: 8000 })
  await page.keyboard.up('ArrowRight')
  await page.waitForTimeout(800)
  console.log('[89] 转向断言(cmd_wyaw>0.3):', 'OK')

  // 映射切换(FPS↔Mode2,票82 定案)
  await page.evaluate(() => window.__p89.setMapping('mode2'))
  await page.waitForTimeout(100)
  const m1 = await page.evaluate(() => window.__p89.mapping())
  await page.click('.hud-bl button:has-text("FPS")')
  await page.waitForTimeout(100)
  const m2 = await page.evaluate(() => window.__p89.mapping())
  console.log('[89] 映射切换断言:', `mode2=${m1} fps=${m2}`, m1 === 'mode2' && m2 === 'fps' ? 'OK' : 'FAIL')

  // 任务自动续期(用户实测修复轮):episode 10s 截断 → 监视协程重开任务,帧流不断(renewals≥1 且 t 回落)
  const tBefore = (await page.evaluate(() => window.__p89.lastState()))?.t ?? 0
  // renewals 置位到新 episode 首步更新 STATE 之间有一拍旧值窗(POST 完成但 t 尚冻结)→ 等回落才算
  await page.waitForFunction(() => (window.__p89.lastState()?.renewals ?? 0) >= 1 &&
    (window.__p89.lastState()?.t ?? 99) < 5, null, { timeout: 20000 })
  const stRenew = await page.evaluate(() => ({ state: window.__p89.lastState(), wsOpen: window.__p89.ws() }))
  const framesOk = stRenew.wsOpen // 会话仍连着(续期非断链)
  const stRenewals = stRenew.state
  console.log('[89] 自动续期断言:', `renewals=${stRenewals.renewals} t ${tBefore.toFixed(1)}→${(stRenewals.t ?? 0).toFixed(1)}(回落=新 episode)`,
    stRenewals.renewals >= 1 && (stRenewals.t ?? 99) < 5 && framesOk ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '05-renewed.png' })

  // 一键退出:exit → session idle + WS 断
  await page.evaluate(() => window.__p89.exit())
  await page.waitForFunction(() => window.__p89.session().status === 'idle' && !window.__p89.ws(), null, { timeout: 15000 })
  console.log('[89] 退出断言(idle+WS 断):', 'OK')

  // 入口断言:dog-replay 页头有「手柄遥操作」按钮(训练监控单入口拍板)
  await page.goto('http://127.0.0.1:8421/dog-replay', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p88, null, { timeout: 30000 })
  const hasEntry = await page.locator('button:has-text("手柄遥操作")').count()
  console.log('[89] 入口断言(dog-replay 头部按钮):', hasEntry >= 1 ? 'OK' : 'FAIL')

  console.log('[89] 控制台错误数:', errors.length, errors.slice(0, 5))

  // DPR 1.25 回归:canvas CSS = 容器(票82 教训)
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.goto(URL, { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => window.__p89 && window.__p89.canvasCss(), null, { timeout: 30000 })
  await p2.waitForTimeout(1200)
  const dims = await p2.evaluate(() => window.__p89.canvasCss())
  const sizeOK = !!dims && Math.abs(dims.w - dims.cw) < 3 && Math.abs(dims.h - dims.ch) < 3
  console.log('[89] DPR1.25 画布=容器断言:', JSON.stringify(dims), sizeOK ? 'OK' : 'FAIL')
  await p2.screenshot({ path: OUT + '04-dpr125.png' })
  await ctx.close()

  await browser.close()
  const renewed = (stRenewals?.renewals ?? 0) >= 1 && (stRenewals?.t ?? 99) < 5
  const ok = /关节 12\/12/.test(glb ?? '') && upY0 > 0.85 && sizeOK && errors.length === 0 && hasEntry >= 1 && renewed
  if (!ok) process.exit(1)
  console.log('[89] ALL GREEN')
})().catch((e) => {
  console.error('PROBE FAIL:', e)
  process.exit(1)
})

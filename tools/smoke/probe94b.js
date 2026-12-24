// 票94 真链路方向探针(修复轮三):SITL 起链→真视图 /drone-teleop 接管→键盘转向/前进/
// 右移,量化「运动方向 vs 渲染机头」一致性(屏幕方向一致的机器判据)+ 三阶段截图。
// 前置:后端 8421 起着;WSL 无 SITL 残留(precheck 会拒)。冷起 1-2min,全程 ~4min。
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t94-axis/'
const BASE = 'http://127.0.0.1:8421'

const headingDeg = (q) => {
  // state.quat=q_enu(w,x,y,z) → 机头罗盘方向(北=0 顺时针)
  const [w, x, y, z] = q
  return (Math.atan2(1 - 2 * (y * y + z * z), 2 * (w * z + x * y)) * 180 / Math.PI + 360) % 360
}
const wrap180 = (a) => ((a + 180) % 360 + 360) % 360 - 180

;(async () => {
  // 0) REST 起链(阻塞到桥信道就绪;失败=异常退出,不留悬链——stop 兜底)
  console.log('[94b] REST start(SITL 冷起 1-2min)…')
  const res = await fetch(BASE + '/api/teleop/start', {
    method: 'POST', headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ robot: 'x500' }),
  })
  if (!res.ok) { console.error('start 失败:', res.status, (await res.text()).slice(0, 300)); process.exit(1) }
  const sess = await res.json()
  console.log('[94b] session:', JSON.stringify({ robot: sess.robot, scene: sess.scene, fence: sess.fence, fsm: sess.fsm }))

  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const errors = []
  page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', (e) => errors.push('PAGEERROR: ' + e.message))
  await page.goto(BASE + '/drone-teleop', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p94 && window.__p94.canvasCss(), null, { timeout: 30000 })
  // 页面重开自动接回:等 WS 帧 + FSM 到 ENGAGED(自起飞完成)
  await page.waitForFunction(() => window.__p94.frames() > 10, null, { timeout: 30000 })
  await page.waitForFunction(() => window.__p94.fsm() === 'ENGAGED', null, { timeout: 120000 })
  console.log('[94b] ENGAGED(空中),接管…')

  await page.evaluate(() => window.__p94.manual())
  await page.waitForFunction(() => window.__p94.fsm() === 'MANUAL', null, { timeout: 10000 })
  const s0 = await page.evaluate(() => window.__p94.lastState())
  await page.waitForTimeout(600)
  await page.screenshot({ path: OUT + 'e2e-1-hover.png' })

  // 1) ← 左转 2.6s(键盘 wyaw=0.6rad/s → 期望机头左转 ~60-90°)
  await page.keyboard.down('ArrowLeft')
  await page.waitForTimeout(2600)
  await page.keyboard.up('ArrowLeft')
  await page.waitForTimeout(700) // 相机 lerp 追上
  const s1 = await page.evaluate(() => window.__p94.lastState())
  const turn = wrap180(headingDeg(s1.quat) - headingDeg(s0.quat))
  console.log(`[94b] 左转: 机头 ${headingDeg(s0.quat).toFixed(1)}° → ${headingDeg(s1.quat).toFixed(1)}° (Δ=${turn.toFixed(1)}°) ${turn < -25 ? 'OK' : 'FAIL'}`)
  await page.screenshot({ path: OUT + 'e2e-2-turned.png' })

  // 2) W 前进 2.6s → 位移方向应沿机头(转后)
  const p1 = { x: s1.x, y: s1.y }
  await page.keyboard.down('KeyW')
  await page.waitForTimeout(2600)
  await page.keyboard.up('KeyW')
  await page.waitForTimeout(500)
  const s2 = await page.evaluate(() => window.__p94.lastState())
  const moveHeading = (Math.atan2(s2.x - p1.x, s2.y - p1.y) * 180 / Math.PI + 360) % 360
  const offMove = wrap180(moveHeading - headingDeg(s1.quat))
  console.log(`[94b] 前进: 位移方向 ${moveHeading.toFixed(1)}° vs 机头 ${headingDeg(s1.quat).toFixed(1)}° (偏=${offMove.toFixed(1)}°) ${Math.abs(offMove) < 30 ? 'OK' : 'FAIL'}`)
  await page.screenshot({ path: OUT + 'e2e-3-forward.png' })

  // 3) D 右移 2.0s → 位移方向应≈机头+90°
  const p2 = { x: s2.x, y: s2.y }
  await page.keyboard.down('KeyD')
  await page.waitForTimeout(2000)
  await page.keyboard.up('KeyD')
  const s3 = await page.evaluate(() => window.__p94.lastState())
  const strafeHeading = (Math.atan2(s3.x - p2.x, s3.y - p2.y) * 180 / Math.PI + 360) % 360
  const offStrafe = wrap180(strafeHeading - headingDeg(s3.quat))
  console.log(`[94b] 右移: 位移方向 ${strafeHeading.toFixed(1)}° vs 机头+90° ${(headingDeg(s3.quat) + 90) % 360 | 0}° (偏=${offStrafe.toFixed(1)}°) ${Math.abs(wrap180(offStrafe - 90)) < 35 ? 'OK' : 'FAIL'}`)
  await page.screenshot({ path: OUT + 'e2e-4-strafe.png' })

  // 4) 交还+退出(拆链)
  await page.evaluate(() => window.__p94.manual().then ? null : null) // toggleManual 非 promise 也无妨
  await page.evaluate(() => window.__p94.manual())
  await page.waitForTimeout(800)
  await page.evaluate(() => window.__p94.exit())
  await page.waitForTimeout(3000)
  const st = await (await fetch(BASE + '/api/teleop/status')).json()
  console.log(`[94b] 退出: status=${st.status} ${st.status === 'idle' ? 'OK' : 'FAIL'}`)

  console.log(`[94b] 控制台错误数: ${errors.length} ${errors.length ? JSON.stringify(errors.slice(0, 3)) : '[]'}`)
  await browser.close()
  console.log(errors.length === 0 ? '[94b] ALL GREEN' : '[94b] HAS ERRORS')
  process.exit(0)
})().catch(async (e) => {
  console.error('[94b] FAIL:', e.message)
  try { await fetch(BASE + '/api/teleop/stop', { method: 'POST' }) } catch { /* 兜底 */ }
  process.exit(1)
})

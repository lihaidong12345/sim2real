// 票94 修复轮三辅助:glb 模型朝向实测——x500/go2 并排,按 robotActor.setPose heading=0
// (正北,rotation.y=+90°)摆放,参考轴红=北(-Z) 绿=东(+X) 蓝=上(+Y)。截图人眼判机头。
const { chromium } = require('playwright-core')
const { execSync, spawn } = require('child_process')
const OUT = '../../.scratch/tmp/t94-axis/'
;(async () => {
  const srv = spawn('python', ['-m', 'http.server', '8765', '--bind', '127.0.0.1'],
    { cwd: '../..', stdio: 'ignore' })
  await new Promise((r) => setTimeout(r, 1500))
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  await page.goto('http://127.0.0.1:8765/.scratch/tmp/t94-axis/axis-probe.html?view=top',
    { waitUntil: 'domcontentloaded' })
  await page.waitForFunction('window.__ready === true', null, { timeout: 20000 })
  await page.waitForTimeout(400)
  await page.evaluate('window.__shot()')
  await page.screenshot({ path: OUT + 'axis-top.png' })
  await page.goto('http://127.0.0.1:8765/.scratch/tmp/t94-axis/axis-probe.html?view=iso',
    { waitUntil: 'domcontentloaded' })
  await page.waitForFunction('window.__ready === true', null, { timeout: 20000 })
  await page.waitForTimeout(400)
  await page.evaluate('window.__shot()')
  await page.screenshot({ path: OUT + 'axis-iso.png' })
  await browser.close()
  srv.kill()
  console.log('AXIS PROBE DONE')
  process.exit(0)
})().catch((e) => { console.error(e); process.exit(1) })

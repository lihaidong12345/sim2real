const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票48 渲染栈 PoC:GaussianSplats3D 0.4.7 + three 0.180 加载票48 训练 PLY(321MB)实测。
 * 前置:python http.server 8423 服务 evidence/t48-3dgs-pilot 目录(splats_step29999.ply)。 */
const { chromium } = require('playwright-core')
const http = require('http')
const fs = require('fs')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const PLY = RP('.scratch/evidence/t48-3dgs-pilot/splats_step29999.ply')
;(async () => {
  // 本地 PLY + PoC 页面同源服务(免 CORS/PNA)
  const HTML = fs.readFileSync(__dirname + '/probe48d-poc.html', 'utf8')
  const server = http.createServer((req, res) => {
    if ((req.url || '').includes('.ply')) {
      res.setHeader('Content-Type', 'application/octet-stream')
      res.setHeader('Content-Length', fs.statSync(PLY).size)
      fs.createReadStream(PLY).pipe(res)
    } else {
      res.setHeader('Content-Type', 'text/html')
      res.end(HTML)
    }
  }).listen(8423)
  const browser = await chromium.launch({
    headless: (process.env.POC_HEADLESS ?? '1') === '1',
    executablePath: EXE,
    args: ['--use-angle=d3d11', '--disable-background-timer-throttling', '--disable-renderer-backgrounding', '--disable-backgrounding-occluded-windows'],
  })
  const page = await browser.newPage({ viewport: { width: 1280, height: 800 } })
  page.on('console', (m) => console.log('[console]', m.type(), m.text().slice(0, 220)))
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 220)))
  page.on('worker', (w) => console.log('[worker]', w.url()))
  await page.goto('http://127.0.0.1:8423/poc.html', { waitUntil: 'domcontentloaded' })
  // 等 PLY 加载(321MB 本地回环,解析 1.4M splats,给足 180s)
  let poc = null
  for (let i = 0; i < 90; i++) {
    poc = await page.evaluate(() => window.__poc ?? null)
    if (poc && (poc.phase === 'rendered' || poc.phase === 'error')) break
    await page.waitForTimeout(2000)
  }
  console.log('POC STATE:', JSON.stringify({ ...poc, png: poc?.png ? poc.png.slice(0, 40) + `...(${poc.png.length}b)` : null }))
  if (poc?.png) {
    fs.writeFileSync(RP('.scratch/evidence/t48-3dgs-pilot/poc-gaussian-splats-3d.png'), Buffer.from(poc.png.split(',')[1], 'base64'))
    console.log('pixel capture saved')
  }
  await page.waitForTimeout(1500)
  await page.screenshot({ path: RP('.scratch/evidence/t48-3dgs-pilot/poc-gaussian-splats-3d-page.png') })
  console.log('page shot saved')
  server.close()
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

// 票82 手柄原型冒烟:页面装载零控制台错误 + 键盘兜底可驱动(位移断言) + 变体热切换 + 截图
// 手柄本体无法 headless 注入,真实手感=用户 react(票据约定)
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t82/'
const URL = 'http://127.0.0.1:8421/assets/probe82/index.html'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  page.on('console', m => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', e => errors.push('PAGEERROR: ' + e.message))

  await page.goto(URL + '?map=drone&ui=full', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => document.querySelector('#hudCmd')?.textContent.includes('场景就绪'), null, { timeout: 90000 })
  await page.waitForTimeout(2500) // 无人机 glb+首帧
  await page.screenshot({ path: OUT + '01-full-mode2.png' })

  // 键盘兜底驱动:W 前进 1.2s → 位置必变
  const p0 = await page.locator('#telPos').innerText()
  await page.keyboard.down('w'); await page.waitForTimeout(1200); await page.keyboard.up('w')
  await page.waitForTimeout(800)
  const p1 = await page.locator('#telPos').innerText()
  console.log('[82] 位移断言:', p0, '→', p1, p0 !== p1 ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '02-full-after-move.png' })

  // 重置兜底:R → chipSafe 显示已重置
  await page.keyboard.press('r'); await page.waitForTimeout(300)
  const safe = await page.locator('#chipSafe').innerText()
  console.log('[82] 重置断言:', safe, /已重置/.test(safe) ? 'OK' : 'FAIL')

  // FPV 相机切换截图
  await page.keyboard.press('c'); await page.waitForTimeout(600)
  await page.screenshot({ path: OUT + '03-full-fpv.png' })
  await page.keyboard.press('c'); await page.waitForTimeout(400)

  // 边界钳制断言:按住 E 爬升,轮询等「钳制」出现(headless 帧率低,时长不定)
  await page.keyboard.down('e')
  await page.waitForFunction(() => /钳制/.test(document.querySelector('#chipSafe')?.textContent || ''), null, { timeout: 60000 }).catch(() => {})
  await page.keyboard.up('e')
  await page.waitForTimeout(300)
  const safe2 = await page.locator('#chipSafe').innerText()
  const posCeil = await page.locator('#telPos').innerText()
  console.log('[82] 天花板钳制断言:', posCeil, safe2, /钳制/.test(safe2) ? 'OK' : 'FAIL')

  // 热切换:FPS 映射 + 内嵌形态(不重载,glb 不重取)
  await page.click('#segMap button[data-v="fps"]')
  await page.click('#segUi button[data-v="panel"]')
  await page.waitForTimeout(1200)
  console.log('[82] 切换后 URL:', page.url())
  await page.screenshot({ path: OUT + '04-panel-fps.png' })

  // 录制+导出挂点:X 开→读帧数→点导出按钮→下载事件→X 关
  await page.click('#segUi button[data-v="full"]')
  await page.waitForTimeout(400)
  await page.keyboard.press('x'); await page.waitForTimeout(600)
  const recOn = await page.locator('#chipRec').innerText()
  const [dl] = await Promise.all([
    page.waitForEvent('download', { timeout: 8000 }),
    page.click('#btnExport'),
  ]).catch(() => [null])
  console.log('[82] 录制挂点断言:', recOn, /录制中 \d+ 帧/.test(recOn) ? 'OK' : 'FAIL')
  console.log('[82] 导出断言:', dl ? dl.suggestedFilename() : 'NO-DOWNLOAD', dl && /\.json$/.test(dl.suggestedFilename()) ? 'OK' : 'FAIL')
  await page.keyboard.press('x'); await page.waitForTimeout(200)

  // 拍照:P 键 → PNG 下载事件(机载云台视角,不含机体)→ 存盘亲验
  const [pd] = await Promise.all([
    page.waitForEvent('download', { timeout: 8000 }),
    page.keyboard.press('p'),
  ]).catch(() => [null])
  console.log('[82] 拍照断言:', pd ? pd.suggestedFilename() : 'NO-DOWNLOAD', pd && /\.png$/.test(pd.suggestedFilename()) ? 'OK' : 'FAIL')
  if (pd) await pd.saveAs(OUT + 'photo-capture.png')

  // 第三人称环绕档:切环绕→拖拽+滚轮→chip 文案断言+截图
  await page.click('#segCam button[data-v="orbit"]')
  await page.waitForTimeout(800)
  const camChip = await page.locator('#chipCam').innerText()
  const canvas = await page.locator('#viewport canvas').first().boundingBox()
  await page.mouse.move(canvas.x + canvas.width / 2, canvas.y + canvas.height / 2)
  await page.mouse.down(); await page.mouse.move(canvas.x + canvas.width / 2 + 180, canvas.y + canvas.height / 2 - 60, { steps: 8 }); await page.mouse.up()
  await page.mouse.wheel(0, -400)
  await page.waitForTimeout(800)
  console.log('[82] 环绕相机断言:', camChip, /环绕/.test(camChip) ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '05-full-orbit.png' })
  await page.keyboard.press('c') // 环绕→追尾 循环回归

  console.log('[82] 控制台错误数:', errors.length, errors.slice(0, 5))

  // DPR 1.25(Windows 125% 缩放)回归:setSize 不写 CSS 尺寸时画布溢出窗口、渲染中心落到窗外
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.goto(URL + '?map=drone&ui=full', { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => document.querySelector('#hudCmd')?.textContent.includes('场景就绪'), null, { timeout: 90000 })
  await p2.waitForTimeout(2000)
  const dims = await p2.evaluate(() => {
    const c = document.querySelector('#viewport canvas'), vp = document.getElementById('viewport')
    const v = window.__p82.S.pos.clone().project(window.__p82.camera)
    return { cw: c.clientWidth, ch: c.clientHeight, vw: vp.clientWidth, vh: vp.clientHeight, ndcX: +v.x.toFixed(3), ndcY: +v.y.toFixed(3) }
  })
  const sizeOK = Math.abs(dims.cw - dims.vw) < 3 && Math.abs(dims.ch - dims.vh) < 3
  const centerOK = Math.abs(dims.ndcX) < 0.05 && Math.abs(dims.ndcY) < 0.12 // 追尾 lookAt 抬高 0.5m=机位略低于中心,设计如此
  console.log('[82] DPR1.25 画布=视口断言:', JSON.stringify(dims), sizeOK ? 'OK' : 'FAIL')
  console.log('[82] DPR1.25 机位居中(NDC)断言:', JSON.stringify({ ndcX: dims.ndcX, ndcY: dims.ndcY }), centerOK ? 'OK' : 'FAIL')
  await p2.screenshot({ path: OUT + '06-dpr125.png' })
  await ctx.close()

  await browser.close()
})().catch(e => { console.error('PROBE FAIL:', e); process.exit(1) })

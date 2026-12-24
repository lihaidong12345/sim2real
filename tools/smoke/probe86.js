// 票86 回放面板原型冒烟:装载零控制台错误 + 播放/seek/倍速 + ckpt 切换 + 四轴热切换(cmp/panel/tl/tier)
// + 曲线联动 + 呈现三档 + DPR1.25(Windows 125% 缩放)画布=视口×双窗居中回归 + 截图
// 交互手感/形态取舍=用户 react(票据约定);假数据生成器可复现(seed 固定),跌倒数断言稳定
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t86/'
const URL = 'http://127.0.0.1:8421/assets/probe86/index.html'
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  page.on('console', m => { if (m.type() === 'error') errors.push(m.text()) })
  page.on('pageerror', e => errors.push('PAGEERROR: ' + e.message))

  await page.goto(URL + '?cmp=side&panel=split&tl=full&tier=L3', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => document.querySelector('#logLine')?.textContent.includes('假数据就绪'), null, { timeout: 30000 })
  await page.waitForTimeout(1800)
  await page.screenshot({ path: OUT + '01-default-side-split-full-L3.png' })
  console.log('[86] 默认 variant(side+split+full+L3)装载:', 'OK')

  // 播放断言:帧推进 + 主狗位移
  const f0 = await page.evaluate(() => window.__p86.S.frame)
  await page.waitForFunction(f0 => window.__p86.S.frame > f0 + 30, f0, { timeout: 15000 })
  const f1 = await page.evaluate(() => window.__p86.S.frame)
  console.log('[86] 播放断言(帧推进):', f0.toFixed(0), '→', f1.toFixed(0), f1 > f0 ? 'OK' : 'FAIL')

  // 倍速断言:4x 下 1s 帧增量 ≈ 4×50(留 headless 余量,>150 即可)
  await page.click('#spdWrap button[data-s="4"]')
  await page.waitForTimeout(1000)
  const f2 = await page.evaluate(() => window.__p86.S.frame)
  const d4 = f2 - f1
  await page.click('#spdWrap button[data-s="1"]')
  console.log('[86] 倍速断言(4x 增量):', d4.toFixed(0), '帧/1s', d4 > 150 ? 'OK' : 'FAIL')

  // seek 断言:暂停后拖 slider 到 300 → 精确 T+6.0s
  await page.click('#btnPlay') // 暂停
  await page.waitForTimeout(200)
  await page.evaluate(() => { const r = document.querySelector('#rng'); r.value = 300; r.dispatchEvent(new Event('input', { bubbles: true })) })
  await page.waitForTimeout(300)
  const tl = await page.locator('#timeLbl').innerText()
  console.log('[86] seek 断言:', tl, /T\+6\.0s/.test(tl) ? 'OK' : 'FAIL')

  // ckpt 切换断言:点 ckpt-1000 → 主切换,stats 出现跌倒 2
  await page.click('#ckptChips button[data-i="0"]')
  await page.waitForTimeout(400)
  const stats = await page.locator('#statsLine').innerText()
  console.log('[86] ckpt 切换断言:', /ckpt-1000/.test(stats) && /跌倒 2/.test(stats) ? 'OK' : 'FAIL', '|', stats.slice(0, 60))
  await page.screenshot({ path: OUT + '02-main-ckpt1000.png' })

  // 并排双窗断言:两窗狗各自 NDC 居中(主+对比)
  const ndc = await page.evaluate(() => {
    const ids = window.__p86.winDogIds()
    const p = (id, cam) => { const v = window.__p86.DOGS[id].dog.position.clone().add(new (window.__p86.DOGS[id].dog.position.constructor)(0, 0.15, 0)).project(cam); return [+v.x.toFixed(2), +v.y.toFixed(2)] }
    return { ids, A: p(ids[0], window.__p86.CAMS[0]), B: p(ids[1], window.__p86.CAMS[1]) }
  })
  const sideOK = ndc.A.every(v => Math.abs(v) < 0.75) && ndc.B.every(v => Math.abs(v) < 0.75)
  console.log('[86] 并排双窗 NDC 断言:', JSON.stringify(ndc), sideOK ? 'OK' : 'FAIL')

  // 热切换:cmp=switch(单窗)→ URL 变+chipR 隐藏
  await page.click('#segCmp button[data-v="switch"]')
  await page.waitForTimeout(500)
  const url1 = page.url()
  const chipRHidden = await page.evaluate(() => getComputedStyle(document.querySelector('#chipR')).display === 'none')
  console.log('[86] cmp 热切换断言:', /cmp=switch/.test(url1) && chipRHidden ? 'OK' : 'FAIL', '|', url1)
  await page.screenshot({ path: OUT + '03-switch.png' })
  await page.click('#segCmp button[data-v="side"]')

  // panel 热切换:tabs → 曲线 tab → repCol 隐藏曲线显示;split → 右列
  await page.click('#segPanel button[data-v="tabs"]')
  await page.waitForTimeout(300)
  await page.click('#tabrow button[data-tab="curves"]')
  await page.waitForTimeout(400)
  const tabsOK = await page.evaluate(() => {
    const rep = document.querySelector('#repCol'), cp = document.querySelector('#curvesPanel')
    return rep.classList.contains('hidden') && cp.classList.contains('on') && cp.clientWidth > 300
  })
  console.log('[86] tabs 曲线页断言:', tabsOK ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '04-tabs-curves.png' })
  await page.click('#segPanel button[data-v="split"]')
  await page.waitForTimeout(300)
  const splitOK = await page.evaluate(() => {
    const cp = document.querySelector('#curvesPanel')
    return !document.querySelector('#repCol').classList.contains('hidden') && cp.classList.contains('on') && cp.clientWidth < 420
  })
  console.log('[86] split 分栏断言:', splitOK ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '05-split.png' })

  // 曲线 seek 联动:点进度曲线 50% 处(块内 45% 高) → 帧≈300
  const cb = await page.locator('#curves2d').boundingBox()
  await page.mouse.click(cb.x + cb.width / 2, cb.y + cb.height * 0.45)
  await page.waitForTimeout(300)
  const fk = await page.evaluate(() => window.__p86.S.frame)
  console.log('[86] 曲线 seek 联动断言:', fk.toFixed(0), '帧', Math.abs(fk - 300) < 60 ? 'OK' : 'FAIL')

  // panel=page 两页:曲线分析页 → repCol 隐藏+自动暂停;nav 页签可回
  await page.click('#segPanel button[data-v="page"]')
  await page.waitForTimeout(300)
  await page.click('#navTabs button[data-page="curves"]')
  await page.waitForTimeout(400)
  const pageOK = await page.evaluate(() => {
    const rep = document.querySelector('#repCol'), cp = document.querySelector('#curvesPanel')
    return rep.classList.contains('hidden') && cp.classList.contains('on') && !window.__p86.S.playing
  })
  console.log('[86] 两页形态断言(切页暂停):', pageOK ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '06-page-curves.png' })
  await page.click('#navTabs button[data-page="replay"]')
  await page.waitForTimeout(300)

  // tl=min 极简刷条:playerFull 隐藏,minBar 显示,点刷条 seek
  await page.click('#segTl button[data-v="min"]')
  await page.waitForTimeout(300)
  const mb = await page.locator('#minBar').boundingBox()
  await page.mouse.click(mb.x + mb.width * 0.75, mb.y + mb.height / 2)
  await page.waitForTimeout(300)
  const minOK = await page.evaluate(() => {
    const pf = document.querySelector('#playerFull'), bar = document.querySelector('#minBar')
    return getComputedStyle(pf).display === 'none' && bar.clientWidth > 100 && window.__p86.S.frame > 380
  })
  console.log('[86] 极简刷条断言:', minOK ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '07-min-bar.png' })
  await page.click('#segTl button[data-v="full"]')

  // 呈现三档:L1 足标隐藏腿冻 → L3 足标显示+关节摆动
  await page.evaluate(() => { const r = document.querySelector('#rng'); r.value = 160; r.dispatchEvent(new Event('input', { bubbles: true })) })
  await page.click('#segTier button[data-v="L1"]')
  await page.waitForTimeout(300)
  const l1 = await page.evaluate(() => {
    const d = window.__p86.DOGS[window.__p86.S.main]
    return { foot: d.feet[0].visible, thigh: d.thighs[0].rotation.z.toFixed(3) }
  })
  await page.click('#segTier button[data-v="L3"]')
  await page.waitForTimeout(300)
  const l3 = await page.evaluate(() => {
    const d = window.__p86.DOGS[window.__p86.S.main]
    return { foot: d.feet[0].visible, thigh: d.thighs[0].rotation.z.toFixed(3) }
  })
  const tierOK = l1.foot === false && l3.foot === true && l1.thigh === '-0.250' && l3.thigh !== '-0.250'
  console.log('[86] 呈现三档断言:', JSON.stringify({ l1, l3 }), tierOK ? 'OK' : 'FAIL')
  await page.screenshot({ path: OUT + '08-tier-l3.png' })

  // 步态图/学习曲线数据断言:8 ckpt 里程单调不减 + ckpt-1000 跌倒 2 + ckpt-8000 完成 100%
  const dataOK = await page.evaluate(() => {
    const R = window.__p86.R
    const ds = R.map(r => r.stats.dist)
    const mono = ds.every((v, i) => i === 0 || v >= ds[i - 1] - 0.01)
    return { mono, f1000: R[0].stats.falls, p8000: R[7].stats.prog }
  })
  console.log('[86] 假数据断言(单调/跌倒/满分):', JSON.stringify(dataOK),
    dataOK.mono && dataOK.f1000 === 2 && dataOK.p8000 > 0.99 ? 'OK' : 'FAIL')

  console.log('[86] 控制台错误数:', errors.length, errors.slice(0, 5))

  // DPR 1.25(Windows 125% 缩放)回归:画布=容器 + 双窗狗各自 NDC 居中
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.goto(URL + '?cmp=side&panel=split&tl=full&tier=L3', { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => document.querySelector('#logLine')?.textContent.includes('假数据就绪'), null, { timeout: 30000 })
  await p2.waitForTimeout(1500)
  const dims = await p2.evaluate(() => {
    const c = document.querySelector('#glcv'), vp = document.getElementById('stageWrap')
    const { DOGS, CAMS, winDogIds } = window.__p86
    const ids = winDogIds()
    const pr = (id, cam) => DOGS[id].dog.position.clone().project(cam)
    return { cw: c.clientWidth, ch: c.clientHeight, vw: vp.clientWidth, vh: vp.clientHeight,
      A: pr(ids[0], CAMS[0]), B: pr(ids[1], CAMS[1]) }
  })
  const sizeOK = Math.abs(dims.cw - dims.vw) < 3 && Math.abs(dims.ch - dims.vh) < 3
  const centerOK = Math.abs(dims.A.x) < 0.75 && Math.abs(dims.A.y) < 0.75 && Math.abs(dims.B.x) < 0.75 && Math.abs(dims.B.y) < 0.75
  console.log('[86] DPR1.25 画布=容器断言:', JSON.stringify({ cw: dims.cw, vw: dims.vw, ch: dims.ch, vh: dims.vh }), sizeOK ? 'OK' : 'FAIL')
  console.log('[86] DPR1.25 双窗 NDC 居中断言:', JSON.stringify({ A: [+dims.A.x.toFixed(2), +dims.A.y.toFixed(2)], B: [+dims.B.x.toFixed(2), +dims.B.y.toFixed(2)] }), centerOK ? 'OK' : 'FAIL')
  await p2.screenshot({ path: OUT + '09-dpr125.png' })
  await ctx.close()

  await browser.close()
  const out = [sizeOK, centerOK]
  if (out.some(v => !v)) process.exit(1)
})().catch(e => { console.error('PROBE FAIL:', e); process.exit(1) })

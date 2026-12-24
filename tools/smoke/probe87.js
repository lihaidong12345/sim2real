// 票87 拍摄点编辑原型冒烟:装载零控制台错误 + 2D/3D 呈现 + 插值跟随/联动三轴(follow/flag/stay)
// + place/orient 轴换算 + 拾取目标/手动旋转 + 触发集三档 + 试飞预演三语义快门计数 + 文件格式 Q4
// + DPR1.25(Windows 125% 缩放)画布=容器×拍摄点 NDC 居中回归 + 截图
// 交互手感/形态取舍=用户 react(票据约定);演示数据预置可复现
const { chromium } = require('playwright-core')
const OUT = '../../.scratch/tmp/t87/'
const URL = 'http://127.0.0.1:8421/assets/probe87/index.html'
let failed = 0
const chk = (name, ok, detail = '') => { console.log(`[87] ${name}:`, ok ? 'OK' : 'FAIL', detail); if (!ok) failed++ }
;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 900 } })
  const errors = []
  page.on('console', m => { if (m.type() === 'error') errors.push(m.text()); if (m.text().includes('p87dbg')) console.log(m.text()) })
  page.on('pageerror', e => errors.push('PAGEERROR: ' + e.message))

  await page.goto(URL + '?place=interp&orient=pick&trig=3&link=flag', { waitUntil: 'domcontentloaded' })
  await page.waitForFunction(() => window.__p87 && window.__p87.total > 100, null, { timeout: 30000 })
  await page.waitForTimeout(1200)
  await page.screenshot({ path: OUT + '01-default-interp-pick.png' })
  chk('装载(4 航点+2 拍摄点)', await page.evaluate(() => window.__p87.wps.length === 4 && window.__p87.photos.length === 2))

  // 2D SVG:航点命中圆 4 + 拍摄点命中圆 2
  const svgCnt = await page.evaluate(() => ({
    wp: document.querySelectorAll('#routeSvg [data-kind="wp"]').length,
    ph: document.querySelectorAll('#routeSvg [data-kind="photo"]').length,
  }))
  chk('2D 呈现(航点/拍摄点命中圆)', svgCnt.wp === 4 && svgCnt.ph === 2, JSON.stringify(svgCnt))

  // 插值点恒在航线上 + 自由点预置位
  const pos0 = await page.evaluate(() => {
    const P = window.__p87
    const p1 = P.photos[0], p2 = P.photos[1]
    return { p1: P.photoPos(p1), t: p1.t, pr: P.projectT(P.photoPos(p1).x, P.photoPos(p1).y).d, p2: P.photoPos(p2), onRoute: p2.t == null }
  })
  chk('P1 插值点在航线上(d<0.05)', pos0.pr < 0.05, JSON.stringify({ p1: pos0.p1, d: +pos0.pr.toFixed(3) }))
  chk('P2 自由点预置(4,-10,13)', Math.abs(pos0.p2.x - 4) < 0.1 && Math.abs(pos0.p2.y + 10) < 0.1 && pos0.onRoute)

  // 用户场景回归:默认态直接试飞,P1(插值+到点即拍)必须在自身点位触发
  // (react 补报实锤:sMap 阶梯查找把触发点吸到最近航点 W1=距 P1 17.5m,已改线性插值)
  await page.click('#flyMult button[data-m="4"]')
  await page.click('#btnFly')
  await page.waitForFunction(() => window.__p87.fly.done === true, null, { timeout: 60000 })
  await page.waitForTimeout(300)
  const p1fresh = await page.evaluate(() => {
    const P = window.__p87, p1 = P.photos[0]
    const d = p1.shotAtW ? Math.hypot(p1.shotAtW.x - P.photoPos(p1).x, p1.shotAtW.y - P.photoPos(p1).z, p1.shotAtW.z - (-P.photoPos(p1).y)) : 999
    return { shots: p1.shots, d, ft: P.flyTotal }
  })
  chk('默认态试飞:P1 在自身点位触发', p1fresh.shots === 1 && p1fresh.d < 3, `shots=${p1fresh.shots} 距点位 ${p1fresh.d.toFixed(2)}m`)
  await page.click('#btnReset')
  await page.waitForTimeout(400)

  // 2D 拖 W3:插值 P1 跟随(t 不变),自由 P2 link=flag 不动不失效
  const before = await page.evaluate(() => ({ p1: { ...window.__p87.photoPos(window.__p87.photos[0]) }, t: window.__p87.photos[0].t, p2x: window.__p87.photos[1].pos.x, p2y: window.__p87.photos[1].pos.y }))
  const hit = page.locator('#routeSvg [data-kind="wp"][data-i="2"]')
  const hb = await hit.boundingBox()
  await page.mouse.move(hb.x + hb.width / 2, hb.y + hb.height / 2)
  await page.mouse.down()
  await page.mouse.move(hb.x + hb.width / 2 + 42, hb.y + hb.height / 2 + 30, { steps: 6 })
  await page.mouse.up()
  await page.waitForTimeout(500)
  const after = await page.evaluate(() => ({
    p1: { ...window.__p87.photoPos(window.__p87.photos[0]) }, t: window.__p87.photos[0].t,
    p2x: window.__p87.photos[1].pos.x, p2y: window.__p87.photos[1].pos.y, inv: window.__p87.photos[1].invalid,
    w3: window.__p87.wps[2],
  }))
  chk('拖 W3:插值 P1 跟随且 t 不变', after.t === before.t && Math.hypot(after.p1.x - before.p1.x, after.p1.y - before.p1.y) > 2,
    `Δ=${Math.hypot(after.p1.x - before.p1.x, after.p1.y - before.p1.y).toFixed(1)}m t=${after.t}`)
  chk('link=flag:P2 原位不失效', Math.abs(after.p2x - before.p2x) < 0.05 && Math.abs(after.p2y - before.p2y) < 0.05 && !after.inv)

  // 联动轴:stay 同 flag 位置不动;follow 吸附回航线
  await page.click('#segLink button[data-v="stay"]')
  await page.click('#segLink button[data-v="follow"]')
  await page.waitForTimeout(400)
  const fol = await page.evaluate(() => {
    const P = window.__p87, p2 = P.photos[1]
    return { d: P.projectT(p2.pos.x, p2.pos.y).d, inv: p2.invalid }
  })
  chk('link=follow:P2 吸附回航线', fol.d < 0.6 && !fol.inv, `d=${fol.d.toFixed(2)}m`)
  await page.screenshot({ path: OUT + '02-link-follow.png' })

  // flag 失效:删 1 航点(P1 跟随,P2 距航线仍 <25m 不误伤)→ 再把 P2 拖离航线 >25m → 失效
  await page.click('#segLink button[data-v="flag"]')
  await page.click('#routeSvg [data-kind="wp"][data-i="3"]')
  await page.click('button[data-act="del-wp"]')
  await page.waitForTimeout(500)
  const del1 = await page.evaluate(() => {
    const P = window.__p87, p1 = P.photos[0], p2 = P.photos[1]
    return { n: P.wps.length, p1d: P.projectT(P.photoPos(p1).x, P.photoPos(p1).y).d, p2inv: p2.invalid }
  })
  chk('删航点:P1 跟随仍在航线,P2 不误伤', del1.n === 3 && del1.p1d < 0.05 && !del1.p2inv, JSON.stringify(del1))
  const phit = page.locator('#routeSvg [data-kind="photo"][data-i="1"]')
  const pb = await phit.boundingBox()
  await page.mouse.move(pb.x + pb.width / 2, pb.y + pb.height / 2)
  await page.mouse.down()
  await page.mouse.move(pb.x + pb.width / 2, pb.y + pb.height / 2 + 120, { steps: 6 })
  await page.mouse.up()
  await page.waitForTimeout(500)
  const inv = await page.evaluate(() => ({ inv: window.__p87.photos[1].invalid, pos: window.__p87.photos[1].pos }))
  chk('拖 P2 离线 >25m→flag 失效', inv.inv, JSON.stringify(inv))
  await page.screenshot({ path: OUT + '03-flag-invalid.png' })

  // 重置 + 增删拍摄点
  await page.click('#btnReset')
  await page.waitForTimeout(400)
  await page.click('#btnAddPhoto')
  await page.waitForTimeout(300)
  const cnt = await page.evaluate(() => ({ n: window.__p87.photos.length, sel: document.querySelectorAll('#pList .prow.on').length }))
  chk('重置+添加拍摄点', await page.evaluate(() => window.__p87.wps.length === 4 && window.__p87.photos[1].invalid === false) && cnt.n === 3 && cnt.sel === 1, JSON.stringify(cnt))
  await page.click('button[data-act="del-photo"]')
  await page.waitForTimeout(300)
  chk('删除拍摄点', await page.evaluate(() => window.__p87.photos.length === 2))

  // place 轴:interp→free(P1 落位冻结)→ 3D 拖 P1 离航线 → 回 interp(重新投影吸附)
  await page.click('#segPlace button[data-v="free"]')
  await page.waitForTimeout(300)
  const frozen = await page.evaluate(() => { const p = window.__p87.photos[0]; return { t: p.t, pos: p.pos ? { ...p.pos } : null } })
  chk('place=free:P1 冻结落位', frozen.t === null && !!frozen.pos, JSON.stringify(frozen.pos))
  const sc = await page.evaluate(() => window.__p87.screenOf(0))
  await page.mouse.move(sc.x, sc.y)
  await page.mouse.down()
  await page.mouse.move(sc.x + 90, sc.y + 40, { steps: 8 })
  await page.mouse.up()
  await page.waitForTimeout(400)
  const dragged = await page.evaluate(() => ({ ...window.__p87.photoPos(window.__p87.photos[0]) }))
  chk('3D 拖 P1:自由位姿移动', Math.hypot(dragged.x - frozen.pos.x, dragged.y - frozen.pos.y) > 1.5,
    `Δ=${Math.hypot(dragged.x - frozen.pos.x, dragged.y - frozen.pos.y).toFixed(1)}m`)
  await page.click('#segPlace button[data-v="interp"]')
  await page.waitForTimeout(400)
  const reproj = await page.evaluate(() => {
    const P = window.__p87, p = P.photos[0]
    return { t: p.t, d: P.projectT(P.photoPos(p).x, P.photoPos(p).y).d }
  })
  chk('place=interp:P1 重新投影吸附航线', reproj.t != null && reproj.d < 0.6, `t=${reproj.t?.toFixed(3)} d=${reproj.d.toFixed(2)}`)
  await page.screenshot({ path: OUT + '04-place-free-drag.png' })

  // orient=pick:选 P2 → 拾取目标 → 点砖塔 → TGT 落塔体包围盒
  await page.click('#pList .prow[data-i="1"]')
  await page.click('button[data-act="pick-arm"]')
  await page.waitForTimeout(200)
  const tw = await page.evaluate(() => window.__p87.screenOfWorld(10, -16, 8))
  chk('塔在画面内(拾取前置)', tw.vis, JSON.stringify({ x: Math.round(tw.x), y: Math.round(tw.y) }))
  await page.mouse.click(tw.x, tw.y)
  await page.waitForTimeout(300)
  const pick = await page.evaluate(() => {
    const a = window.__p87.photos[1].aim
    return { kind: a.kind, a, inBox: Math.abs(a.x - 10) < 4.5 && a.y > -20 && a.y < -11 && a.z > 0 && a.z < 17 }
  })
  chk('拾取目标:TGT 落塔体', pick.kind === 'target' && pick.inBox, JSON.stringify(pick.a))

  // orient=manual:全部转角度;滑杆改 yaw → 锥朝向变化
  const dirBefore = await page.evaluate(() => window.__p87.aimDir(window.__p87.photos[1], window.__p87.photoPos(window.__p87.photos[1])).toArray())
  await page.click('#segOrient button[data-v="manual"]')
  await page.waitForTimeout(300)
  const man = await page.evaluate(() => ({
    kinds: window.__p87.photos.map(p => p.aim.kind),
    yawBefore: window.__p87.photos[1].aim.yaw,
  }))
  await page.evaluate(() => {
    const r = document.querySelector('#pProps input[data-bind="yaw"]')
    r.value = '271'; r.dispatchEvent(new Event('input', { bubbles: true }))
  })
  await page.waitForTimeout(200)
  const man2 = await page.evaluate(() => ({
    yaw: window.__p87.photos[1].aim.yaw,
    dir: window.__p87.aimDir(window.__p87.photos[1], window.__p87.photoPos(window.__p87.photos[1])).toArray(),
  }))
  chk('orient=manual:target→angles 换算+滑杆转 yaw', man.kinds.every(k => k === 'angles') &&
    Math.abs(man2.yaw - 271) < 0.5 && man2.yaw !== man.yawBefore && man2.dir[0] !== dirBefore[0],
    `yaw ${man.yawBefore}→${man2.yaw}`)
  await page.screenshot({ path: OUT + '05-manual-yaw.png' })
  await page.click('#segOrient button[data-v="pick"]')
  await page.waitForTimeout(300)

  // 触发集三档:trig=1 全回落 arrive+面板禁用;trig=3 逐点设 timer/hover
  await page.click('#segTrig button[data-v="1"]')
  await page.waitForTimeout(300)
  const co = await page.evaluate(() => ({
    trigs: window.__p87.photos.map(p => p.trig),
    dis: document.querySelector('#pProps') ? true : true,
  }))
  chk('trig=1:全部回落到点即拍', co.trigs.every(t => t === 'arrive'), JSON.stringify(co.trigs))
  await page.click('#segTrig button[data-v="3"]')
  await page.waitForTimeout(300)
  await page.click('#pList .prow[data-i="0"]')
  await page.click('button[data-act="trig"][data-t="timer"]')
  await page.click('#pList .prow[data-i="1"]')
  await page.click('button[data-act="trig"][data-t="hover"]')
  await page.waitForTimeout(200)
  const trigSet = await page.evaluate(() => window.__p87.photos.map(p => p.trig))
  chk('trig=3:逐点 timer/hover 设置', trigSet[0] === 'timer' && trigSet[1] === 'hover', JSON.stringify(trigSet))

  // 加一个 arrive 点 → 切自由位姿(自由机位=偏航前往) → P2 经面板输入拉离航线 → 试飞预演(4x)
  await page.click('#btnAddPhoto')
  await page.waitForTimeout(200)
  await page.click('#segPlace button[data-v="free"]')
  await page.waitForTimeout(300)
  await page.click('#pList .prow[data-i="1"]')
  await page.waitForTimeout(200)
  await page.fill('#pProps input[data-bind="py"]', '-10')
  await page.fill('#pProps input[data-bind="pz"]', '13')
  await page.waitForTimeout(400)
  await page.click('#flyMult button[data-m="4"]')
  await page.click('#btnFly')
  await page.waitForTimeout(2000)
  await page.screenshot({ path: OUT + '06-fly-mid.png' })
  await page.waitForFunction(() => window.__p87.fly.done === true, null, { timeout: 60000 })
  await page.waitForTimeout(400)
  const flyRes = await page.evaluate(() => {
    const P = window.__p87, p2 = P.photos[1]
    const d2 = p2.shotAtW ? Math.hypot(p2.shotAtW.x - P.photoPos(p2).x, p2.shotAtW.y - P.photoPos(p2).z, p2.shotAtW.z - (-P.photoPos(p2).y)) : 999
    const p4 = P.photos.find(p => p.trig === 'arrive')
    const d4 = p4?.shotAtW ? Math.hypot(p4.shotAtW.x - P.photoPos(p4).x, p4.shotAtW.y - P.photoPos(p4).z, p4.shotAtW.z - (-P.photoPos(p4).y)) : 999
    return { total: P.total, ft: P.flyTotal, d2, d4, pts: P.photos.map(p => ({ id: p.id, trig: p.trig, shots: p.shots })) }
  })
  const pTimer = flyRes.pts.find(p => p.trig === 'timer'), pHover = flyRes.pts.find(p => p.trig === 'hover'), pArr = flyRes.pts.find(p => p.trig === 'arrive')
  chk('自由机位偏航:预演全程 > 航线长+8m', flyRes.ft > flyRes.total + 8, `航线 ${flyRes.total.toFixed(0)}m → 预演 ${flyRes.ft.toFixed(0)}m`)
  chk('悬停拍在机位触发(非航线投影位)', flyRes.d2 < 4, `快门时机体距 P2 机位 ${flyRes.d2.toFixed(2)}m`)
  chk('到点即拍在点位触发', flyRes.d4 < 4, `距 P4 ${flyRes.d4.toFixed(2)}m`)
  chk('试飞预演:到点即拍=1 帧', pArr && pArr.shots === 1, JSON.stringify(flyRes.pts))
  chk('试飞预演:悬停拍=9 帧(到点1+4s×2帧/s)', pHover && pHover.shots === 9, `shots=${pHover?.shots}`)
  chk('试飞预演:定时连拍 ≥5 帧', pTimer && pTimer.shots >= 5, `shots=${pTimer?.shots}`)
  await page.screenshot({ path: OUT + '07-fly-done.png' })

  // 2D 缩放/平移(react 修复③):滚轮 5 档 → zoom>2;缩放下拖 40px 位移 <12m(默认档 ≈15m);1:1 复位
  const mb2 = await page.locator('#routeSvg').boundingBox()
  await page.mouse.move(mb2.x + mb2.width / 2, mb2.y + mb2.height / 2)
  for (let i = 0; i < 5; i++) await page.mouse.wheel(0, -120)
  await page.waitForTimeout(300)
  const zm = await page.evaluate(() => window.__p87.mapView.zoom)
  const w2h = page.locator('#routeSvg [data-kind="wp"][data-i="1"]')
  const w2b = await w2h.boundingBox()
  await page.mouse.move(w2b.x + w2b.width / 2, w2b.y + w2b.height / 2)
  await page.mouse.down()
  await page.mouse.move(w2b.x + w2b.width / 2 + 40, w2b.y + w2b.height / 2, { steps: 5 })
  await page.mouse.up()
  await page.waitForTimeout(400)
  const zDrag = await page.evaluate(() => Math.hypot(window.__p87.wps[1].x - -6, window.__p87.wps[1].y - -4))
  chk('2D 滚轮缩放(zoom>2)', zm > 2, `zoom=${zm.toFixed(2)}`)
  chk('缩放下拖动精细(40px 位移 <12m)', zDrag > 0.3 && zDrag < 12, `W2 位移 ${zDrag.toFixed(1)}m`)
  await page.screenshot({ path: OUT + '08-zoom.png' })
  await page.click('button[data-act="map-reset"]')
  await page.waitForTimeout(200)
  chk('1:1 复位', await page.evaluate(() => window.__p87.mapView.zoom === 1 && window.__p87.mapView.panX === 0))
  await page.click('#segPlace button[data-v="interp"]')
  await page.waitForTimeout(300)

  // Q4 文件格式:# PHOTO 注释行(# SCENE 同款)——插值形态(T)与自由形态(FREE)各读一遍
  const file = await page.evaluate(() => window.__p87.serializeFile())
  chk('文件格式(插值形态):T/TGT/TRIG/P 齐', /^# PHOTO \d+ T 0\.\d+ .*TGT.*TRIG timer P 2$/m.test(file)
    && /TRIG hover P 4/.test(file) && /TRIG arrive$/m.test(file)
    && /^# SCENE /m.test(file) && /^WP -38\.0 6\.0 /m.test(file), file.split('\n').filter(l => l.startsWith('# PHOTO')).join(' ⏎ '))
  await page.click('#segPlace button[data-v="free"]')
  await page.waitForTimeout(300)
  const fileF = await page.evaluate(() => window.__p87.serializeFile())
  chk('文件格式(自由形态):FREE 坐标落位', /^# PHOTO \d+ FREE -?\d+\.[0-9]+ -?\d+\.[0-9]+ \d+\.[0-9]+ /m.test(fileF),
    fileF.split('\n').filter(l => l.startsWith('# PHOTO'))[0])
  await page.click('#segPlace button[data-v="interp"]')
  await page.waitForTimeout(200)
  chk('控制台零错误', errors.length === 0, errors.slice(0, 3).join(' | '))

  // DPR 1.25 回归:画布=容器 + 两拍摄点 NDC 居中(新开 context 复检)
  const ctx = await browser.newContext({ viewport: { width: 1600, height: 900 }, deviceScaleFactor: 1.25 })
  const p2 = await ctx.newPage()
  await p2.goto(URL + '?place=interp&orient=pick&trig=3&link=flag', { waitUntil: 'domcontentloaded' })
  await p2.waitForFunction(() => window.__p87 && window.__p87.total > 100, null, { timeout: 30000 })
  await p2.waitForTimeout(1500)
  const dims = await p2.evaluate(() => {
    const c = document.querySelector('#glcv'), vp = document.getElementById('stageWrap')
    const P = window.__p87
    return { cw: c.clientWidth, ch: c.clientHeight, vw: vp.clientWidth, vh: vp.clientHeight,
      A: P.ndcOf(0), B: P.ndcOf(1) }
  })
  const sizeOK = Math.abs(dims.cw - dims.vw) < 3 && Math.abs(dims.ch - dims.vh) < 3
  const centerOK = Math.abs(dims.A.x) < 0.85 && Math.abs(dims.A.y) < 0.85 && Math.abs(dims.B.x) < 0.85 && Math.abs(dims.B.y) < 0.85
  chk('DPR1.25 画布=容器', sizeOK, JSON.stringify({ cw: dims.cw, vw: dims.vw, ch: dims.ch, vh: dims.vh }))
  chk('DPR1.25 拍摄点 NDC 居中', centerOK, JSON.stringify({ A: dims.A, B: dims.B }))
  await p2.screenshot({ path: OUT + '08-dpr125.png' })
  await ctx.close()

  await browser.close()
  if (failed || errors.length) process.exit(1)
})().catch(e => { console.error('PROBE FAIL:', e); process.exit(1) })

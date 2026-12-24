/* smoke37.js —— 十二视图冒烟 + 各票关键断言（2026-09-16 重建版）。
 *
 * 原 pw-t29/smoke37.js（票37 建立，42/43/45/46/47 逐票加码至 54 项）随 .scratch 清理事故丢失，
 * git 未跟踪无法恢复。本版按票 37-47 决议文档的断言脉络等价重建：
 *   A 区 12 项 · 十二视图签名（票37）
 *   B 区 7 项  · 场景库+品类（票36/37/35/40：ready 计数/南楼预览/courtyard 演示级/新建向导/品类切换+刷新保持）
 *   C 区 3 项  · 训练配置（票29/43：M3 任务场景联动/M2b 执行场景下拉/航线声明展示）
 *   E 区 2 项  · 防误飞帧一致性（票43 口径：航线声明×执行场景错配警告与消除）
 *   D 区 8 项  · 监控+回放（票29/34/36/40：任务场景绑定/HUD 推进/真模型+draco 200/M4 静态标注/跟随机体默认/回放级联+播放推进）
 *   G 区 6 项  · 轨迹线 Line2 运行时属性（票47：3px 屏宽/depthTest off/不吃雾/layer2/frustumCulled/instanceCount）
 *   F 区 16 项 · 编辑器（票33/42/46：打开/3D 拖拽/pan/fit 按钮+F 键/小地图联动收展/Shift 竖拖 HUD/底图/缩放自适应/节点恒定尺寸/绑定切景清空/跨度警告）
 *   Z 区 1 项  · 全程零页面错误
 *
 * 运行前提：本文件置于含 playwright-core 的目录（node 按脚本位置解析）；后端 8421 + Vite 5173 在跑。
 * 用法：node smoke37.js   （单一 GATE 出口：ALL-GREEN / FAIL n 项） */
const { chromium } = require('playwright-core')

const BASE = 'http://localhost:5173'
const SOUTH_TASK_LABEL = 't44-south-texture-ring' // 票44 纹理版南楼 M3 done
const CORRIDOR_TASK_LABEL = 't42-frame-check' // 票42 走廊 m2b done（有 trace，喂 G 区轨迹线）
const M4_TASK_LABEL = 'M4-velocity-Go2-2M' // 票34 M4 go2 静态呈现
const HOTEL_ROUTE = 't33-hotel-route' // 声明 replica_hotel_0（E/F 区用）

let pass = 0
let fail = 0
const failures = []
const t0 = Date.now()
function ok(name, cond, detail = '') {
  if (cond) { pass++; console.log(`  PASS ${name}`) }
  else { fail++; failures.push(name); console.log(`  FAIL ${name}${detail ? ' —— ' + detail : ''}`) }
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms))

async function bodyText(page) {
  return page.evaluate(() => document.body.innerText)
}
async function hasText(page, str) {
  return (await bodyText(page)).includes(str)
}
/** 找 .status-item/.form-row 内 label 文本匹配的 select 并选中 option（match=option 文本子串或值）。 */
function pickSelect(page, labelMatch, match) {
  return page.evaluate(([lm, m]) => {
    const items = [...document.querySelectorAll('.status-item, .form-row')]
    for (const it of items) {
      const lab = it.querySelector('.label, .form-label')
      const sel = it.querySelector('select')
      if (lab && sel && lab.textContent.trim().includes(lm)) {
        const opt = [...sel.options].find((o) => o.textContent.includes(m) || o.value === m)
        if (!opt) return { found: false, reason: 'option-not-found', options: [...sel.options].map((o) => o.textContent.trim()).slice(0, 10) }
        sel.value = opt.value
        sel.dispatchEvent(new Event('change'))
        return { found: true, value: opt.value, text: opt.textContent.trim() }
      }
    }
    return { found: false, reason: 'select-not-found' }
  }, [labelMatch, match])
}
/** 带重试的下拉选择（任务/场景列表异步加载）。 */
async function pickSelectRetry(page, labelMatch, match, tries = 12, waitMs = 2000) {
  for (let i = 0; i < tries; i++) {
    const r = await pickSelect(page, labelMatch, match)
    if (r.found) return r
    await sleep(waitMs)
  }
  return { found: false }
}
async function readSelectValue(page, labelMatch) {
  return page.evaluate((lm) => {
    const items = [...document.querySelectorAll('.status-item, .form-row')]
    for (const it of items) {
      const lab = it.querySelector('.label, .form-label')
      const sel = it.querySelector('select')
      if (lab && sel && lab.textContent.trim().includes(lm)) {
        const opt = sel.selectedOptions[0]
        return { value: sel.value, text: opt ? opt.textContent.trim() : '' }
      }
    }
    return null
  }, labelMatch)
}
async function hudVal(page, label) {
  const t = await page.evaluate((lm) => {
    const items = [...document.querySelectorAll('.status-item')]
    for (const it of items) {
      const lab = it.querySelector('.label')
      const val = it.querySelector('.val')
      if (lab && val && lab.textContent.trim() === lm) return val.textContent.trim()
    }
    return null
  }, label)
  const n = t ? parseFloat(t) : NaN
  return { raw: t, n }
}

async function main() {
  // 本机 ms-playwright 浏览器版本不齐（仅旧 1234 headless_shell）→ 用系统 Edge（Chromium 内核）
  const browser = await chromium.launch({
    headless: true,
    executablePath: 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
  })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  // 票46 反馈轮2：headless 默认 dismiss 会阻断切景清空确认 → 全局 accept
  page.on('dialog', (d) => d.accept().catch(() => {}))
  // 网络记录（D3/D4 资产 200 断言）
  const assetStatus = {}
  page.on('response', (r) => {
    const u = r.url()
    if (u.includes('/assets/robots/')) assetStatus[u.split('/assets/robots/')[1]] = r.status()
  })
  // 页面错误收集（Z 区；已知良性噪声过滤）
  const pageErrors = []
  const consoleErrors = []
  page.on('pageerror', (e) => pageErrors.push(String(e)))
  page.on('console', (m) => {
    if (m.type() === 'error') consoleErrors.push(m.text())
  })
  const benign = /favicon|net::ERR_ABORTED|WebSocket|sock|ResizeObserver|Failed to load resource.*40[34]/i

  /* ============ A 区 · 十二视图签名（票37） ============ */
  console.log('—— A 区 · 十二视图签名 ——')
  try {
    const views = [
      ['/', '任务中心', '最近训练任务'],
      ['/scenes', '场景管理', '场景资产'],
      ['/training', '仿真训练配置', '训练链路'],
      ['/monitor', '训练监控', '选择任务'],
      ['/strategy', '策略中心', null],
      ['/devices', '设备管理', null],
      ['/replay', '仿真回放', '已完成任务'],
      ['/evidence', '证据中心', null],
      ['/route-editor', '航线编辑器', '俯视编辑平面'],
      ['/industry', '行业中心', null],
      ['/compute', '算力中心', null],
      ['/ai-tasks', 'AI 任务中心', null],
    ]
    for (let i = 0; i < views.length; i++) {
      const [path, h1, extra] = views[i]
      await page.goto(BASE + path, { waitUntil: 'domcontentloaded' })
      await sleep(900)
      const txt = await bodyText(page)
      const gotH1 = await page.evaluate(() => document.querySelector('h1')?.textContent.trim() ?? '')
      ok(`A${String(i + 1).padStart(2, '0')} 视图签名 ${path}`, gotH1 === h1 && (extra === null || txt.includes(extra)),
        `h1="${gotH1}" extra=${extra}${extra && !txt.includes(extra) ? '(缺失)' : ''}`)
    }
  } catch (e) { ok('A 区执行', false, String(e)) }

  /* ============ B 区 · 场景库+品类（票36/37/35/40） ============ */
  console.log('—— B 区 · 场景库+品类 ——')
  try {
    await page.goto(BASE + '/scenes', { waitUntil: 'domcontentloaded' })
    await page.waitForSelector('.scene-card', { timeout: 15000 })
    await sleep(800)
    const statTxt = await bodyText(page)
    const cardCount = await page.locator('.scene-card').count()
    ok('B01 场景资产≥12 且统计含「6 可用」', cardCount >= 12 && statTxt.includes('6 可用'), `cards=${cardCount}`)
    // 票51:mill19_building 纯 splat 场景注册后可用数 5→6,断言同步
    ok('B01b mill19_building 纯 splat 场景入库', statTxt.includes('mill19_building'), ``)
    // 南楼卡片点击 → 3D 预览加载（20.7MB 纹理 glb，等待并确认无「加载失败」）
    await page.evaluate(() => {
      const cards = [...document.querySelectorAll('.scene-card')]
      cards.find((c) => c.textContent.includes('south_building_recon'))?.click()
    })
    await sleep(10000)
    const canvasCount = await page.locator('canvas').count()
    const southFail = statTxt.includes('glb 加载失败')
    ok('B02 south_building_recon 卡片预览加载', canvasCount >= 1 && !southFail, `canvas=${canvasCount}`)
    // courtyard 演示级徽标 + 悬浮注记（title 属性，票36）
    const demoBadge = await page.evaluate(() => {
      const cards = [...document.querySelectorAll('.scene-card')]
      const c = cards.find((el) => el.textContent.includes('courtyard_recon'))
      const badge = c?.querySelector('.tag.warn')
      return badge ? { title: badge.getAttribute('title') ?? '' } : null
    })
    ok('B03 courtyard 演示级徽标+注记', !!demoBadge && demoBadge.title.includes('采集覆盖'), `title="${demoBadge?.title?.slice(0, 30) ?? ''}"`)
    // 新建场景向导四路径（票28/37）
    const wizardOpts = await page.locator('.wizard-option').count()
    ok('B04 新建场景向导四路径', wizardOpts === 4, `options=${wizardOpts}`)
    // 品类切换（票35）：机器狗 → 训练页链路组只剩 M4
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.cat-btn')].find((b) => b.textContent.includes('机器狗'))
      btn?.click()
    })
    await sleep(600)
    await page.goto(BASE + '/training', { waitUntil: 'domcontentloaded' })
    await sleep(1000)
    // 链路 radio 只在「训练链路」小节（M4 profile 的 default/velocity 也是 checkbox-item，勿混）
    const radios = await page.evaluate(() => {
      const sec = [...document.querySelectorAll('.config-section')]
        .find((s) => s.querySelector('.config-section-title')?.textContent.includes('训练链路'))
      return [...(sec?.querySelectorAll('input[type=radio]') ?? [])].map((r) => r.value)
    })
    ok('B05 品类机器狗 → 训练链路只剩 M4', radios.length === 1 && radios[0] === 'm4', `radios=${JSON.stringify(radios)}`)
    // 刷新保持（sessionStorage）
    await page.reload({ waitUntil: 'domcontentloaded' })
    await sleep(1000)
    const catActive = await page.evaluate(() => document.querySelector('.cat-btn.active')?.textContent.trim() ?? '')
    ok('B06 刷新后品类保持机器狗', catActive === '机器狗', `active="${catActive}"`)
    // 切回无人机 → M2a 默认
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.cat-btn')].find((b) => b.textContent.includes('无人机'))
      btn?.click()
    })
    await sleep(800)
    const checked = await page.evaluate(() => {
      const sec = [...document.querySelectorAll('.config-section')]
        .find((s) => s.querySelector('.config-section-title')?.textContent.includes('训练链路'))
      return sec?.querySelector('input[type=radio]:checked')?.value ?? ''
    })
    ok('B07 切回无人机 → M2a 默认选中', checked === 'm2a', `checked="${checked}"`)
  } catch (e) { ok('B 区执行', false, String(e)) }

  /* ============ C 区 · 训练配置（票29/43） ============ */
  console.log('—— C 区 · 训练配置 ——')
  try {
    // M3：任务场景下拉含南楼，选中后预览 pane-tag 跟随（双向联动，票29）
    await page.evaluate(() => {
      const input = [...document.querySelectorAll('input[type=radio]')].find((r) => r.value === 'm3')
      input?.click()
    })
    await sleep(800)
    const c1 = await pickSelectRetry(page, '场景（与左侧预览联动', 'south_building_recon')
    ok('C01a M3 任务场景下拉含南楼', c1.found)
    let previewTag = ''
    for (let i = 0; i < 10; i++) {
      previewTag = await page.evaluate(() => document.querySelector('.pane-tag')?.textContent.trim() ?? '')
      if (previewTag.includes('south_building_recon')) break
      await sleep(2000)
    }
    ok('C01b M3 选南楼 → 预览跟随', previewTag.includes('south_building_recon'), `pane-tag="${previewTag}"`)
    // M2b：执行场景下拉（票43 泛化，''=走廊默认 + ready 实景）
    await page.evaluate(() => {
      const input = [...document.querySelectorAll('input[type=radio]')].find((r) => r.value === 'm2b')
      input?.click()
    })
    await sleep(800)
    const exec = await readSelectValue(page, '执行场景')
    const execOpts = await page.evaluate(() => {
      const items = [...document.querySelectorAll('.form-row')]
      for (const it of items) {
        const lab = it.querySelector('.form-label')
        const sel = it.querySelector('select')
        if (lab && sel && lab.textContent.trim().startsWith('执行场景')) return [...sel.options].map((o) => o.value)
      }
      return []
    })
    ok('C02 M2b 执行场景下拉（走廊默认+4 实景）', !!exec && ['courtyard_recon', 'replica_hotel_0', 'replica_office_0', 'south_building_recon'].every((s) => execOpts.includes(s)) && execOpts.includes(''),
      `value="${exec?.value}" opts=${JSON.stringify(execOpts)}`)
    // 航线下拉含走廊基线与 hotel 声明航线（括号声明展示）
    const wpSel = await readSelectValue(page, '航线（')
    const wpOpts = await page.evaluate(() => {
      const items = [...document.querySelectorAll('.form-row')]
      for (const it of items) {
        const lab = it.querySelector('.form-label')
        const sel = it.querySelector('select')
        if (lab && sel && lab.textContent.trim().startsWith('航线（')) return [...sel.options].map((o) => o.textContent.trim())
      }
      return []
    })
    ok('C03 航线下拉含 corridor-sweep 与 t33-hotel-route（声明）',
      wpOpts.some((t) => t.startsWith('corridor-sweep-')) && wpOpts.some((t) => t.startsWith(HOTEL_ROUTE) && t.includes('replica_hotel_0')),
      `got=${JSON.stringify(wpOpts.slice(0, 6))}`)
  } catch (e) { ok('C 区执行', false, String(e)) }

  /* ============ E 区 · 防误飞帧一致性（票43 口径） ============ */
  console.log('—— E 区 · 防误飞 ——')
  try {
    // 选声明 hotel 的航线 + 执行场景保持走廊 → 「不一致」警告
    await pickSelect(page, '航线（', HOTEL_ROUTE)
    await sleep(1200)
    const warn1 = await hasText(page, '不一致')
    ok('E01 航线声明×执行场景错配 → 警告拦截', warn1)
    // 执行场景切到声明场景 → 警告消失
    await pickSelect(page, '执行场景', 'replica_hotel_0')
    await sleep(1500)
    const warn2 = await hasText(page, '不一致')
    ok('E02 执行场景对齐 → 警告消失', !warn2)
    // 还原执行场景为走廊（避免影响后续）
    await pickSelect(page, '执行场景', '电力走廊')
    await sleep(500)
  } catch (e) { ok('E 区执行', false, String(e)) }

  /* ============ D 区（前半）· 监控（票29/34/40/44） ============ */
  console.log('—— D 区 · 监控+回放 ——')
  try {
    await page.goto(BASE + '/monitor', { waitUntil: 'domcontentloaded' })
    await sleep(2500)
    const d1 = await pickSelectRetry(page, '任务', SOUTH_TASK_LABEL)
    ok('D01a 监控任务下拉可选南楼环飞', d1.found)
    // 任务场景 chip + 南楼 bbox 真实米制（票44：40.5×18.0×22.6m，Y-up）
    let chip = ''
    let bboxOk = false
    for (let i = 0; i < 20; i++) {
      chip = (await hudVal(page, '场景')).raw ?? ''
      const bbox = await page.evaluate(() => window.__platDebug?.bbox?.size ?? null)
      if (bbox && bbox.x) {
        const maxDim = Math.max(bbox.x, bbox.y, bbox.z)
        // 票56:先验量级再验场景——监控默认任务(最新 done)的场景 glb 可能先于所选任务
        // 装载完成,旧场景 bbox 会毒化首轮读取;量级不达标继续轮询,直到南楼 bbox 落地
        if (!(maxDim > 32 && maxDim < 50)) { await sleep(2000); continue }
        bboxOk = true // 真实量级（任意单位旧版 ~6.9）
        chip = await page.evaluate(() => {
          const items = [...document.querySelectorAll('.status-item')]
          const it = items.find((el) => el.textContent.includes('任务场景'))
          return it?.textContent.trim() ?? ''
        })
        if (chip.includes('south_building_recon')) break
      }
      await sleep(2000)
    }
    ok('D01b 任务场景绑定 south_building_recon', chip.includes('south_building_recon'), `chip="${chip}"`)
    ok('D01c 南楼 bbox 真实米制（票44）', bboxOk)
    // HUD T+ 推进（done 任务 REST 回放 25Hz）
    const t1 = await hudVal(page, 'T+')
    await sleep(3500)
    const t2 = await hudVal(page, 'T+')
    ok('D02 HUD T+ 回放推进', Number.isFinite(t1.n) && Number.isFinite(t2.n) && t2.n - t1.n > 0.5, `T+ ${t1.raw} → ${t2.raw}`)
    // 跟随机体默认开（票34）
    const followTxt = await page.evaluate(() => {
      const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('跟随机体'))
      return btn?.textContent.trim() ?? ''
    })
    ok('D06 跟随机体默认「开」', followTxt.includes('开'), `"${followTxt}"`)
  } catch (e) { ok('D 前半执行', false, String(e)) }

  /* ============ G 区 · 轨迹线 Line2 运行时属性（票47） ============ */
  console.log('—— G 区 · 轨迹线（Line2） ——')
  try {
    // 走廊任务（view.scene=走廊场景，轨迹线挂在其中）→ 回放推进写入段缓冲
    const g0 = await pickSelectRetry(page, '任务', CORRIDOR_TASK_LABEL)
    ok('G00 走廊任务可选', g0.found)
    let trail = null
    for (let i = 0; i < 15; i++) {
      trail = await page.evaluate(() => {
        const d = window.__platDebug
        if (!d?.view?.scene) return null
        const line = d.view.scene.value.children.find((o) => o.type === 'Line2')
        if (!line) return null
        const cam = d.view.camera.value
        return {
          type: line.type,
          linewidth: line.material.linewidth,
          worldUnits: line.material.worldUnits,
          depthTest: line.material.depthTest,
          fog: line.material.fog,
          layerMask: line.layers.mask,
          camMask: cam ? cam.layers.mask : -1,
          frustumCulled: line.frustumCulled,
          renderOrder: line.renderOrder,
          instanceCount: line.geometry.instanceCount ?? 0,
        }
      })
      if (trail && trail.instanceCount > 0) break
      await sleep(2000)
    }
    ok('G01 轨迹线为 Line2 且在场景中', !!trail && trail.type === 'Line2', JSON.stringify(trail))
    if (trail) {
      ok('G02 linewidth=3 屏幕恒定（worldUnits=false）', trail.linewidth === 3 && trail.worldUnits === false)
      ok('G03 depthTest=false 常显 + fog=false 不吃雾', trail.depthTest === false && trail.fog === false)
      ok('G04 轨迹线 layer2 + 主相机 enable(2)（FPV/小地图 layer0 不渲染）', trail.layerMask === 4 && (trail.camMask & 4) === 4, `line=${trail.layerMask} cam=${trail.camMask}`)
      ok('G05 frustumCulled=false + renderOrder 置顶', trail.frustumCulled === false && trail.renderOrder === 10)
      ok('G06 段缓冲已写入（instanceCount>0）', trail.instanceCount > 0, `count=${trail.instanceCount}`)
    }
  } catch (e) { ok('G 区执行', false, String(e)) }

  /* ============ D 区（后半）· M4 静态 + 网络资产 ============ */
  try {
    const d5 = await pickSelectRetry(page, '任务', M4_TASK_LABEL)
    await sleep(4000)
    const m4Txt = await bodyText(page)
    const go2Model = (await hudVal(page, '机体')).raw ?? ''
    ok('D05 M4 Go2 静态呈现+如实标注', d5.found && go2Model.includes('go2') && m4Txt.includes('机体静态呈现'), `机体="${go2Model}"`)
    ok('D03 x500.glb + draco 解码器 200',
      Object.entries(assetStatus).filter(([u]) => u.includes('x500')).some(([, s]) => s === 200) &&
      Object.keys(assetStatus).some((u) => u.includes('draco') && assetStatus[u] === 200),
      JSON.stringify(assetStatus))
    ok('D04 go2.glb 200', Object.entries(assetStatus).filter(([u]) => u.includes('go2')).some(([, s]) => s === 200))
    // 回放页：南楼级联 + 播放推进（票29/40）
    await page.goto(BASE + '/replay', { waitUntil: 'domcontentloaded' })
    await sleep(2500)
    await pickSelectRetry(page, '场景', 'south_building_recon')
    await sleep(1500)
    const rpChip = await page.evaluate(() => {
      const items = [...document.querySelectorAll('.status-item')]
      const it = items.find((el) => el.textContent.includes('任务场景'))
      return it?.textContent.trim() ?? ''
    })
    ok('D07a 回放场景过滤 → 任务场景 south', rpChip.includes('south_building_recon'), `chip="${rpChip}"`)
    const s1 = await hudVal(page, '样本')
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.trim() === '播放')
      btn?.click()
    })
    await sleep(3500)
    const s2 = await hudVal(page, '样本')
    ok('D07b 回放播放 → 样本推进', s1.raw !== null && s1.raw !== '—' && s2.raw !== s1.raw, `${s1.raw} → ${s2.raw}`)
    const timeLabel = await page.evaluate(() => document.querySelector('.time-label')?.textContent.trim() ?? '')
    ok('D08 回放 T+ 时间标签', /^T\+[\d.]+s/.test(timeLabel), `"${timeLabel}"`)
  } catch (e) { ok('D 后半执行', false, String(e)) }

  /* ============ F 区 · 航线编辑器（票33/42/46） ============ */
  console.log('—— F 区 · 航线编辑器 ——')
  try {
    await page.goto(BASE + '/route-editor', { waitUntil: 'domcontentloaded' })
    await sleep(2000)
    const hasDbg = await page.evaluate(() => !!window.__routeDebug)
    // F01 打开走廊航线（下拉驱动，票46 口径）
    await pickSelectRetry(page, '打开', 'corridor-sweep-1783')
    await sleep(1500)
    const rs = await page.evaluate(() => {
      const d = window.__routeDebug
      return { n: d.route.wps.length, scene: d.route.scene, x: d.route.wps[0]?.x, y: d.route.wps[0]?.y }
    })
    ok('F01 打开 corridor-sweep-1783（航点>0·走廊声明）', hasDbg && rs.n > 0 && (rs.scene ?? '').includes('走廊'), `n=${rs.n} scene="${rs.scene}"`)
    // F11 走廊缩放档（票46②：corridor 5~900）
    const lim1 = await page.evaluate(() => {
      const c = window.__routeDebug.view.controls.value
      return { min: c.minDistance, max: c.maxDistance }
    })
    ok('F11 走廊 min/max=5/900 自适应', lim1.min === 5 && lim1.max === 900, JSON.stringify(lim1))
    // F02 进 3D（入口一次性 fit，票42）
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('3D 预览'))
      btn?.click()
    })
    await sleep(2500)
    const in3d = await page.evaluate(() => {
      const tag = [...document.querySelectorAll('.pane-tag')].some((t) => t.textContent.includes('3D 编辑'))
      const dbg = window.__routeDebug
      return { tag, cam: !!dbg.view.camera.value, meshes: dbg.wpMeshes.length }
    })
    ok('F02 3D 模式进入（tag+相机+节点网格）', in3d.tag && in3d.cam && in3d.meshes === rs.n, JSON.stringify(in3d))
    // F03 拾取拖拽（票33：raycaster 拾取拖拽改 x-y）
    const p1 = await page.evaluate(() => {
      const d = window.__routeDebug
      const cam = d.view.camera.value
      const r = d.view.renderer.value.domElement.getBoundingClientRect()
      const v = d.wpMeshes[0].position.clone().project(cam)
      return { x: r.left + (v.x * 0.5 + 0.5) * r.width, y: r.top + (-v.y * 0.5 + 0.5) * r.height, wx: d.route.wps[0].x, wy: d.route.wps[0].y }
    })
    await page.mouse.move(p1.x, p1.y)
    await page.mouse.down()
    await page.mouse.move(p1.x + 70, p1.y - 45, { steps: 10 })
    await page.mouse.up()
    await sleep(800)
    const rs2 = await page.evaluate(() => ({ x: window.__routeDebug.route.wps[0].x, y: window.__routeDebug.route.wps[0].y }))
    ok('F03 3D 拾取拖拽改航点', Math.abs(rs2.x - p1.wx) > 0.01 || Math.abs(rs2.y - p1.wy) > 0.01, `(${p1.wx},${p1.wy})→(${rs2.x},${rs2.y})`)
    // F04 右键 pan（票46② enablePan）
    const tg1 = await page.evaluate(() => { const c = window.__routeDebug.view.controls.value; return { x: c.target.x, y: c.target.y, z: c.target.z } })
    const box = await page.locator('.preview3d').boundingBox()
    await page.mouse.move(box.x + box.width / 2, box.y + box.height / 2)
    await page.mouse.down({ button: 'right' })
    await page.mouse.move(box.x + box.width / 2 - 120, box.y + box.height / 2 - 60, { steps: 8 })
    await page.mouse.up({ button: 'right' })
    await sleep(600)
    const tg2 = await page.evaluate(() => { const c = window.__routeDebug.view.controls.value; return { x: c.target.x, y: c.target.y, z: c.target.z } })
    ok('F04 右键平移（pan）', Math.hypot(tg2.x - tg1.x, tg2.y - tg1.y, tg2.z - tg1.z) > 0.5, JSON.stringify([tg1, tg2]))
    // F05 适配场景按钮（fit 航线∪实景 bbox）
    const dist = () => page.evaluate(() => {
      const d = window.__routeDebug
      const c = d.view.controls.value
      return d.view.camera.value.position.distanceTo(c.target)
    })
    const d1v = await dist()
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('适配场景'))
      btn?.click()
    })
    await sleep(1200)
    const d2v = await dist()
    ok('F05 适配场景按钮 → 相机 fit', Math.abs(d2v - d1v) > 1, `dist ${d1v.toFixed(1)}→${d2v.toFixed(1)}`)
    // F06 F 键 fit（输入框未聚焦时）
    await page.mouse.down({ button: 'right' })
    await page.mouse.move(box.x + box.width / 2 + 150, box.y + box.height / 2, { steps: 8 })
    await page.mouse.up({ button: 'right' })
    await sleep(400)
    const d3v = await dist()
    await page.keyboard.press('f')
    await sleep(1200)
    const d4v = await dist()
    ok('F06 F 键一键 fit', Math.abs(d4v - d3v) > 1, `dist ${d3v.toFixed(1)}→${d4v.toFixed(1)}`)
    // F12 节点屏幕恒定尺寸（票46①+反馈轮：scale=max(0.25, d/140)）
    const sizeOk = await page.evaluate(() => {
      const d = window.__routeDebug
      const cam = d.view.camera.value
      return d.wpMeshes.every((m) => {
        const expected = Math.max(0.25, cam.position.distanceTo(m.position) / 140)
        return Math.abs(m.scale.x - expected) / expected < 0.15
      })
    })
    ok('F12 节点逐帧距离补偿（ref140·下限0.25）', sizeOk)
    // F07 小地图 + 双高亮联动（票46④）
    const mini = await page.locator('.map-wrap.minimap').isVisible()
    let selAfter = -2
    if (mini) {
      // 命中圆 = fill="transparent" 的 r=14 大圆（指北针也是 r=14，勿混选）
      const hit = page.locator('.map-wrap.minimap circle[r="14"][fill="transparent"]').first()
      await hit.click({ force: true })
      await sleep(600)
      selAfter = await page.evaluate(() => window.__routeDebug.selectedIdx)
    }
    const hl = await page.evaluate(() => !!document.querySelector('.map-wrap.minimap circle[fill="#4dbfaa"]'))
    ok('F07 小地图点击航点 → 2D/3D 选中联动', mini && selAfter >= 0 && hl, `sel=${selAfter} hl=${hl}`)
    // F08 收起/展开
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.minimap-head button')].find((b) => b.textContent.includes('收起'))
      btn?.click()
    })
    await sleep(400)
    const hidden = !(await page.locator('.map-wrap.minimap').isVisible().catch(() => false))
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('.pane-actions button')].find((b) => b.textContent.includes('2D 小地图'))
      btn?.click()
    })
    await sleep(400)
    const shown = await page.locator('.map-wrap.minimap').isVisible()
    ok('F08 小地图收起/展开', hidden && shown, `hidden=${hidden} shown=${shown}`)
    // F09 Shift 竖拖改高度 + HUD（票46③）
    const p3 = await page.evaluate(() => {
      const d = window.__routeDebug
      const idx = d.selectedIdx >= 0 ? d.selectedIdx : 0
      const cam = d.view.camera.value
      const r = d.view.renderer.value.domElement.getBoundingClientRect()
      const v = d.wpMeshes[idx].position.clone().project(cam)
      return { idx, x: r.left + (v.x * 0.5 + 0.5) * r.width, y: r.top + (-v.y * 0.5 + 0.5) * r.height, z: d.route.wps[idx].z }
    })
    await page.mouse.move(p3.x, p3.y)
    await page.mouse.down()
    await page.keyboard.down('Shift')
    await page.mouse.move(p3.x, p3.y - 90, { steps: 10 })
    const hudVisible = await page.locator('.drag-hud').isVisible().catch(() => false)
    const hudMode = hudVisible ? await page.locator('.drag-hud').textContent() : ''
    await page.keyboard.up('Shift')
    await page.mouse.up()
    await sleep(500)
    const z2 = await page.evaluate((i) => window.__routeDebug.route.wps[i].z, p3.idx)
    ok('F09 Shift 竖拖 HUD+高度变化', hudVisible && hudMode.includes('高度模式') && Math.abs(z2 - p3.z) > 0.01,
      `hud=${hudVisible} z ${p3.z}→${z2}`)
    // F13 航线↔场景绑定（票46 反馈轮2：打开航线自动跟随 # SCENE）
    await pickSelect(page, '打开', HOTEL_ROUTE)
    await sleep(2000)
    const sceneBind = await page.evaluate(() => window.__routeDebug.route.scene)
    ok('F13 打开航线 → 场景自动跟随声明', sceneBind === 'replica_hotel_0', `scene="${sceneBind}"`)
    // F14 切景清空（confirm 已全局 accept）
    await pickSelect(page, '坐标系场景', 'south_building_recon')
    await sleep(1500)
    const after = await page.evaluate(() => ({ n: window.__routeDebug.route.wps.length, scene: window.__routeDebug.route.scene }))
    ok('F14 切景确认 → 航点清空+场景切换', after.n === 0 && after.scene === 'south_building_recon', JSON.stringify(after))
    // F10 俯视快照底图（票46④：south 有 glb → underlay 生成）
    let underlay = null
    for (let i = 0; i < 20; i++) {
      underlay = await page.evaluate(() => window.__routeDebug.underlay)
      if (underlay) break
      await sleep(2000)
    }
    ok('F10 实景俯视快照底图生成', !!underlay && !!underlay.url, underlay ? 'url 空' : 'underlay=null（超时）')
    // F16 实景缩放档（票46②：replica 0.5~max(150, r×6)）
    const lim2 = await page.evaluate(() => {
      const c = window.__routeDebug.view.controls.value
      return { min: c.minDistance, max: c.maxDistance }
    })
    ok('F16 实景 min=0.5·max≥150 自适应', lim2.min === 0.5 && lim2.max >= 150, JSON.stringify(lim2))
    // F15 重铺 ±70m 航点 → 跨度警告（票46 反馈②：span>3×足迹）
    for (const [xx, yy] of [[70, 70], [-70, -70]]) {
      await page.evaluate(() => {
        const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('末尾添加'))
        btn?.click()
      })
      await sleep(400)
      await page.evaluate(([vx, vy]) => {
        const inputs = [...document.querySelectorAll('.wp-grid input')]
        const setV = (el, v) => {
          el.value = String(v)
          el.dispatchEvent(new Event('input'))
        }
        setV(inputs[0], vx)
        setV(inputs[1], vy)
      }, [xx, yy])
      await sleep(400)
    }
    const spanWarn = await page.locator('.span-warn').isVisible().catch(() => false)
    ok('F15 跨度警告（航线≫场景，如实不拦截）', spanWarn)
  } catch (e) { ok('F 区执行', false, String(e)) }

  /* ============ Z 区 · 全程零页面错误 ============ */
  console.log('—— Z 区 · 页面错误 ——')
  const realPageErrors = pageErrors.filter((e) => !benign.test(e))
  const realConsoleErrors = consoleErrors.filter((e) => !benign.test(e))
  ok('Z01 全程零页面错误', realPageErrors.length === 0 && realConsoleErrors.length === 0,
    `page=${JSON.stringify(realPageErrors.slice(0, 3))} console=${JSON.stringify(realConsoleErrors.slice(0, 5))}`)

  await browser.close()
  const total = pass + fail
  const secs = ((Date.now() - t0) / 1000).toFixed(0)
  console.log(`\n===== smoke37 重建版 GATE：${pass}/${total} PASS，${fail} FAIL，用时 ${secs}s =====`)
  if (fail) { console.log('失败项：\n - ' + failures.join('\n - ')); process.exit(1) }
  console.log('ALL-GREEN')
}

main().catch((e) => { console.error('SMOKE-CRASH:', e); process.exit(1) })

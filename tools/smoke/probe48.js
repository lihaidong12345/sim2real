const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票48 探针:监控页 platDebug 摆机位拍南楼 mesh(票44 纹理 glb)立面近景,只截 3D 画布。
 * 前后两个立面各一张 + 一张斜视,输出到 evidence/t48-3dgs-pilot/mesh/。
 * 运行:cd tools/smoke && node probe48.js (需后端8421+Vite5173) */
const { chromium } = require('playwright-core')
const EV = RP('.scratch/evidence/t48-3dgs-pilot/mesh')
const TASK = 'a91195a4' // t44-south-texture-ring

async function main() {
  require('fs').mkdirSync(EV, { recursive: true })
  const browser = await chromium.launch({ headless: true, executablePath: 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe' })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(3000)
  let selOk = false
  for (let i = 0; i < 15 && !selOk; i++) {
    selOk = await page.evaluate((pfx) => {
      const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.value.startsWith(pfx)))
      if (!sel) return false
      sel.value = [...sel.options].find((o) => o.value.startsWith(pfx)).value
      sel.dispatchEvent(new Event('change'))
      return sel.value.startsWith(pfx)
    }, TASK)
    if (!selOk) await page.waitForTimeout(2000)
  }
  console.log('task selected:', selOk)
  // 等场景加载(platDebug.bbox 出现 = replica 场景 ready)
  let bbox = null
  for (let i = 0; i < 25 && !bbox; i++) {
    bbox = await page.evaluate(() => window.__platDebug?.bbox ?? null)
    if (!bbox) await page.waitForTimeout(2000)
  }
  if (!bbox) { console.error('NO-BBOX'); process.exit(1) }
  console.log('bbox', JSON.stringify(bbox))
  // 关跟随机体
  await page.evaluate(() => {
    const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('跟随机体'))
    if (btn && btn.textContent.includes('开')) btn.click()
  })
  await page.waitForTimeout(800)
  // 主 3D 画布 = 面积最大的 canvas（小地图/深度图都是小画布）
  const box = await page.evaluate(() => {
    const cs = [...document.querySelectorAll('canvas')]
    let best = null, area = 0
    for (const c of cs) { const a = c.clientWidth * c.clientHeight; if (a > area) { area = a; best = c } }
    const r = best.getBoundingClientRect()
    return { x: r.x, y: r.y, width: r.width, height: r.height }
  })
  const canvas = await page.evaluateHandle(() => {
    const cs = [...document.querySelectorAll('canvas')]
    let best = null, area = 0
    for (const c of cs) { const a = c.clientWidth * c.clientHeight; if (a > area) { area = a; best = c } }
    return best
  })
  const shot = async (name) => {
    await page.screenshot({ path: `${EV}/${name}.png`, clip: { x: box.x, y: box.y, width: box.width, height: box.height } })
    console.log('shot', name)
  }
  const pose = ([px, py, pz, tx, ty, tz]) => page.evaluate(([p, t]) => {
    const d = window.__platDebug
    d.view.camera.value.position.set(...p)
    d.view.controls.value.target.set(...t)
    d.view.controls.value.update()
  }, [[px, py, pz], [tx, ty, tz]])
  const cx = (bbox.min.x + bbox.max.x) / 2
  const cy = (bbox.min.y + bbox.max.y) / 2
  const cz = (bbox.min.z + bbox.max.z) / 2
  const span = Math.max(bbox.max.x - bbox.min.x, bbox.max.z - bbox.min.z)
  const dist = span * 1.15
  // +z 面斜视 / -z 面斜视 / 正面近景(更近)
  await pose([cx - dist * 0.45, cy + span * 0.12, cz + dist * 0.85, cx, cy, cz])
  await page.waitForTimeout(1200); await shot('mesh-facade-zplus')
  await pose([cx - dist * 0.45, cy + span * 0.12, cz - dist * 0.85, cx, cy, cz])
  await page.waitForTimeout(1200); await shot('mesh-facade-zminus')
  await pose([cx + dist * 0.5, cy + span * 0.2, cz + dist * 0.6, cx, cy - span * 0.05, cz])
  await page.waitForTimeout(1200); await shot('mesh-facade-oblique')
  await browser.close()
  console.log('DONE')
}
main().catch((e) => { console.error('PROBE-CRASH:', e); process.exit(1) })

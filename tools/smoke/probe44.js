const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票44 judge 证据探针(整合恢复版;原 pw-t29 版散补丁合流)。
 * 01 场景库 3D 预览默认视角 / 02 空中轨道 / 03 立面近景(鼠标拖拽,预览页无 platDebug)
 * 04 监控回放跟随 / 05 监控高空全景 / 06-07 东南高位斜视(platDebug 摆机位,glTF Y-up 坐标)。
 * 运行前提:本文件须置于含 playwright-core 依赖的目录(node 解析按脚本位置)。 */
const { chromium } = require('playwright-core')
const EV = RP('.scratch/evidence/t44-south-upgrade')
const TASK = 'a91195a4' // t44-south-texture-ring(新场景 M3 done)

async function main() {
  require('fs').mkdirSync(EV, { recursive: true })
  const browser = await chromium.launch({ headless: true })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  const shot = (n) => page.screenshot({ path: `${EV}/${n}.png` })

  await page.goto('http://localhost:5173/scenes', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(3000)
  await page.evaluate(() => {
    const cards = [...document.querySelectorAll('.scene-card')]
    cards.find((c) => c.textContent.includes('south_building_recon')).click()
  })
  await page.waitForTimeout(8000)
  await shot('01-south-textured-preview')

  const canvas = await page.$('canvas')
  const box = await canvas.boundingBox()
  const cx = box.x + box.width / 2, cy = box.y + box.height / 2
  await page.mouse.move(cx, cy); await page.mouse.down()
  await page.mouse.move(cx - 180, cy - 60, { steps: 12 }); await page.mouse.up()
  await page.waitForTimeout(600); await shot('02-south-aerial')
  await page.mouse.wheel(0, -600); await page.waitForTimeout(600)
  await page.mouse.down(); await page.mouse.move(cx + 90, cy + 30, { steps: 10 }); await page.mouse.up()
  await page.waitForTimeout(600); await shot('03-south-facade-closeup')

  await page.goto('http://localhost:5173/monitor', 3000)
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
  console.log('monitor task selected:', selOk)
  await page.waitForTimeout(75000)
  await shot('04-monitor-textured-replay')

  const hasDbg = await page.evaluate(() => !!(window.__platDebug && window.__platDebug.view && window.__platDebug.view.camera))
  if (hasDbg) {
    await page.evaluate(() => {
      const btn = [...document.querySelectorAll('button')].find((b) => b.textContent.includes('跟随机体'))
      if (btn && btn.textContent.includes('开')) btn.click()
    })
    await page.waitForTimeout(800)
    const views = [
      ['05-monitor-aerial-overview', [45, 40, 35], [0, 0, 4]],
      ['06-same-viewpoint-vs-photo', [2, 13, -42], [-3, 7, -2]],
      ['07-facade-oblique', [26, 24, 40], [-4, 6, 0]],
    ]
    for (const [name, pos, tgt] of views) {
      await page.evaluate(([p, t]) => {
        const d = window.__platDebug
        d.view.camera.value.position.set(...p)
        d.view.controls.value.target.set(...t)
        d.view.controls.value.update()
      }, [pos, tgt])
      await page.waitForTimeout(1200)
      await shot(name)
    }
  }
  await browser.close()
  console.log('DONE')
}
main().catch((e) => { console.error('PROBE-CRASH:', e); process.exit(1) })

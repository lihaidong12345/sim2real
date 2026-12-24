const path = require('path');
const REPO = path.resolve(__dirname, '..', '..');
const RP = (p) => path.join(REPO, p);
/* 票49 终审:把站立假设的楼体线框(world 系,经页面相机投影)画到截图上对质。
   红线=世界竖直轴(过楼心 4~24m);绿框=站立楼体包围盒(glb z 8.5~19.6);
   若红线穿楼体竖向、绿框贴住楼体 => 楼站立,读感问题;若错位 90° => 楼真躺。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
const OUT = RP('.scratch/evidence/t48-3dgs-pilot/')
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(4000)
  await page.selectOption('select.form-input[style*="220px"]', 'south_building_recon')
  await page.waitForTimeout(7000)
  const btn = page.locator('button:has-text("呈现：")')
  for (let i = 0; i < 30 && (await btn.count()) === 0; i++) await page.waitForTimeout(1000)
  if (!(await btn.count())) { console.log('NO TOGGLE'); await browser.close(); return }
  await btn.click()
  for (let i = 0; i < 25; i++) {
    const label = await btn.textContent()
    if (label.includes('splat') && !label.includes('加载中')) break
    await page.waitForTimeout(1000)
  }
  await page.waitForTimeout(2500)
  // 水平正立面机位
  await page.evaluate(() => {
    const v = window.__platDebug.view
    v.controls.value.target.set(0, 12.4, 0)
    v.camera.value.position.set(-58.1, 12.4, -14.8)
    v.controls.value.update()
  })
  await page.waitForTimeout(1200)
  await page.evaluate(() => {
    const v = window.__platDebug.view
    const cam = v.camera.value
    const canvas = v.renderer.value.domElement
    const r = canvas.getBoundingClientRect()
    const proj = (x, y, z) => {
      const p = new cam.position.constructor(x, y, z).project(cam)
      return [(r.left + ((p.x + 1) / 2) * r.width), (r.top + ((1 - p.y) / 2) * r.height)]
    }
    const ov = document.createElement('canvas')
    ov.width = window.innerWidth; ov.height = window.innerHeight
    ov.style.cssText = 'position:fixed;inset:0;z-index:9999;pointer-events:none'
    document.body.appendChild(ov)
    const g = ov.getContext('2d')
    const line = (a, b, color, width) => {
      g.strokeStyle = color; g.lineWidth = width || 2
      g.beginPath(); g.moveTo(...proj(...a)); g.lineTo(...proj(...b)); g.stroke()
    }
    // 世界竖直轴(过楼心)
    line([0, 2, 0], [0, 26, 0], '#ff2020', 3)
    // 站立楼体包围盒(glb z 8.5~19.6 = world y;world x=glb x,world z=-glb y)
    const X0 = -15.5, X1 = 13.5, Z0 = 4.7, Z1 = -8.15, Y0 = 8.5, Y1 = 19.6
    const C = [[X0,Y0,Z0],[X1,Y0,Z0],[X1,Y0,Z1],[X0,Y0,Z1],[X0,Y1,Z0],[X1,Y1,Z0],[X1,Y1,Z1],[X0,Y1,Z1]]
    const E = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]]
    g.strokeStyle = '#20ff40'; g.lineWidth = 2
    for (const [a, b] of E) { g.beginPath(); g.moveTo(...proj(...C[a])); g.lineTo(...proj(...C[b])); g.stroke() }
    // 西向标记(黄):楼心向 -x 20m
    line([0, 12.4, 0], [-20, 12.4, 0], '#ffff20', 3)
  })
  await page.waitForTimeout(800)
  await page.screenshot({ path: OUT + 'wireframe-check.png' })
  console.log('done')
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

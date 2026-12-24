/* 票49 X 光探针:读活页面的相机/splat matrixWorld,投影已知世界点,定量判定旋转。 */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: false, executablePath: EXE, args: ['--use-angle=d3d11', '--window-position=40,40'] })
  const page = await browser.newPage({ viewport: { width: 1600, height: 950 } })
  page.on('pageerror', (e) => console.log('[pageerror]', String(e).slice(0, 200)))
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
  const xray = await page.evaluate(() => {
    const v = window.__platDebug.view
    const cam = v.camera.value
    const out = { camPos: cam.position.toArray().map((n) => +n.toFixed(2)), camUp: cam.up.toArray(), fov: cam.fov }
    // 场景里找 DropInViewer(非 Mesh 的 Object3D)
    let splatInfo = null
    v.scene.value ? null : null
    const scene = window.__platDebug.__replicaScene
    out.hasSceneRef = !!scene
    // 兜底:从 renderer 场景列表找——用 __platDebug.view.scene(走廊场景)不行,replica 场景在 replica 闭包里
    // 直接投影已知点(camera.project 返回 NDC)
    const proj = (p) => {
      const v3 = new (cam.position.constructor)(...p).project(cam)
      return { x: +v3.x.toFixed(3), y: +v3.y.toFixed(3), z: +v3.z.toFixed(3) }
    }
    out.proj_center = proj([0, 12.4, 0])
    out.proj_up10 = proj([0, 22.4, 0])    // 楼心正上方 10m(站立楼的屋顶方向)
    out.proj_east10 = proj([10, 12.4, 0]) // 楼心正东 10m(楼长轴)
    out.proj_south10 = proj([0, 12.4, 10]) // 楼心正南 10m
    out.camQuaternion = cam.quaternion.toArray().map((n) => +n.toFixed(3))
    return out
  })
  console.log(JSON.stringify(xray, null, 1))
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

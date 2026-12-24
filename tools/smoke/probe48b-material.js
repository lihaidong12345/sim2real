/* 票48 插曲:南楼 glb 材质/法线定性(墙面黑色根因) */
const { chromium } = require('playwright-core')
const EXE = 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe'
;(async () => {
  const browser = await chromium.launch({ headless: true, executablePath: EXE })
  const page = await browser.newPage({ viewport: { width: 1600, height: 1000 } })
  await page.goto('http://localhost:5173/monitor', { waitUntil: 'domcontentloaded' })
  await page.waitForTimeout(3000)
  // 选南楼任务触发 glb 换景
  for (let i = 0; i < 15; i++) {
    const ok = await page.evaluate((pfx) => {
      const sel = [...document.querySelectorAll('select')].find((s) => [...s.options].some((o) => o.value.startsWith(pfx)))
      if (!sel) return false
      sel.value = [...sel.options].find((o) => o.value.startsWith(pfx)).value
      sel.dispatchEvent(new Event('change'))
      return sel.value.startsWith(pfx)
    }, 'a91195a4')
    if (ok) break
    await page.waitForTimeout(2000)
  }
  let out = null
  for (let i = 0; i < 30 && !out; i++) {
    out = await page.evaluate(() => {
      const d = window.__platDebug
      if (!d?.view?.scene) return null
      const meshes = []
      d.view.scene.value.traverse((o) => { if (o.isMesh && (o.material?.map || (o.geometry?.attributes?.position?.count ?? 0) > 50000)) meshes.push(o) })
      const big = meshes.filter((m) => (m.geometry?.attributes?.position?.count ?? 0) > 50000)
      if (!big.length) return null
      return big.slice(0, 4).map((m) => ({
        name: (m.name || '').slice(0, 30),
        side: m.material?.side,
        type: m.material?.type,
        map: !!m.material?.map,
        mapSize: m.material?.map ? [m.material.map.image?.width, m.material.map.image?.height] : null,
        normals: m.geometry?.attributes?.normal ? 'yes' : 'no',
        verts: m.geometry?.attributes?.position?.count,
      }))
    })
    if (!out) await page.waitForTimeout(2000)
  }
  console.log(JSON.stringify(out, null, 1))
  await browser.close()
})().catch((e) => { console.error('CRASH', e); process.exit(1) })

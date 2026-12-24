// 票83 复现探针:8421 场景库预览,南楼加载后截图+资源URL清单+场景图内解剖
const { chromium } = require('playwright-core')

;(async () => {
  const browser = await chromium.launch({ channel: 'msedge', headless: true })
  const page = await browser.newPage({ viewport: { width: 1366, height: 768 } })
  const resources = []
  page.on('response', (r) => {
    const u = r.url()
    if (/\.(glb|obj|ksplat|json)(\?|$)/.test(u) && /south|replica|scene/i.test(u)) {
      resources.push(`${r.status()} ${u}`)
    }
  })
  page.on('console', (m) => {
    if (m.type() === 'error' || m.type() === 'warning') console.log('[console]', m.type(), m.text().slice(0, 200))
  })

  await page.goto('http://127.0.0.1:8421/scenes', { waitUntil: 'networkidle', timeout: 30000 })
  await page.waitForTimeout(3000)
  await page.screenshot({ path: '../../.scratch/tmp/t83-preview-default.png' })

  // 点南楼卡片(找含 SOUTH_BUILDING_RECON 文本的卡片)
  const card = page.locator('text=SOUTH_BUILDING_RECON').first()
  if (await card.count()) {
    console.log('[probe] 找到南楼卡片,点击')
    await card.click()
  } else {
    console.log('[probe] 未找到 SOUTH_BUILDING_RECON 文本,改点含 south 的元素')
    await page.locator('[class*=card]', { hasText: /south/i }).first().click()
  }
  await page.waitForTimeout(12000) // 等 36MB glb 装载+渲染
  await page.screenshot({ path: '../../.scratch/tmp/t83-preview-south.png' })

  console.log('[probe] 资源清单:')
  for (const r of resources) console.log('  ', r)

  // 图内解剖:遍历 three 场景(经 canvas 不行,改从 __VUE__ 或 window 找——先试 window 上挂的调试对象)
  const dissect = await page.evaluate(() => {
    const out = {}
    // 找 renderer:three 的 canvas 有 __engine 之类?先穷举 window 键
    out.winKeys = Object.keys(window).filter((k) => /three|scene|renderer|replica|preview/i.test(k))
    return out
  })
  console.log('[probe] window 调试键:', JSON.stringify(dissect))

  await browser.close()
})().catch((e) => {
  console.error('[probe] FAIL', e)
  process.exit(1)
})

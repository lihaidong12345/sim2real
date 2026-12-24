// C33 切票事实探针：south glb 经 replica.ts 同款变换后的真实朝向（对照 hotel）
// 跑法：cd tools/smoke && node probe-c33-south-orient.js  （需 8931 静态服务由本脚本自起）
const { spawn } = require('child_process')
const path = require('path')
const { chromium } = require('playwright-core')

const FRONTEND = path.resolve(__dirname, '../../code/platform/frontend')
const REPO = path.resolve(__dirname, '../..')
const OUT = path.resolve(__dirname, '../../.scratch/tmp/c33-south-check')
const PORT = 8931

async function main() {
  const server = spawn('python', ['-m', 'http.server', String(PORT)], { cwd: REPO, stdio: 'ignore' })
  await new Promise((r) => setTimeout(r, 1500))
  const browser = await chromium.launch({
    headless: true,
    executablePath: 'C:\\Program Files (x86)\\Microsoft\\Edge\\Application\\msedge.exe',
  })
  try {
    for (const scene of ['south_building_recon', 'replica_hotel_0']) {
      const page = await browser.newPage({ viewport: { width: 1280, height: 720 } })
      page.on('console', (m) => { if (m.type() === 'error') console.log(`[${scene}] console.error:`, m.text()) })
      page.on('pageerror', (e) => console.log(`[${scene}] pageerror:`, e.message))
      await page.goto(`http://127.0.0.1:${PORT}/.scratch/tmp/c33-south-check/index.html?glb=/code/platform/frontend/public/assets/replica/${scene}.glb`,
        { waitUntil: 'domcontentloaded', timeout: 60000 })
      // 相对服务根（frontend/）的路径修正：.scratch 在仓库根，改用查询参数绝对路径不行——直接探测
      const box = await Promise.race([
        page.evaluate(() => window.__ready),
        new Promise((_, rej) => setTimeout(() => rej(new Error('ready timeout 30s')), 30000)),
      ])
      if (!box) {
        await browser.close(); server.kill(); process.exit(2)
      }
      for (const view of ['oblique', 'top', 'side']) {
        await page.evaluate((v) => window.__render(v), view)
        await page.waitForTimeout(300)
        await page.screenshot({ path: path.join(OUT, `${scene}-${view}.png`) })
      }
      console.log(`[${scene}] post-transform box:`, JSON.stringify(box))
      await page.close()
    }
  } finally {
    await browser.close()
    server.kill()
  }
  console.log('DONE')
}
main().catch((e) => { console.error(e); process.exit(1) })

import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'
import { fileURLToPath, URL } from 'node:url'

// 开发态：5173 代理到后端 8421（票据 08 端口约定）；生产态由 FastAPI 托管 dist
// 票49：splat 排序 worker 无条件用 SharedArrayBuffer，页面必须 crossOriginIsolated（COOP/COEP 硬需求）
export default defineConfig({
  plugins: [vue()],
  resolve: {
    alias: {
      '@': fileURLToPath(new URL('./src', import.meta.url)),
    },
  },
  server: {
    port: 5173,
    headers: {
      'Cross-Origin-Opener-Policy': 'same-origin',
      'Cross-Origin-Embedder-Policy': 'require-corp',
    },
    proxy: {
      '/api': { target: 'http://127.0.0.1:8421', changeOrigin: true },
      '/ws': { target: 'ws://127.0.0.1:8421', ws: true },
    },
  },
})

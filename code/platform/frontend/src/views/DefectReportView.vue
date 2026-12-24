<script setup lang="ts">
/* 票90 刀3:缺陷报告页——合成缺陷巡检 demo 的检出统计+缩略图+一键导出自包含 HTML。
 * 数据源 = /api/defects/report(检出缓存 → 逐拍摄点每类 top-1+逐实例命中);
 * 图片 = /api/defects/photo dataURL(报告与导出共用 base64)。
 * ND 红线(票90):Kannonzaki 渲染图 CC BY-NC-ND——报告/导出仅本地演示,不对外再分发。 */
import { onMounted, ref } from 'vue'
import { useRouter } from 'vue-router'
import { api, type DefectReportDTO, type SceneAssetDTO } from '@/api/client'
import Icon from '@/components/Icon.vue'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const router = useRouter()
const scenes = ref<SceneAssetDTO[]>([])
const scene = ref('')
const report = ref<DefectReportDTO | null>(null)
const photos = ref<Record<string, string>>({}) // photo_id → dataURL
const loading = ref(false)
const exporting = ref(false)

const CLS_LABEL: Record<string, string> = { crack: '裂缝', spall: '剥落', seepage: '渗水' }
const defectScenes = ref<SceneAssetDTO[]>([])

async function loadReport(retry = true) {
  if (!scene.value) return
  loading.value = true
  try {
    report.value = await api.defectReport(scene.value)
    const next: Record<string, string> = {}
    await Promise.all(
      report.value.photos.map(async (p) => {
        try {
          const img = await api.defectPhoto(scene.value, p.photo_id)
          next[p.photo_id] = img.data_url
        } catch {
          /* 无渲染图:报告页显示占位 */
        }
      }),
    )
    photos.value = next
  } catch (e) {
    const msg = (e as Error).message
    // 票92:检出缓存为空(后端重启/新环境)不甩错误——用现役权重重跑一次检出再取报告
    // (yolo 训练完成 runner 已自动刷新;此处兜底手动路径),只重试一次防死循环
    if (retry && msg.includes('尚未跑过检出')) {
      ui.push('ok', '检出缓存为空——正在用现役权重重跑检出(约几秒到几十秒)…')
      try {
        await api.detectDefects(scene.value, true)
      } catch (e2) {
        ui.push('err', `检出失败:${(e2 as Error).message}`)
        return
      }
      await loadReport(false)
      return
    }
    ui.push('err', `报告拉取失败:${msg}`)
  } finally {
    loading.value = false
  }
}

function gotoEditor() {
  void router.push('/route-editor')
}

/** 自包含 HTML 导出:报告+base64 图全内联(单文件,本地演示口径)。 */
async function exportHtml() {
  if (!report.value) return
  exporting.value = true
  try {
    const r = report.value
    const rows = r.photos
      .map(
        (p) => `<tr><td class="mono">${p.photo_id}${p.source === 'real' ? ' <span class="realsrc">实拍</span>' : ''}</td><td class="mono">(${p.pos_enu.join(', ')})</td>
        <td>${p.top.map((d) => `${CLS_LABEL[d.class] ?? d.class} <span class="mono">${(d.conf * 100).toFixed(1)}%</span>${d.instance_id ? ' · ' + d.instance_id : ''}`).join('<br>') || '—'}</td>
        <td class="mono">${p.n_raw}</td></tr>`,
      )
      .join('')
    const instRows = r.instances
      .map(
        (h) =>
          `<tr><td class="mono">${h.instance_id}</td><td>${CLS_LABEL[h.class] ?? h.class}</td><td>${h.hits.join(', ')}</td><td class="mono">${(h.best_conf * 100).toFixed(1)}%</td></tr>`,
      )
      .join('')
    const imgs = Object.entries(photos.value)
      .map(
        ([id, url]) =>
          `<figure><img src="${url}" alt="${id}" /><figcaption>${id} 拍摄点渲染(合成缺陷)</figcaption></figure>`,
      )
      .join('')
    const totalsRow = Object.entries(r.totals_top1)
      .map(([k, v]) => `<div class="stat"><b>${v}</b><span>${CLS_LABEL[k] ?? k}(top-1)</span></div>`)
      .join('')
    const html = `<!doctype html><html lang="zh"><head><meta charset="utf-8"><title>缺陷巡检报告 · ${r.scene}</title>
<style>body{font-family:system-ui,sans-serif;margin:24px;color:#1a1a1a;background:#fafafa}
h1{font-size:20px}.meta{color:#666;font-size:14px;margin-bottom:16px}
table{border-collapse:collapse;width:100%;margin:12px 0;background:#fff;font-size:14px}
th,td{border:1px solid #ddd;padding:6px 10px;text-align:left}th{background:#f0f0f0}
.stat{display:inline-block;margin-right:18px;background:#fff;border:1px solid #ddd;border-radius:2px;padding:10px 18px;text-align:center}
.stat b{display:block;font-size:22px}.stat span{font-size:12px;color:#666}
figure{display:inline-block;margin:12px}figure img{max-width:440px;border:1px solid #ccc;border-radius:2px}
figcaption{font-size:12px;color:#666;text-align:center}.warn{color:#a05a00;font-size:12px}
.mono{font-family:Consolas,monospace;font-variant-numeric:tabular-nums}
.realsrc{background:#fff3cd;color:#8a5a00;font-size:12px;padding:0 5px;border-radius:2px;margin-left:4px}</style></head><body>
<h1>缺陷巡检报告 · ${r.scene}</h1>
<div class="meta">模型 ${r.model ?? '—'} · 生成 ${new Date().toLocaleString()} · 票90 合成缺陷巡检 demo</div>
<div>${totalsRow}</div>
<h3>逐拍摄点检出(每类取最高置信度)</h3>
<table><tr><th>拍摄点</th><th>机位 ENU</th><th>检出(类 · 置信度 · 实例)</th><th>原始框数</th></tr>${rows}</table>
<h3>逐实例命中</h3>
<table><tr><th>实例</th><th>类别</th><th>命中拍摄点</th><th>最佳置信度</th></tr>${instRows}</table>
<h3>拍摄点渲染</h3>${imgs}
<p class="warn">注意：场景渲染图 CC BY-NC-ND 4.0(Kannonzaki Battery Historic Site by STUDIO DUCKBILL)——本报告仅限本地演示,不得对外再分发。</p>
</body></html>`
    const blob = new Blob([html], { type: 'text/html;charset=utf-8' })
    const a = document.createElement('a')
    a.href = URL.createObjectURL(blob)
    a.download = `defect-report-${r.scene}.html`
    a.click()
    URL.revokeObjectURL(a.href)
    ui.push('ok', '报告已导出(自包含 HTML,本地文件)')
  } finally {
    exporting.value = false
  }
}

onMounted(async () => {
  scenes.value = await api.listSceneAssets().catch(() => [])
  // 有缺陷演示渲染的场景 = scene-assets meta.defects 或预置 kannonzaki;未跑检出时引导去编辑器
  defectScenes.value = scenes.value.filter((s) => s.meta.defects || s.name === 'kannonzaki')
  if (defectScenes.value.length) {
    scene.value = defectScenes.value[0].name
    await loadReport().catch(() => {})
  }
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>缺陷报告</h1>
      <span class="view-sub">票90 · 合成缺陷巡检 demo:YOLO11-seg 检出统计 + 检出回 3D 同源数据 → 一键导出自包含 HTML(仅本地演示)</span>
    </div>

    <div class="config-section">
      <div class="config-section-title">场景</div>
      <div style="display: flex; gap: 8px; align-items: center">
        <select v-model="scene" class="form-input" style="width: 240px" aria-label="缺陷场景" @change="loadReport()">
          <option v-for="s in defectScenes" :key="s.name" :value="s.name">{{ s.name }}</option>
        </select>
        <button class="btn" :disabled="loading" title="用现役权重重跑检出后刷新报告(模型=code/yolo/runs 最新 best.pt)" @click="loadReport()">
          {{ loading ? '加载中…' : '重新检出并刷新报告' }}
        </button>
        <button class="btn btn-primary" :disabled="exporting || !report" @click="exportHtml">
          <Icon v-if="!exporting" name="download" class="inline" />{{ exporting ? '导出中…' : '导出 HTML' }}
        </button>
        <button class="btn" @click="gotoEditor">去航线编辑器跑检出</button>
      </div>
      <div class="stat-sub" style="margin-top: 6px">
        YOLO 训练完成后自动以新权重重跑检出并出报告(票92);此处「重新检出」/缓存为空自动重跑为手动兜底。报告与 3D 标注同源(检出缓存)。
      </div>
    </div>

    <template v-if="report">
      <div class="config-section">
        <div class="config-section-title">汇总 · 模型 {{ report.model ?? '—' }}</div>
        <div style="display: flex; gap: 14px; flex-wrap: wrap">
          <div v-for="(v, k) in report.totals_top1" :key="k" class="stat-sub" style="text-align: center; min-width: 90px">
            <b style="font-size: 22px; display: block">{{ v }}</b>
            {{ CLS_LABEL[k] ?? k }}(top-1)
          </div>
          <div class="stat-sub" style="text-align: center; min-width: 90px">
            <b style="font-size: 22px; display: block">{{ report.instances.length }}</b>
            命中实例
          </div>
        </div>
      </div>

      <div class="config-section">
        <div class="config-section-title">逐拍摄点检出(每类取最高置信度)</div>
        <table class="report-table">
          <tr><th>拍摄点</th><th>机位 ENU</th><th>检出(类 · 置信度 · 实例)</th><th>原始框数</th></tr>
          <tr v-for="p in report.photos" :key="p.photo_id">
            <td class="mono">{{ p.photo_id }}<span v-if="p.source === 'real'" class="tag running" style="margin-left: 6px; font-size: 12px">实拍</span></td>
            <td class="mono">({{ p.pos_enu.join(', ') }})</td>
            <td>
              <template v-if="p.top.length">
                <span v-for="d in p.top" :key="d.class" class="tag running" style="margin-right: 6px">
                  {{ CLS_LABEL[d.class] ?? d.class }} {{ (d.conf * 100).toFixed(1) }}%{{ d.instance_id ? ` · ${d.instance_id}` : '' }}
                </span>
              </template>
              <template v-else>—</template>
            </td>
            <td class="mono">{{ p.n_raw }}</td>
          </tr>
        </table>
      </div>

      <div class="config-section">
        <div class="config-section-title">逐实例命中(场景常驻注册实例)</div>
        <table class="report-table">
          <tr><th>实例</th><th>类别</th><th>命中拍摄点</th><th>最佳置信度</th></tr>
          <tr v-for="h in report.instances" :key="h.instance_id">
            <td class="mono">{{ h.instance_id }}</td>
            <td>{{ CLS_LABEL[h.class] ?? h.class }}</td>
            <td>{{ h.hits.join(', ') }}</td>
            <td class="mono">{{ (h.best_conf * 100).toFixed(1) }}%</td>
          </tr>
        </table>
      </div>

      <div class="config-section">
        <div class="config-section-title">拍摄点渲染(CC BY-NC-ND · 仅本地演示)</div>
        <div style="display: flex; gap: 12px; flex-wrap: wrap">
          <figure v-for="(url, id) in photos" :key="id" style="margin: 0">
            <img :src="url" :alt="id" style="max-width: 400px; border: 1px solid var(--border); border-radius: 2px" />
            <figcaption class="stat-sub">{{ id }} 拍摄点渲染(合成缺陷)</figcaption>
          </figure>
        </div>
      </div>

      <div class="stat-sub" style="margin-top: 10px">
        检出可升训练标签（L2 人工复核）：
        <router-link class="btn" style="padding: 1px 8px; font-size: 12px" :to="`/data-return?scene=${encodeURIComponent(scene)}`">去数据回流复核 → 训练标签</router-link>
      </div>
    </template>
  </div>
</template>

<style scoped>
.report-table {
  border-collapse: collapse;
  width: 100%;
  font-size: 14px;
}
.report-table th,
.report-table td {
  border: 1px solid var(--border);
  padding: 5px 10px;
  text-align: left;
}
.report-table th {
  background: var(--bg-elevated);
}
.mono {
  font-family: Consolas, monospace;
  font-variant-numeric: tabular-nums;
}
</style>

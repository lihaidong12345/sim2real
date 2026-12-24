<script setup lang="ts">
import { computed, onMounted, ref } from 'vue'
import Icon from '@/components/Icon.vue'
import { useRoute } from 'vue-router'
import { api, type EvidenceEntryDTO, type EvidenceFileDTO } from '@/api/client'
import VirtualLog from '@/components/VirtualLog.vue'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const route = useRoute()

const dir = ref('')
const entries = ref<EvidenceEntryDTO[]>([])
const file = ref<EvidenceFileDTO | null>(null)
const loading = ref(false)

/* 票据 31：文本行交给 VirtualLog 虚拟滚动（全量 split 毫秒级，瓶颈在 DOM 渲染） */
const textLines = computed(() => (file.value?.content ?? '').split(/\r?\n/))
const downloadHref = computed(() => `/api/evidence/download?path=${encodeURIComponent(file.value?.rel ?? '')}`)

const breadcrumbs = computed(() => {
  const parts = dir.value ? dir.value.split('/') : []
  const crumbs: Array<{ name: string; rel: string }> = [{ name: 'evidence', rel: '' }]
  let acc = ''
  for (const p of parts) {
    acc = acc ? `${acc}/${p}` : p
    crumbs.push({ name: p, rel: acc })
  }
  return crumbs
})

function sizeLabel(n: number): string {
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(1)} MB`
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`
  return `${n} B`
}
function timeLabel(ts: number): string {
  const d = new Date(ts * 1000)
  const pad = (x: number) => String(x).padStart(2, '0')
  return `${d.getMonth() + 1}-${pad(d.getDate())} ${pad(d.getHours())}:${pad(d.getMinutes())}`
}

async function openDir(rel: string) {
  loading.value = true
  file.value = null
  try {
    const res = await api.listEvidence(rel)
    dir.value = res.rel
    entries.value = res.entries
  } catch (e) {
    ui.push('err', `目录打开失败：${(e as Error).message}`)
  } finally {
    loading.value = false
  }
}

async function openFile(entry: EvidenceEntryDTO) {
  if (entry.is_dir) return openDir(entry.rel)
  try {
    file.value = await api.getEvidenceFile(entry.rel)
  } catch (e) {
    ui.push('err', `文件预览失败：${(e as Error).message}`)
  }
}

onMounted(() => {
  const q = route.query.dir
  void openDir(typeof q === 'string' ? q : '')
})
</script>

<template>
  <div>
    <div class="view-head">
      <h1>证据中心</h1>
      <span class="view-sub">
        M3′ · v1 证据目录平台内浏览（.scratch/evidence/，索引不搬移）· 任务↔产物关联见任务中心详情 ·
        执行产物回流登记见 <router-link to="/data-return">数据回流</router-link>
      </span>
    </div>

    <div class="evidence-layout layout-collapse">
      <div class="panel">
        <div class="panel-title" style="display: flex; align-items: center; gap: 6px; flex-wrap: wrap">
          <template v-for="(c, i) in breadcrumbs" :key="c.rel || 'root'">
            <span v-if="i > 0" class="stat-sub">/</span>
            <button class="btn" style="padding: 1px 8px; font-size: 12px" @click="openDir(c.rel)">{{ c.name }}</button>
          </template>
          <button class="btn" style="padding: 1px 8px; font-size: 12px; margin-left: auto" :disabled="loading" @click="openDir(dir)">刷新</button>
        </div>

        <table v-if="entries.length" class="data-table">
          <thead>
            <tr><th>名称</th><th style="width: 100px">大小</th><th style="width: 130px">修改时间</th></tr>
          </thead>
          <tbody>
            <tr v-for="e in entries" :key="e.rel" class="clickable" @click="openFile(e)">
              <td>
                <span class="mono" :style="{ color: e.is_dir ? 'var(--text-primary)' : 'var(--text-secondary)' }">
                  <Icon v-if="e.is_dir" name="folder" class="inline" />{{ e.name }}
                </span>
              </td>
              <td class="mono">{{ e.is_dir ? '—' : sizeLabel(e.size) }}</td>
              <td class="mono">{{ timeLabel(e.mtime) }}</td>
            </tr>
          </tbody>
        </table>
        <div v-else class="stat-sub">（空目录）</div>
      </div>

      <div class="panel preview-panel">
        <div class="panel-title">预览{{ file ? ` · ${file.rel.split('/').pop()}` : '' }}</div>
        <div class="preview-body">
        <template v-if="file">
          <div class="stat-sub" style="margin-bottom: 8px; display: flex; align-items: center; gap: 8px; flex-wrap: wrap">
            <span>{{ file.rel }} · {{ sizeLabel(file.size ?? 0) }}</span>
            <span v-if="file.truncated" class="tag warn">已截断（前 512KB）· 下载看全文</span>
            <a class="btn" style="padding: 1px 10px; font-size: 12px; text-decoration: none" :href="downloadHref" download>下载完整文件</a>
          </div>
          <img v-if="file.kind === 'image'" :src="file.data_url" class="evidence-img" alt="证据图片" />
          <VirtualLog v-else-if="file.kind === 'text'" :lines="textLines" />
          <div v-else-if="file.kind === 'image_too_large'" class="stat-sub">图片过大（&gt;3MB），请用上方「下载完整文件」查看</div>
          <div v-else class="stat-sub">二进制文件（ulg 等）不支持在线预览，请用上方「下载完整文件」—— 供 v1 分析脚本就地读取（平台索引不搬移）</div>
        </template>
        <div v-else class="stat-sub preview-empty">左侧点击文件预览（json / log / csv / png…）</div>
        </div>
      </div>
    </div>
  </div>
</template>

<style scoped>
.preview-panel {
  min-height: 360px;
  display: flex;
  flex-direction: column;
}
.preview-body {
  flex: 1;
  display: flex;
  flex-direction: column;
}
.preview-body > * {
  flex: 1;
}
.preview-empty {
  display: flex;
  align-items: center;
  justify-content: center;
  text-align: center;
  padding: 24px;
}
.evidence-layout {
  display: grid;
  grid-template-columns: 1.3fr 1fr;
  gap: 16px;
  align-items: start;
}
.evidence-img {
  max-width: 100%;
  border: 1px solid var(--border);
}
</style>

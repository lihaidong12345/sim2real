<script setup lang="ts">
/** 数据回流（票 115）：multipart 上传 → 类型识别 → 按级导入（L0 索引/L1 优化链/L2 人工）→
 *  血缘台账；检出待确认队列（逐条+批量 → labels/*.txt）；运行时回流源收口（§7）。 */
import { computed, onMounted, ref } from 'vue'
import { useRoute } from 'vue-router'
import { api, kindLabel, type BackflowItemDTO, type LabelQueueDTO, type LabelDatasetDTO } from '@/api/client'
import { useUiStore } from '@/stores/ui'

const ui = useUiStore()
const route = useRoute()

const items = ref<BackflowItemDTO[]>([])
const loading = ref(false)
const uploading = ref(false)
const importingId = ref<string | null>(null)
const filterKind = ref('')
const filterStatus = ref('')
const expanded = ref<string | null>(null)
const detail = ref<BackflowItemDTO | null>(null)
const meshSceneName = ref('')

// 队列域
const queues = ref<Array<{ scene: string; counts: Record<string, number>; total: number }>>([])
const activeQueue = ref<LabelQueueDTO | null>(null)
const checked = ref<Set<string>>(new Set())
const reviewer = ref('')
const targetDataset = ref('defect_backflow')
const datasets = ref<LabelDatasetDTO[]>([])
const reclassTo = ref('crack')
const CLASSES = ['crack', 'spall', 'seepage']
const CLS_ZH: Record<string, string> = { crack: '裂缝', spall: '剥落', seepage: '渗水' }

const STATUS_ZH: Record<string, string> = {
  staged: '待导入', indexed: '已登记', imported: '已导入', failed: '失败',
  pending_review: '待人工', rejected: '已驳回', accepted: '已接受', deleted: '已删除',
}
const LEVEL_ZH: Record<string, string> = { L0: '仅索引', L1: '自动优化', L2: '需人工' }

function sizeLabel(n: number): string {
  if (n >= 1024 * 1024 * 1024) return `${(n / 1024 / 1024 / 1024).toFixed(2)} GB`
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(1)} MB`
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`
  return `${n} B`
}
function timeLabel(iso: string | null): string {
  return iso ? iso.slice(5, 16).replace('T', ' ') : '—'
}
function fileName(path: string): string {
  return path.split('/').pop() ?? path
}

async function refresh() {
  loading.value = true
  try {
    const res = await api.listItems({
      kind: filterKind.value || undefined,
      status: filterStatus.value || undefined,
      limit: 300,
    })
    items.value = res.items
  } catch (e) {
    ui.push('err', `台账读取失败：${(e as Error).message}`)
  } finally {
    loading.value = false
  }
}

async function refreshQueues() {
  try {
    queues.value = (await api.labelQueues()).queues
    const ds = await api.labelDatasets()
    datasets.value = ds.datasets
  } catch { /* 队列面板非关键，失败不打断主台账 */ }
}

onMounted(() => {
  void refresh()
  void refreshQueues()
  // 缺陷报告页「去复核」直达：?scene=<名> 自动打开该场景队列（票 115 与 /defects-report 打通）
  const qScene = String(route.query.scene ?? '')
  if (qScene) void openQueue(qScene)
})

// ---- 上传（拖拽 + 选择；多文件同批） ----
const dragOver = ref(false)

async function handleFiles(files: FileList | File[] | null) {
  if (!files || (files instanceof FileList && !files.length)) return
  const list = Array.from(files as ArrayLike<File>)
  uploading.value = true
  try {
    const res = await api.upload(list)
    const okN = res.items.length
    const badN = res.rejected.length
    ui.push('ok', `回流上传：${okN} 项入库${badN ? `，${badN} 项被拒（内容与扩展名不符）` : ''}`)
    if (badN) console.warn('rejected:', res.rejected)
    await refresh()
  } catch (e) {
    ui.push('err', `上传失败：${(e as Error).message}`)
  } finally {
    uploading.value = false
  }
}

function onDrop(ev: DragEvent) {
  dragOver.value = false
  void handleFiles(ev.dataTransfer?.files ?? null)
}

// ---- 导入（按类型路由优化链） ----

function importLabel(item: BackflowItemDTO): string | null {
  if (item.level === 'L0') return null
  if (item.status === 'imported') return null
  switch (item.kind) {
    case 'telemetry':
    case 'ulog': return '转指标'
    case 'video': return '抽帧'
    case 'archive': return '解压路由'
    case 'mesh': return '入库场景'
    case 'photo': return 'AI 检出'
    case 'label': return '解析入队'
    default: return null
  }
}

async function runImport(item: BackflowItemDTO) {
  importingId.value = item.id
  try {
    const params: Record<string, unknown> = {}
    if (item.kind === 'mesh' && meshSceneName.value.trim()) params.scene_name = meshSceneName.value.trim()
    const res = await api.import(item.id, params)
    const it = res.item
    if (it?.kind === 'telemetry' || it?.kind === 'ulog') ui.push('ok', `指标聚合完成：${fileName(it.path)}`)
    else if (it?.dest === 'frames') ui.push('ok', `抽帧完成：${res.children?.length ?? 0} 帧 → 待检出`)
    else if (it?.dest === 'dataset') ui.push('ok', `数据集任务已派发（${res.child?.meta?.task_kind ?? ''}）——任务中心可查`)
    else if (it?.dest === 'scene') ui.push('ok', `场景入库任务已派发：${res.scene_name ?? fileName(it.path)}（完成后场景库可查）`)
    else if (it?.dest === 'defect') ui.push('ok', `检出 ${res.detections ?? 0} 处 → 已入待确认队列（人工复核后写标签）`)
    else if (it?.kind === 'label') ui.push('ok', `标注已入待确认队列：${res.scene ?? ''}`)
    else ui.push('ok', '导入完成')
    meshSceneName.value = ''
    await Promise.all([refresh(), refreshQueues()])
  } catch (e) {
    ui.push('err', `导入失败：${(e as Error).message}`)
  } finally {
    importingId.value = null
  }
}

async function toggleDetail(item: BackflowItemDTO) {
  if (expanded.value === item.id) {
    expanded.value = null
    detail.value = null
    return
  }
  expanded.value = item.id
  try {
    detail.value = await api.itemDetail(item.id)
  } catch (e) {
    ui.push('err', `详情读取失败：${(e as Error).message}`)
  }
}

// ---- 运行时回流源收口（票 115 §7） ----
const collecting = ref('')

async function collect(source: string, label: string) {
  collecting.value = source
  try {
    const res = await api.collect(source)
    const n = res.registered.length
    ui.push('ok', `${label}：新登记 ${n} 项${res.skipped ? `，幂等跳过 ${res.skipped} 项` : ''}`)
    await refresh()
  } catch (e) {
    ui.push('err', `${label}失败：${(e as Error).message}`)
  } finally {
    collecting.value = ''
  }
}

// ---- 检出待确认队列 ----

async function openQueue(scene: string) {
  try {
    activeQueue.value = await api.labelQueue(scene)
    checked.value = new Set()
    await refreshQueues()
  } catch (e) {
    ui.push('err', `队列读取失败：${(e as Error).message}`)
  }
}

const pendingItems = computed(() => (activeQueue.value?.items ?? []).filter((i) => i.status === 'pending'))
const checkedIds = computed(() => [...checked.value])
const allChecked = computed(() => pendingItems.value.length > 0 && pendingItems.value.every((i) => checked.value.has(i.qid)))

function toggleAll(v: boolean) {
  checked.value = v ? new Set(pendingItems.value.map((i) => i.qid)) : new Set()
}

function toggleOne(qid: string) {
  const next = new Set(checked.value)
  if (next.has(qid)) next.delete(qid)
  else next.add(qid)
  checked.value = next
}

async function review(action: 'accept' | 'reject' | 'reclassify' | 'delete', qids: string[]) {
  if (!qids.length) return
  try {
    const res = await api.labelReview(activeQueue.value?.scene ?? '', {
      action,
      qids,
      target_class: action === 'reclassify' ? reclassTo.value : undefined,
      reviewer: reviewer.value || undefined,
      dataset: targetDataset.value,
    })
    if (action === 'accept') ui.push('ok', `已接受 ${res.touched} 条 → 写入数据集 ${res.dataset}（labels/*.txt + 血缘）`)
    else if (action === 'reclassify') ui.push('ok', `已改类别 ${res.touched} 条 → ${CLS_ZH[reclassTo.value] ?? reclassTo.value}`)
    else ui.push('ok', `已${action === 'reject' ? '驳回（留痕）' : '删除'} ${res.touched} 条`)
    checked.value = new Set()
    await openQueue(activeQueue.value?.scene ?? '')
  } catch (e) {
    ui.push('err', `复核失败：${(e as Error).message}`)
  }
}

async function launchFinetune(ds: LabelDatasetDTO) {
  try {
    await api.createTask({
      kind: 'yolo_finetune',
      name: `YOLO 微调（回流数据集 ${ds.name}）`,
      params: { dataset: ds.path, epochs: 40 },
      tokens: ['gpu'],
    })
    ui.push('ok', `微调任务已创建（${ds.name}）——任务中心可查，训完自动刷新缺陷报告`)
  } catch (e) {
    ui.push('err', `任务创建失败：${(e as Error).message}`)
  }
}
</script>

<template>
  <div class="view">
    <div class="view-header">
      <div>
        <h1>数据回流</h1>
        <p class="stat-sub">
          统一入口：外部文件上传 / Mock 执行产物收口 → 类型识别 → 优化分级（L0 仅索引 · L1 自动 · L2 需人工）→
          血缘台账。闭环 = 训练 → 真下发（票 123）→ Mock 执行 → 真回流（本页）→ 再训练。
        </p>
      </div>
    </div>

    <div class="panel">
      <div class="panel-title">上传回流</div>
      <div
        class="drop-zone"
        :class="{ over: dragOver }"
        style="border: 1px dashed var(--border); border-radius: 4px; padding: 22px; text-align: center"
        @dragover.prevent="dragOver = true"
        @dragleave="dragOver = false"
        @drop.prevent="onDrop"
      >
        <div style="margin-bottom: 6px">拖拽文件到此处，或</div>
        <label class="btn" style="cursor: pointer; padding: 2px 12px">
          选择文件（可多选）
          <input type="file" multiple style="display: none" :disabled="uploading"
                 @change="handleFiles(($event.target as HTMLInputElement).files)" />
        </label>
        <div class="stat-sub" style="margin-top: 8px">
          纳入：png/jpg/webp · mp4/mov（抽帧）· glb/gltf/obj/ply/stl（网格全链）· COLMAP/YOLO 目录（zip/7z 打包）·
          YOLO-seg/COCO 标注 · ulog · csv/json 遥测 · zip/7z（安全解压按内容路由）。
          仅索引（L0）：点云 las/laz/e57/pcd/纯点 ply · rar · usd · hdf5 · 未知类型。大文件走流式上传（≤2GB/个），
          遥操作在环小图 base64 通道不变。
        </div>
      </div>
    </div>

    <div class="panel">
      <div class="panel-title">运行时回流源（Mock 执行产物 → 同一张血缘表）</div>
      <div style="display: flex; gap: 8px; flex-wrap: wrap; align-items: center">
        <button class="btn" :disabled="collecting !== ''" @click="collect('gateway', '网关日志收口')">
          {{ collecting === 'gateway' ? '拉取中…' : '收口狗端网关日志（:8420 CSV）' }}
        </button>
        <button class="btn" :disabled="collecting !== ''" @click="collect('evidence', '执行产物扫描')">
          {{ collecting === 'evidence' ? '扫描中…' : '登记执行产物（trace.csv / ulog）' }}
        </button>
        <button class="btn" :disabled="collecting !== ''" @click="collect('bare_scenes', '裸产物登记')">
          {{ collecting === 'bare_scenes' ? '登记中…' : '登记 scene_convert 裸产物（可接线）' }}
        </button>
      </div>
      <div class="stat-sub" style="margin-top: 6px">
        已自动落证据中心的执行产物不回归（只补血缘）；网关 CSV 需遥操作会话/下发在线（票 123 网关）；
        裸产物（仅 visual.glb 无航线）登记后走「入库场景」全链接线——消除 scene_convert 死端（票 101 G-04）。
      </div>
    </div>

    <div class="panel">
      <div class="panel-title">回流台账（血缘）</div>
      <div style="display: flex; gap: 8px; margin-bottom: 8px; align-items: center">
        <select v-model="filterKind" class="select" style="padding: 2px 6px" @change="refresh">
          <option value="">全部类型</option>
          <option v-for="k in ['photo','video','mesh','pointcloud','dataset_yolo','dataset_colmap','label','ulog','log_bag','telemetry','archive','metrics','unknown']" :key="k" :value="k">{{ kindLabel(k) }}</option>
        </select>
        <select v-model="filterStatus" class="select" style="padding: 2px 6px" @change="refresh">
          <option value="">全部状态</option>
          <option v-for="(v, k) in STATUS_ZH" :key="k" :value="k">{{ v }}</option>
        </select>
        <button class="btn" style="padding: 2px 10px" @click="refresh">{{ loading ? '刷新中…' : '刷新' }}</button>
        <span class="stat-sub">{{ items.length }} 项</span>
      </div>
      <table class="data-table">
        <thead>
          <tr>
            <th>时间</th><th style="width: 64px">来源</th><th style="width: 110px">类型</th><th style="width: 76px">级别</th>
            <th style="width: 76px">状态</th><th>文件</th><th style="width: 90px">大小</th><th style="width: 190px">操作</th>
          </tr>
        </thead>
        <tbody>
          <template v-for="it in items" :key="it.id">
            <tr class="clickable" @click="toggleDetail(it)">
              <td class="mono">{{ timeLabel(it.created_at) }}</td>
              <td><span class="tag">{{ it.source === 'upload' ? '上传' : it.source === 'runtime' ? '运行时' : '派生' }}</span></td>
              <td>{{ kindLabel(it.kind) }}</td>
              <td><span class="tag" :class="it.level === 'L2' ? 'warn' : it.level === 'L1' ? 'done' : ''">{{ it.level }} {{ LEVEL_ZH[it.level] }}</span></td>
              <td>
                <span class="tag" :class="it.status === 'failed' ? 'warn' : it.status === 'imported' || it.status === 'accepted' ? 'done' : ''">
                  {{ STATUS_ZH[it.status] ?? it.status }}
                </span>
              </td>
              <td class="mono" :title="it.path">{{ fileName(it.path) }}<div v-if="it.dest_ref" class="stat-sub">→ {{ it.dest_ref }}</div></td>
              <td class="mono">{{ sizeLabel(it.size) }}</td>
              <td @click.stop>
                <button v-if="importLabel(it)" class="btn" style="padding: 2px 10px"
                        :disabled="importingId === it.id" @click="runImport(it)">
                  {{ importingId === it.id ? '处理中…' : importLabel(it) }}
                </button>
                <a v-if="it.status !== 'deleted'" class="btn" style="padding: 2px 10px" :href="api.downloadUrl(it.id)">下载</a>
                <button class="btn" style="padding: 2px 10px" @click="toggleDetail(it)">{{ expanded === it.id ? '收起' : '血缘' }}</button>
              </td>
            </tr>
            <tr v-if="expanded === it.id && detail">
              <td colspan="8" style="background: var(--bg-secondary)">
                <div class="stat-sub" style="margin-bottom: 4px">
                  sha256 <span class="mono">{{ detail.sha256 ?? '—' }}</span>
                  · 嗅探 <span class="mono">{{ detail.sniffed_type ?? '—' }}</span>
                  <template v-if="detail.task_id"> · 任务 <router-link class="mono" to="/">{{ detail.task_id.slice(0, 8) }}</router-link></template>
                  <template v-if="detail.error"> · <span style="color: var(--warn)">失败：{{ detail.error }}</span></template>
                </div>
                <div v-if="detail.kind === 'mesh' && detail.status === 'staged'" style="display: flex; gap: 6px; margin: 6px 0; align-items: center">
                  <span class="stat-sub">场景名</span>
                  <input v-model="meshSceneName" class="input" style="width: 200px; padding: 2px 6px"
                         :placeholder="`缺省 ${fileName(detail.path).replace(/\.[^.]+$/, '')}`" />
                  <span class="stat-sub">（小写字母开头；空 = 按文件名推导）</span>
                </div>
                <div v-if="(detail.children ?? []).length">
                  <div class="stat-sub" style="margin-bottom: 2px">血缘下游（{{ detail.children!.length }}）：</div>
                  <div v-for="c in detail.children" :key="c.id" class="stat-sub mono">
                    {{ kindLabel(c.kind) }} · {{ STATUS_ZH[c.status] ?? c.status }} · {{ fileName(c.path) }}
                    <template v-if="c.dest_ref"> → {{ c.dest_ref }}</template>
                  </div>
                </div>
                <div v-else class="stat-sub">无派生子项</div>
              </td>
            </tr>
          </template>
          <tr v-if="!items.length && !loading">
            <td colspan="8" class="stat-sub" style="text-align: center">暂无回流项 —— 上传文件或点「运行时回流源」收口</td>
          </tr>
        </tbody>
      </table>
      <div class="stat-sub" style="margin-top: 6px">
        级别口径（票 101 定案）：L1 = 确定性优化自动执行（指标聚合/抽帧/解压路由/网格全链/数据集派发）；
        L2 = 依赖语义判断，必须人工复核（检出升标签/标注并入）；L0 = 仅登记+下载（点云/rar/USD/HDF5/未知，不解析不预览）。
      </div>
    </div>

    <div class="panel">
      <div class="panel-title">检出待确认队列（L2 · 升训练标签必须人工复核，不做阈值自动接受）</div>
      <div style="display: flex; gap: 8px; flex-wrap: wrap; align-items: center; margin-bottom: 8px">
        <select class="select" style="padding: 2px 6px" :value="activeQueue?.scene ?? ''"
                @change="openQueue(($event.target as HTMLSelectElement).value)">
          <option value="" disabled>选择队列…</option>
          <option v-for="q in queues" :key="q.scene" :value="q.scene">
            {{ q.scene }}（待处理 {{ q.counts.pending ?? 0 }}/{{ q.total }}）
          </option>
        </select>
        <input v-model="reviewer" class="input" style="width: 120px; padding: 2px 6px" placeholder="复核人" />
        <input v-model="targetDataset" class="input" style="width: 160px; padding: 2px 6px" placeholder="数据集名" />
        <select v-model="reclassTo" class="select" style="padding: 2px 6px">
          <option v-for="c in CLASSES" :key="c" :value="c">改为{{ CLS_ZH[c] }}</option>
        </select>
      </div>
      <table v-if="activeQueue" class="data-table">
        <thead>
          <tr>
            <th style="width: 28px"><input type="checkbox" :checked="allChecked" @change="toggleAll(($event.target as HTMLInputElement).checked)" /></th>
            <th>图/文件</th><th style="width: 70px">来源</th><th style="width: 80px">类别</th><th style="width: 70px">置信度</th><th style="width: 80px">状态</th>
          </tr>
        </thead>
        <tbody>
          <tr v-for="i in activeQueue.items" :key="i.qid" :class="{ dim: i.status !== 'pending' }">
            <td><input v-if="i.status === 'pending'" type="checkbox" :checked="checked.has(i.qid)" @change="toggleOne(i.qid)" /></td>
            <td class="mono">{{ i.origin === 'file' ? fileName(i.file_rel ?? '') : i.photo_id }}</td>
            <td><span class="tag">{{ i.source === 'real' ? '真机回灌' : i.source === 'upload' ? '上传' : i.source === 'file' ? '标注文件' : '渲染' }}</span></td>
            <td>{{ i.origin === 'file' ? (i.file_classes ?? []).map((c) => CLS_ZH[c] ?? c).join('/') : CLS_ZH[i.class ?? ''] ?? i.class }}</td>
            <td class="mono">{{ i.conf?.toFixed(2) ?? '—' }}</td>
            <td>
              <span class="tag" :class="i.status === 'accepted' ? 'done' : i.status === 'rejected' || i.status === 'deleted' ? 'warn' : ''">
                {{ STATUS_ZH[i.status] ?? i.status }}
              </span>
              <div v-if="i.label_file" class="stat-sub mono">{{ i.label_file }}</div>
            </td>
          </tr>
          <tr v-if="!activeQueue.items.length">
            <td colspan="6" class="stat-sub" style="text-align: center">队列为空（先上传照片→AI 检出，或在缺陷报告跑检出后回到本页）</td>
          </tr>
        </tbody>
      </table>
      <div v-if="activeQueue" style="display: flex; gap: 8px; margin-top: 8px; flex-wrap: wrap">
        <button class="btn" :disabled="!checkedIds.length" @click="review('accept', checkedIds)">接受并写标签（{{ checkedIds.length }}）</button>
        <button class="btn" :disabled="!checkedIds.length" @click="review('reject', checkedIds)">驳回（留痕）</button>
        <button class="btn" :disabled="!checkedIds.length" @click="review('reclassify', checkedIds)">批量改类别</button>
        <button class="btn" :disabled="!checkedIds.length" @click="review('delete', checkedIds)">删除</button>
      </div>
      <div class="stat-sub" style="margin-top: 6px">
        接受后写入数据集 <span class="mono">assets/backflow/datasets/&lt;名&gt;/</span>（images/ + labels/*.txt YOLO-seg + data.yaml +
        labels_lineage.json 血缘：模型版本/置信度/复核人/原框掩码）；驳回留痕。标签并入前不进训练集。
      </div>
      <template v-if="datasets.length">
        <div class="panel-title" style="margin-top: 14px">回流数据集（可直接发起微调）</div>
        <table class="data-table">
          <thead><tr><th>数据集</th><th style="width: 80px">图像</th><th style="width: 90px">标签文件</th><th style="width: 120px">操作</th></tr></thead>
          <tbody>
            <tr v-for="d in datasets" :key="d.name">
              <td class="mono">{{ d.name }}</td>
              <td class="mono">{{ d.images }}</td>
              <td class="mono">{{ d.label_files }}</td>
              <td><button class="btn" style="padding: 2px 10px" @click="launchFinetune(d)">发起微调（gpu）</button></td>
            </tr>
          </tbody>
        </table>
      </template>
    </div>
  </div>
</template>

<style scoped>
.dim { opacity: 0.55; }
.drop-zone.over { border-color: var(--accent, #4a9eff); background: rgba(74, 159, 255, 0.06); }
.select, .input { background: var(--bg-secondary, #16181d); color: var(--text-primary, #dfe3ea); border: 1px solid var(--border, #2a2e36); border-radius: 3px; }
tr.clickable:hover { cursor: pointer; }
</style>

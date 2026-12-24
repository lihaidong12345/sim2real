<script setup lang="ts">
import { computed, onMounted, onUnmounted, ref, watch } from 'vue'
import { useRouter } from 'vue-router'
import { api, type DeviceDTO, type SceneAssetDTO } from '@/api/client'
import { useUiStore, PROJECTS } from '@/stores/ui'

/* —— 票 106 P1-3 侧栏上下文：主导航下方「当前项目场景」「快捷设备」两个 compact 面板。
 * chip + 6px 状态色点（原型规范）；数据=真实接口（场景资产/设备池），非静态。
 * 品类过滤与设备管理页同规则（robot + kind 对应品类）；点 chip 直达对应页。 —— */
const router = useRouter()
const ui = useUiStore()

const scenes = ref<SceneAssetDTO[]>([])
const devices = ref<DeviceDTO[]>([])

const project = computed(() => PROJECTS.find((p) => p.id === ui.projectId) ?? PROJECTS[0])

const CATEGORY_KIND: Record<'dog' | 'drone', string> = { dog: 'quadruped', drone: 'drone' }
const SCENE_CAP = 4
const DEVICE_CAP = 4

const sceneChips = computed(() => scenes.value.slice(0, SCENE_CAP))
const sceneMore = computed(() => Math.max(0, scenes.value.length - SCENE_CAP))

const deviceChips = computed(() =>
  devices.value
    .filter((d) => d.type === 'robot' && d.kind === CATEGORY_KIND[ui.category])
    .slice(0, DEVICE_CAP),
)
const deviceMore = computed(() => {
  const n = devices.value.filter((d) => d.type === 'robot' && d.kind === CATEGORY_KIND[ui.category]).length
  return Math.max(0, n - DEVICE_CAP)
})

/* 状态色点：accent=就绪/在线可服务，danger=故障/离线，其余中性（idle/未知）。 */
function sceneDotCls(s: SceneAssetDTO): string {
  const st = (s.status || '').toLowerCase()
  if (['ready', 'ok', 'done', 'active'].includes(st)) return 'ok'
  if (['error', 'failed'].includes(st)) return 'bad'
  return ''
}
function deviceDotCls(d: DeviceDTO): string {
  if (d.status === 'online' || d.status === 'busy' || d.status === 'running') return 'ok'
  if (d.status === 'offline') return 'bad'
  return ''
}

async function refresh() {
  scenes.value = await api.listSceneAssets().catch(() => [])
  devices.value = await api.listDevices().catch(() => [])
}

function goScenes() {
  void router.push('/scenes')
}
function goDevices() {
  void router.push('/devices')
}

let timer: number | undefined
onMounted(() => {
  void refresh()
  timer = window.setInterval(refresh, 60_000)
})
onUnmounted(() => window.clearInterval(timer))
watch(() => ui.category, () => void refresh())
</script>

<template>
  <div class="ctx-root">
    <div class="ctx-panel">
      <div class="ctx-title">
        当前项目场景
        <span class="ctx-proj mono" :title="`项目：${project.name}（UI 外壳静态列表，票 102-Q3 口径）`">{{ project.name }}</span>
      </div>
      <div class="ctx-chips">
        <button
          v-for="s in sceneChips"
          :key="s.id"
          class="ctx-chip"
          :title="`场景：${s.name} · 状态 ${s.status || '—'}`"
          @click="goScenes"
        >
          <span class="ctx-dot" :class="sceneDotCls(s)"></span>
          <span class="ctx-chip-text">{{ s.name }}</span>
        </button>
        <button v-if="sceneMore > 0" class="ctx-chip more" :title="`其余 ${sceneMore} 个场景`" @click="goScenes">
          +{{ sceneMore }}
        </button>
        <span v-if="!scenes.length" class="ctx-empty">场景加载中 / 暂无场景</span>
      </div>
    </div>

    <div class="ctx-panel">
      <div class="ctx-title">快捷设备</div>
      <div class="ctx-chips">
        <button
          v-for="d in deviceChips"
          :key="d.id"
          class="ctx-chip"
          :title="`设备：${d.name} · ${d.status}`"
          @click="goDevices"
        >
          <span class="ctx-dot" :class="deviceDotCls(d)"></span>
          <span class="ctx-chip-text">{{ d.name }}</span>
        </button>
        <button v-if="deviceMore > 0" class="ctx-chip more" :title="`其余 ${deviceMore} 台设备`" @click="goDevices">
          +{{ deviceMore }}
        </button>
        <span v-if="!deviceChips.length" class="ctx-empty">当前品类暂无设备</span>
      </div>
    </div>
  </div>
</template>

<style scoped>
.ctx-root { padding: 4px 0 8px; }
.ctx-panel { padding: 8px 12px 4px; border-top: 1px solid var(--border-subtle); }
.ctx-title {
  font-size: 11px;
  font-weight: 600;
  color: var(--text-muted);
  letter-spacing: .8px;
  text-transform: uppercase;
  margin-bottom: 6px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}
.ctx-proj {
  font-size: 10px;
  color: var(--accent-text);
  letter-spacing: 0;
  text-transform: none;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.ctx-chips { display: flex; flex-wrap: wrap; gap: 4px; }
.ctx-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  max-width: 100%;
  padding: 2px 8px;
  font-size: 11px;
  cursor: pointer;
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  font-family: inherit;
  transition: background .12s, color .12s;
}
.ctx-chip:hover { background: var(--bg-hover); color: var(--text-primary); }
.ctx-chip.more { font-family: var(--mono); font-size: 10px; color: var(--text-muted); }
.ctx-chip-text { white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
/* 6px 状态色点（原型规范：状态点直径 6px） */
.ctx-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--border-strong);
  flex: none;
}
.ctx-dot.ok { background: var(--accent); }
.ctx-dot.bad { background: var(--danger); }
.ctx-empty { font-size: 11px; color: var(--text-muted); padding: 2px 0; }
</style>

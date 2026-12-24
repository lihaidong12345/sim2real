<script setup lang="ts">
import { computed } from 'vue'
import type { TaskDTO } from '@/api/client'
import Icon from '@/components/Icon.vue'

/**
 * 【原型·票121】任务简报 overlay（只在「任务中心/训练配置 → 监控/回放」的低频边界出现）。
 *
 * 设计约束：
 * - 是 overlay，不是路由门：目标页已在背后加载，`进入` 只揭层，不重建状态；
 * - 缩略图用真实场景首帧（原色），不做调色；
 * - 「跳过」写 localStorage，可在任务中心恢复；`brief` 参数在揭层时清掉，刷新不再弹。
 */
const props = defineProps<{
  open: boolean
  task: TaskDTO | null
  scene?: string
  thumbnail?: string | null
  mode: 'monitor' | 'replay'
}>()

const emit = defineEmits<{
  (e: 'enter'): void
  (e: 'skip'): void
  (e: 'open-monitor'): void
  (e: 'open-replay'): void
}>()

const STATUS_LABEL: Record<string, string> = {
  queued: '排队中',
  running: '运行中',
  paused: '已暂停',
  done: '已完成',
  failed: '失败',
  cancelled: '已取消',
}

const STATUS_TAG: Record<string, string> = {
  queued: '',
  running: 'running',
  paused: 'warn',
  done: 'done',
  failed: 'error',
  cancelled: 'warn',
}

const KIND_LABEL: Record<string, string> = {
  m2a: 'M2a 无人机闭环',
  m2b: 'M2b 避障航线',
  m3: 'M3 巡检航线',
  m4f: 'M4F 故障注入',
  m4: 'M4 机器狗训练',
  yolo_finetune: 'YOLO 缺陷分割微调',
  fake: '编排冒烟任务',
}

const kindLabel = computed(() => KIND_LABEL[props.task?.kind ?? ''] ?? props.task?.kind ?? '未知任务')
const statusLabel = computed(() => STATUS_LABEL[props.task?.status ?? ''] ?? props.task?.status ?? '—')
const statusTag = computed(() => STATUS_TAG[props.task?.status ?? ''] ?? '')
const canReplay = computed(
  () =>
    !!props.task &&
    ['m2a', 'm2b', 'm3', 'm4f'].includes(props.task.kind) &&
    ['done', 'failed'].includes(props.task.status),
)

const objective = computed(() => {
  const kind = props.task?.kind ?? ''
  if (kind === 'm2a') return 'SITL 优化 → 航线下发 → 执行 → 数据回流 → 指标修正；验证无人机闭环全链路。'
  if (kind === 'm2b') return '避障航线执行与接力落地；观测 FPV 视角下的障碍规避与交棒。'
  if (kind === 'm3') return '室内/室外巡检航线执行；观测定位源、越顶与传感器视图。'
  if (kind === 'm4f') return '故障注入与恢复过程；观测失败路径的诊断证据是否完整。'
  if (kind === 'm4') return '机器狗强化学习训练闭环；跟踪步态、奖励与训练进度。'
  if (kind === 'yolo_finetune') return '裂缝 / 剥落 / 渗水三类实例分割微调；跟踪 P/R/mAP 与损失。'
  return '任务执行与状态观测；进入监控查看实时遥测与场景。'
})

const risks = computed(() => {
  const out: string[] = []
  if (!props.task) out.push('无任务上下文')
  else {
    if (props.task.error) out.push(`异常：${props.task.error.slice(0, 60)}${props.task.error.length > 60 ? '…' : ''}`)
    if (props.task.status === 'failed') out.push('任务失败')
    if (props.task.status === 'cancelled') out.push('任务已取消')
    if (!props.scene) out.push('场景未绑定')
  }
  return out
})

const created = computed(() => {
  const raw = props.task?.created_at
  if (!raw) return '—'
  return raw.replace('T', ' ').slice(0, 19)
})

const primaryLabel = computed(() => (props.mode === 'monitor' ? '进入实时监控' : '进入实时监控'))
const secondaryLabel = computed(() => (props.mode === 'monitor' ? '查看回放' : '继续回放'))

function primary(): void {
  if (props.mode === 'monitor') emit('enter')
  else emit('open-monitor')
}
function secondary(): void {
  if (props.mode === 'monitor') {
    if (canReplay.value) emit('open-replay')
  } else {
    emit('enter')
  }
}
</script>

<template>
  <transition name="brief-fade">
    <div v-if="open" class="brief-overlay" role="dialog" aria-modal="true" aria-label="任务简报" data-test="mission-briefing">
      <div class="brief-shell">
        <span class="brief-corner tl"></span>
        <span class="brief-corner tr"></span>
        <span class="brief-corner bl"></span>
        <span class="brief-corner br"></span>

        <header class="brief-head">
          <span class="brief-kicker">MISSION BRIEFING · 任务简报</span>
          <span class="brief-head-meta">SIM2REAL // OPS · {{ task?.id?.slice(0, 8) ?? 'NO-TASK' }}</span>
        </header>

        <div class="brief-grid">
          <div class="brief-visual">
            <img v-if="thumbnail" :src="thumbnail" alt="任务场景缩略图（原色）" />
            <div v-else class="brief-placeholder">
              <div class="brief-placeholder-grid"></div>
              <span>{{ scene || '场景加载中' }}</span>
            </div>
            <span class="brief-visual-tag">ORIGINAL COLOR · {{ scene || '—' }}</span>
            <span class="brief-mode-tag">{{ mode === 'replay' ? 'REPLAY' : 'LIVE' }}</span>
            <span class="brief-scan"></span>
          </div>

          <div class="brief-body">
            <div class="brief-type">{{ kindLabel }}</div>
            <h2>{{ task?.name ?? '未选择任务' }}</h2>
            <div class="brief-id">{{ task?.id ?? '—' }}</div>

            <div class="brief-chips">
              <span class="tag" :class="statusTag">{{ statusLabel }}</span>
              <span class="tag">{{ task?.kind ?? '—' }}</span>
              <span class="tag">{{ task?.device_name ?? '未绑定设备' }}</span>
            </div>

            <div class="brief-metrics">
              <div class="brief-metric">
                <span class="label">进度</span>
                <div class="brief-progress"><i :style="{ width: `${task?.progress ?? 0}%` }"></i></div>
                <span class="val">{{ task?.progress ?? 0 }}%</span>
              </div>
              <div class="brief-metric">
                <span class="label">创建</span>
                <span class="val mono">{{ created }}</span>
              </div>
            </div>

            <div class="brief-section">
              <div class="brief-section-title">任务目标</div>
              <p>{{ objective }}</p>
            </div>

            <div class="brief-section">
              <div class="brief-section-title">风险 / 异常</div>
              <div v-if="risks.length" class="brief-risks">
                <span v-for="r in risks" :key="r" class="brief-risk"><Icon name="warn" class="inline" />{{ r }}</span>
              </div>
              <p v-else class="brief-ok"><Icon name="check" class="inline" />未发现异常信号</p>
            </div>

            <div class="brief-actions">
              <button class="btn btn-primary" data-test="brief-enter" @click="primary">{{ primaryLabel }}</button>
              <button
                class="btn"
                data-test="brief-replay"
                :disabled="mode === 'monitor' && !canReplay"
                @click="secondary"
              >{{ secondaryLabel }}</button>
              <button class="btn brief-skip" data-test="brief-skip" @click="$emit('skip')">跳过简报（以后不再显示）</button>
            </div>
            <div class="brief-hint">简报是覆盖层，不是路由门：目标页已在后台加载，进入不会重建任务状态。</div>
          </div>
        </div>
      </div>
    </div>
  </transition>
</template>

<style scoped>
.brief-overlay {
  position: fixed;
  inset: 0;
  z-index: 940;
  display: flex;
  align-items: center;
  justify-content: center;
  background:
    radial-gradient(circle at 50% 38%, rgba(16, 22, 26, 0.88) 0%, rgba(8, 10, 12, 0.96) 65%),
    rgba(8, 10, 12, 0.96);
  backdrop-filter: blur(2px);
}
.brief-shell {
  position: relative;
  width: min(1080px, calc(100vw - 64px));
  max-height: calc(100vh - 64px);
  overflow: auto;
  background: var(--bg-panel);
  border: 1px solid var(--border-strong);
  box-shadow: 0 18px 60px rgba(0, 0, 0, 0.65);
  padding: 18px 22px 20px;
}
.brief-corner {
  position: absolute;
  width: 22px;
  height: 22px;
  border-color: rgba(77, 191, 170, 0.9);
  border-style: solid;
  border-width: 0;
  z-index: 2;
}
.brief-corner.tl { left: 5px; top: 5px; border-left-width: 1px; border-top-width: 1px; }
.brief-corner.tr { right: 5px; top: 5px; border-right-width: 1px; border-top-width: 1px; }
.brief-corner.bl { left: 5px; bottom: 5px; border-left-width: 1px; border-bottom-width: 1px; }
.brief-corner.br { right: 5px; bottom: 5px; border-right-width: 1px; border-bottom-width: 1px; }

.brief-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding-bottom: 12px;
  margin-bottom: 16px;
  border-bottom: 1px solid var(--border);
}
.brief-kicker {
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 1.4px;
  color: var(--accent-text);
}
.brief-head-meta {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
}

.brief-grid {
  display: grid;
  grid-template-columns: minmax(0, 1.15fr) minmax(0, 1fr);
  gap: 22px;
  align-items: start;
}
.brief-visual {
  position: relative;
  aspect-ratio: 16 / 10;
  border: 1px solid var(--border-strong);
  background: var(--bg-canvas);
  overflow: hidden;
}
.brief-visual img {
  width: 100%;
  height: 100%;
  object-fit: cover;
  display: block;
}
.brief-visual::after {
  content: '';
  position: absolute;
  inset: 0;
  pointer-events: none;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.06) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.06) 1px, transparent 1px);
  background-size: 42px 42px;
}
.brief-placeholder {
  position: absolute;
  inset: 0;
  display: flex;
  align-items: center;
  justify-content: center;
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  letter-spacing: 0.6px;
}
.brief-placeholder-grid {
  position: absolute;
  inset: 0;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.08) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.08) 1px, transparent 1px);
  background-size: 42px 42px;
}
.brief-visual-tag,
.brief-mode-tag {
  position: absolute;
  z-index: 2;
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.6px;
  padding: 2px 7px;
  background: var(--overlay);
  border: 1px solid var(--border);
  color: var(--text-secondary);
}
.brief-visual-tag { left: 10px; bottom: 10px; }
.brief-mode-tag { right: 10px; top: 10px; color: var(--accent-text); border-color: var(--accent-dim); }
.brief-scan {
  position: absolute;
  left: 0;
  right: 0;
  top: 0;
  height: 1px;
  background: linear-gradient(90deg, transparent, rgba(77, 191, 170, 0.65), transparent);
  animation: brief-scan 4.5s linear infinite;
}
@keyframes brief-scan {
  0% { transform: translateY(0); opacity: 0; }
  10% { opacity: 1; }
  90% { opacity: 1; }
  100% { transform: translateY(100%); opacity: 0; }
}

.brief-type {
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 1px;
  color: var(--text-secondary);
  text-transform: uppercase;
}
.brief-body h2 {
  margin: 3px 0 2px;
  font-size: 20px;
  font-weight: 600;
  color: var(--text-primary);
}
.brief-id {
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  margin-bottom: 12px;
  word-break: break-all;
}
.brief-chips {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
  margin-bottom: 14px;
}
.brief-metrics {
  display: grid;
  grid-template-columns: 1fr auto;
  gap: 12px 18px;
  padding: 10px 12px;
  border: 1px solid var(--border);
  background: var(--bg-inset);
  margin-bottom: 14px;
}
.brief-metric {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 12px;
}
.brief-metric .label { color: var(--text-secondary); font-family: var(--mono); }
.brief-metric .val { color: var(--text-primary); font-family: var(--mono); }
.brief-progress {
  width: 110px;
  height: 5px;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
}
.brief-progress i {
  display: block;
  height: 100%;
  background: var(--accent);
  transition: width 0.3s;
}
.brief-section { margin-bottom: 14px; }
.brief-section-title {
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.8px;
  color: var(--text-muted);
  text-transform: uppercase;
  margin-bottom: 5px;
}
.brief-section p {
  margin: 0;
  font-size: 13px;
  line-height: 1.7;
  color: var(--text-secondary);
}
.brief-risks { display: flex; gap: 8px; flex-wrap: wrap; }
.brief-risk {
  display: inline-flex;
  align-items: center;
  padding: 2px 8px;
  font-size: 12px;
  font-family: var(--mono);
  color: var(--warning-text);
  border: 1px solid var(--warning-border);
  background: var(--warning-bg);
}
.brief-ok {
  display: inline-flex;
  align-items: center;
  color: var(--success-text) !important;
}
.brief-actions {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
  padding-top: 4px;
}
.brief-skip {
  margin-left: auto;
  color: var(--text-secondary);
  background: transparent;
}
.brief-hint {
  margin-top: 10px;
  font-size: 12px;
  color: var(--text-secondary);
  font-family: var(--mono);
  letter-spacing: 0.2px;
}
.brief-fade-enter-active,
.brief-fade-leave-active { transition: opacity 0.18s ease; }
.brief-fade-enter-from,
.brief-fade-leave-to { opacity: 0; }

@media (max-width: 900px) {
  .brief-grid { grid-template-columns: 1fr; }
}
</style>

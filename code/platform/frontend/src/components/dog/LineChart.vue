<script setup lang="ts">
/**
 * 通用折线图（票88 曲线三块共用）：SVG 手绘（依赖零增），ResizeObserver 自适应宽度。
 * - series：多条线（step=true 阶梯线，用于足接触 0/1 节律）；
 * - bands：横向 x 区间背景带（跌倒红带）；marks：竖参考线（ckpt 刻度）；
 * - cursor：播放指针（x 域值，非像素）；click → emit('pick', xVal)（seek/切 ckpt 联动；
 *   仅点击触发——mousemove 触发会造成 hover 刷屏 toast/seek 抖动，用户实测实锤）；
 * - zoom/tooltip/focus（票 108 P1-11，opt-in——缺省 false/null 时既有形态零变化）：
 *   zoom=滚轮 x 域缩放（锚点=光标）+双击复位；tooltip=悬停读数浮层（step 线取 ≤t 末值，
 *   其余取最近点）；focus=聚焦序列名（图例联动，非聚焦线降透明）。
 */
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'

export interface ChartSeries {
  name: string
  color: string
  points: Array<[number, number]>
  step?: boolean
  dash?: boolean
  width?: number
}
export interface ChartBand {
  x0: number
  x1: number
  color: string
  opacity?: number
}
export interface ChartMark {
  x: number
  color: string
  label?: string
}

const props = withDefaults(
  defineProps<{
    series: ChartSeries[]
    bands?: ChartBand[]
    marks?: ChartMark[]
    cursor?: number | null
    height?: number
    yMin?: number
    yMax?: number
    xLabel?: string
    zoom?: boolean
    tooltip?: boolean
    focus?: string | null
  }>(),
  { bands: () => [], marks: () => [], cursor: null, height: 120, xLabel: '', zoom: false, tooltip: false, focus: null },
)
const emit = defineEmits<{ pick: [x: number] }>()

const wrap = ref<HTMLElement | null>(null)
const width = ref(600)
let ro: ResizeObserver | null = null
const PAD_L = 34
const PAD_R = 10
const PAD_T = 8
const PAD_B = 16

onMounted(() => {
  ro = new ResizeObserver((entries) => {
    const w = entries[0]?.contentRect.width
    if (w && w > 40) width.value = Math.floor(w)
  })
  if (wrap.value) ro.observe(wrap.value)
})
onBeforeUnmount(() => ro?.disconnect())

const innerW = () => Math.max(10, width.value - PAD_L - PAD_R)
const innerH = () => props.height - PAD_T - PAD_B

function fullDomain(): { x0: number; x1: number; y0: number; y1: number } {
  let x0 = Infinity
  let x1 = -Infinity
  let y0 = Infinity
  let y1 = -Infinity
  for (const s of props.series)
    for (const [x, y] of s.points) {
      if (x < x0) x0 = x
      if (x > x1) x1 = x
      if (y < y0) y0 = y
      if (y > y1) y1 = y
    }
  if (!isFinite(x0)) {
    x0 = 0
    x1 = 1
  }
  if (!isFinite(y0)) {
    y0 = 0
    y1 = 1
  }
  if (props.yMin !== undefined) y0 = props.yMin
  if (props.yMax !== undefined) y1 = props.yMax
  else {
    const pad = (y1 - y0) * 0.08 || 0.1
    y0 -= pad
    y1 += pad
  }
  if (x1 - x0 < 1e-9) x1 = x0 + 1
  return { x0, x1, y0, y1 }
}

/* 票 108：zoom 缩放窗（数据源切换时复位，防旧窗悬在新域外） */
const zoomRange = ref<{ x0: number; x1: number } | null>(null)
watch(
  () => props.series,
  () => {
    zoomRange.value = null
    tip.value = null
  },
)

function domain(): { x0: number; x1: number; y0: number; y1: number } {
  const d = fullDomain()
  const z = zoomRange.value
  if (!z || z.x1 - z.x0 < 1e-9) return d
  return { ...d, x0: Math.max(d.x0, z.x0), x1: Math.min(d.x1, z.x1) }
}

function sx(x: number, d: { x0: number; x1: number }): number {
  return PAD_L + ((x - d.x0) / (d.x1 - d.x0)) * innerW()
}
function sy(y: number, d: { y0: number; y1: number }): number {
  return PAD_T + (1 - (y - d.y0) / (d.y1 - d.y0)) * innerH()
}

function pathOf(s: ChartSeries, d: { x0: number; x1: number; y0: number; y1: number }): string {
  if (!s.points.length) return ''
  const pts = s.step
    ? s.points.flatMap(([x, y], i): Array<[number, number]> => {
        const nx = s.points[i + 1]?.[0]
        return nx === undefined ? [[x, y]] : [
          [x, y],
          [nx, y],
        ]
      })
    : s.points
  return pts.map(([x, y], i) => `${i === 0 ? 'M' : 'L'}${sx(x, d).toFixed(1)},${sy(y, d).toFixed(1)}`).join(' ')
}

function onMove(ev: MouseEvent) {
  const d = domain()
  const rect = (ev.currentTarget as HTMLElement).getBoundingClientRect()
  const px = ev.clientX - rect.left
  const frac = Math.min(1, Math.max(0, (px - PAD_L) / innerW()))
  emit('pick', d.x0 + frac * (d.x1 - d.x0))
}

/* —— 票 108 P1-11：滚轮 x 域缩放（锚点=光标位置）+ 双击复位 —— */
function onWheel(ev: WheelEvent) {
  if (!props.zoom) return
  ev.preventDefault()
  const full = fullDomain()
  const rect = (ev.currentTarget as HTMLElement).getBoundingClientRect()
  const frac = Math.min(1, Math.max(0, (ev.clientX - rect.left - PAD_L) / innerW()))
  const d = domain()
  const xAt = d.x0 + frac * (d.x1 - d.x0)
  const factor = ev.deltaY > 0 ? 1.25 : 0.8 // 下滚=放大视野(缩回)、上滚=放大细节
  let x0 = xAt - (xAt - d.x0) * factor
  let x1 = xAt + (d.x1 - xAt) * factor
  const minSpan = Math.max((full.x1 - full.x0) / 200, 1e-6)
  if (x1 - x0 < minSpan) {
    const c = (x0 + x1) / 2
    x0 = c - minSpan / 2
    x1 = c + minSpan / 2
  }
  x0 = Math.max(full.x0, x0)
  x1 = Math.min(full.x1, x1)
  if (x0 <= full.x0 && x1 >= full.x1) zoomRange.value = null // 已放大回全域=复位
  else zoomRange.value = { x0, x1 }
}
function onDblClick() {
  zoomRange.value = null
}

/* —— 票 108 P1-11：悬停读数浮层（step 线取 ≤t 末值=阶梯语义；其余取最近采样点） —— */
interface TipRow {
  name: string
  color: string
  val: string
}
const tip = ref<{ x: number; y: number; t: number; rows: TipRow[] } | null>(null)

function nearestValue(points: Array<[number, number]>, t: number, step?: boolean): number | null {
  if (!points.length) return null
  if (step) {
    let v: number | null = null
    for (const p of points) {
      if (p[0] <= t) v = p[1]
      else break
    }
    return v
  }
  let best = points[0]
  for (const p of points) {
    if (Math.abs(p[0] - t) < Math.abs(best[0] - t)) best = p
  }
  return best[1]
}

function formatVal(v: number | null): string {
  if (v === null || !isFinite(v)) return '—'
  if (Math.abs(v) >= 100) return Math.round(v).toString()
  return String(+v.toFixed(2))
}

function onTipMove(ev: MouseEvent) {
  if (!props.tooltip) return
  const d = domain()
  const rect = (ev.currentTarget as HTMLElement).getBoundingClientRect()
  const px = ev.clientX - rect.left
  const frac = Math.min(1, Math.max(0, (px - PAD_L) / innerW()))
  const t = d.x0 + frac * (d.x1 - d.x0)
  const rows: TipRow[] = props.series
    .filter((s) => s.points.length)
    .map((s) => ({ name: s.name, color: s.color, val: formatVal(nearestValue(s.points, t, s.step)) }))
  tip.value = { x: px, y: ev.clientY - rect.top, t, rows }
}

function onTipLeave() {
  tip.value = null
}
</script>

<template>
  <div ref="wrap" class="lc-wrap" :style="{ height: `${height}px` }">
    <svg
      :width="width"
      :height="height"
      :viewBox="`0 0 ${width} ${height}`"
      @click="onMove"
      @wheel="onWheel"
      @dblclick="onDblClick"
      @mousemove="onTipMove"
      @mouseleave="onTipLeave"
    >
      <rect
        v-for="(b, i) in bands"
        :key="`b${i}`"
        :x="sx(b.x0, domain())"
        :y="PAD_T"
        :width="Math.max(1, sx(b.x1, domain()) - sx(b.x0, domain()))"
        :height="innerH()"
        :fill="b.color"
        :opacity="b.opacity ?? 0.18"
        pointer-events="none"
      />
      <line
        :x1="PAD_L"
        :y1="PAD_T + innerH()"
        :x2="PAD_L + innerW()"
        :y2="PAD_T + innerH()"
        stroke="var(--border)"
        stroke-width="1"
      />
      <line
        v-for="(m, i) in marks"
        :key="`m${i}`"
        :x1="sx(m.x, domain())"
        :y1="PAD_T"
        :x2="sx(m.x, domain())"
        :y2="PAD_T + innerH()"
        :stroke="m.color"
        stroke-width="1"
        stroke-dasharray="3 3"
        opacity="0.7"
        pointer-events="none"
      />
      <path
        v-for="(s, i) in series"
        :key="`s${i}`"
        :d="pathOf(s, domain())"
        fill="none"
        :stroke="s.color"
        :stroke-width="s.width ?? 1.6"
        :stroke-dasharray="s.dash ? '4 3' : undefined"
        :opacity="focus && s.name !== focus ? 0.15 : 1"
        pointer-events="none"
      />
      <line
        v-if="cursor != null"
        :x1="sx(cursor, domain())"
        :y1="PAD_T"
        :x2="sx(cursor, domain())"
        :y2="PAD_T + innerH()"
        stroke="var(--accent-text)"
        stroke-width="1.4"
        pointer-events="none"
      />
      <text :x="2" :y="PAD_T + 8" class="lc-tick">{{ (domain().y1).toFixed(1) }}</text>
      <text :x="2" :y="PAD_T + innerH()" class="lc-tick">{{ (domain().y0).toFixed(1) }}</text>
      <text v-if="xLabel" :x="PAD_L + innerW()" :y="height - 3" class="lc-tick" text-anchor="end">{{ xLabel }}</text>
    </svg>
    <!-- 票 108 P1-11：悬停读数浮层（随光标、贴边内收；不拦交互） -->
    <div
      v-if="tip"
      class="lc-tip"
      :style="{ left: `${Math.min(tip.x + 14, Math.max(0, width - 160))}px`, top: `${Math.max(2, tip.y - 18)}px` }"
    >
      <div class="lc-tip-t">t={{ tip.t.toFixed(2) }}s</div>
      <div v-for="r in tip.rows" :key="r.name" class="lc-tip-row">
        <i :style="{ background: r.color }"></i>{{ r.name }} <b>{{ r.val }}</b>
      </div>
    </div>
  </div>
</template>

<style scoped>
.lc-wrap {
  width: 100%;
  position: relative;
  cursor: crosshair;
}
svg {
  display: block;
}
.lc-tick {
  font-family: var(--mono);
  font-size: 12px;
  fill: var(--text-secondary);
}
/* 票 108 P1-11：悬停读数浮层（HUD 底+发丝线，等宽数据值） */
.lc-tip {
  position: absolute;
  z-index: 5;
  background: var(--bg-hud);
  border: 1px solid var(--border);
  padding: 4px 8px;
  font-family: var(--mono);
  font-size: 12px;
  line-height: 1.5;
  color: var(--text-secondary);
  pointer-events: none;
  white-space: nowrap;
}
.lc-tip-t {
  color: var(--text-primary);
  margin-bottom: 2px;
}
.lc-tip-row i {
  display: inline-block;
  width: 8px;
  height: 8px;
  margin-right: 4px;
}
.lc-tip-row b {
  font-weight: 400;
  color: var(--text-primary);
}
</style>

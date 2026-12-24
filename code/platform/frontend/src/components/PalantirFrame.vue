<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref } from 'vue'

/**
 * 【原型·票121】Palantir 外壳：四角框线 / 边缘刻度 / 网格 / 时间与读数。
 *
 * 纯 CSS 叠加，`pointer-events: none`，**不改变画布像素**：不加 filter、不改场景、
 * 不压曝光。Palantir 识别度来自 1px 线框与等宽 HUD，而不是给内容调色。
 */
const props = withDefaults(
  defineProps<{
    active?: boolean
    /** 顶部/底部居中标签，如 `SCENE // ORIGINAL COLOR` */
    label?: string
    /** 读数字符串（HUD 内容由宿主页提供，组件不猜数据） */
    readout?: string
    /** 图例色块；宿主页已有图例时留空 */
    legend?: Array<{ label: string; color: string }>
    live?: boolean
    labelPosition?: 'top' | 'bottom' | 'bottom-right'
    /** 顶部居中标签的水平落点；监控页要避开右视口小窗 */
    labelOffset?: string
    readoutPosition?: 'top' | 'bottom'
    readoutTopOffset?: number
    showClock?: boolean
  }>(),
  {
    active: false,
    label: '',
    readout: '',
    legend: () => [],
    live: false,
    labelPosition: 'top',
    labelOffset: '50%',
    readoutPosition: 'bottom',
    readoutTopOffset: 42,
    showClock: true,
  },
)

const now = ref(new Date())
let timer: number | undefined
onMounted(() => {
  if (!props.active) return
  timer = window.setInterval(() => (now.value = new Date()), 1000)
})
onBeforeUnmount(() => window.clearInterval(timer))

const clock = computed(() => {
  const iso = now.value.toISOString().slice(0, 19).replace('T', ' ')
  return `${iso}Z`
})
</script>

<template>
  <div v-if="active" class="pfs" data-test="palantir-frame" aria-hidden="true">
    <div class="pfs-grid"></div>
    <div class="pfs-ruler top"></div>
    <div class="pfs-ruler bottom"></div>
    <div class="pfs-ruler left"></div>
    <div class="pfs-ruler right"></div>
    <div class="pfs-cross"></div>
    <span class="pfs-corner tl"></span>
    <span class="pfs-corner tr"></span>
    <span class="pfs-corner bl"></span>
    <span class="pfs-corner br"></span>

    <div
      v-if="label"
      class="pfs-label"
      :class="labelPosition"
      :style="labelPosition === 'top' ? { left: labelOffset } : undefined"
    >
      <span class="pfs-dot" :class="{ live }"></span>
      <span>{{ label }}</span>
    </div>
    <div v-if="showClock" class="pfs-clock">{{ clock }}</div>
    <div
      v-if="readout"
      class="pfs-readout"
      :class="readoutPosition"
      :style="readoutPosition === 'top' ? { top: `${readoutTopOffset}px` } : undefined"
    >{{ readout }}</div>
    <div v-if="legend.length" class="pfs-legend">
      <span v-for="item in legend" :key="item.label">
        <i :style="{ background: item.color }"></i>{{ item.label }}
      </span>
    </div>
  </div>
</template>

<style scoped>
.pfs {
  position: absolute;
  inset: 0;
  z-index: 6;
  pointer-events: none;
  overflow: hidden;
}
/* 只画线，不铺底色：不改变画布像素与曝光 */
.pfs-grid {
  position: absolute;
  inset: 0;
  background-image:
    linear-gradient(rgba(77, 191, 170, 0.055) 1px, transparent 1px),
    linear-gradient(90deg, rgba(77, 191, 170, 0.055) 1px, transparent 1px);
  background-size: 64px 64px;
}
.pfs-ruler {
  position: absolute;
  opacity: 0.42;
}
.pfs-ruler.top,
.pfs-ruler.bottom {
  left: 8px;
  right: 8px;
  height: 7px;
  background-image: repeating-linear-gradient(
    90deg,
    rgba(77, 191, 170, 0.9) 0 1px,
    transparent 1px 14px
  );
}
.pfs-ruler.top { top: 0; }
.pfs-ruler.bottom { bottom: 0; }
.pfs-ruler.left,
.pfs-ruler.right {
  top: 8px;
  bottom: 8px;
  width: 7px;
  background-image: repeating-linear-gradient(
    180deg,
    rgba(77, 191, 170, 0.9) 0 1px,
    transparent 1px 14px
  );
}
.pfs-ruler.left { left: 0; }
.pfs-ruler.right { right: 0; }

.pfs-corner {
  position: absolute;
  width: 26px;
  height: 26px;
  border-color: rgba(77, 191, 170, 0.9);
  border-style: solid;
  border-width: 0;
  filter: drop-shadow(0 0 3px rgba(77, 191, 170, 0.35));
}
.pfs-corner.tl { left: 6px; top: 6px; border-left-width: 1px; border-top-width: 1px; }
.pfs-corner.tr { right: 6px; top: 6px; border-right-width: 1px; border-top-width: 1px; }
.pfs-corner.bl { left: 6px; bottom: 6px; border-left-width: 1px; border-bottom-width: 1px; }
.pfs-corner.br { right: 6px; bottom: 6px; border-right-width: 1px; border-bottom-width: 1px; }

.pfs-cross {
  position: absolute;
  left: 50%;
  top: 50%;
  width: 26px;
  height: 26px;
  transform: translate(-50%, -50%);
  opacity: 0.38;
  background:
    linear-gradient(rgba(77, 191, 170, 0.9), rgba(77, 191, 170, 0.9)) center / 1px 100% no-repeat,
    linear-gradient(90deg, rgba(77, 191, 170, 0.9), rgba(77, 191, 170, 0.9)) center / 100% 1px no-repeat;
}
.pfs-cross::after {
  content: '';
  position: absolute;
  inset: 8px;
  border: 1px solid rgba(77, 191, 170, 0.55);
  border-radius: 50%;
}

.pfs-label {
  position: absolute;
  left: 50%;
  transform: translateX(-50%);
  z-index: 2;
  display: inline-flex;
  align-items: center;
  gap: 7px;
  padding: 2px 10px;
  background: var(--overlay);
  border: 1px solid rgba(77, 191, 170, 0.42);
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.8px;
  color: var(--text-secondary);
  white-space: nowrap;
}
.pfs-label.top { top: 10px; }
.pfs-label.bottom { bottom: 10px; }
.pfs-label.bottom-right {
  right: 12px;
  bottom: 10px;
  left: auto;
  transform: none;
}
.pfs-dot {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: var(--accent-dim);
  flex: none;
}
.pfs-dot.live {
  background: var(--accent-text);
  animation: pfs-pulse 2s infinite;
}
@keyframes pfs-pulse {
  0%, 100% { opacity: 1; box-shadow: 0 0 0 0 rgba(77, 191, 170, 0.5); }
  50% { opacity: 0.5; box-shadow: 0 0 0 4px rgba(77, 191, 170, 0); }
}

.pfs-clock {
  position: absolute;
  top: 44px;
  right: 12px;
  z-index: 2;
  padding: 2px 8px;
  background: var(--overlay);
  border: 1px solid var(--border);
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  white-space: nowrap;
}
.pfs-readout {
  position: absolute;
  left: 12px;
  z-index: 2;
  padding: 3px 9px;
  background: var(--overlay);
  border: 1px solid rgba(77, 191, 170, 0.32);
  font-family: var(--mono);
  font-size: 12px;
  letter-spacing: 0.3px;
  color: var(--text-secondary);
  white-space: nowrap;
  font-variant-numeric: tabular-nums;
}
.pfs-readout.bottom { bottom: 12px; }
.pfs-legend {
  position: absolute;
  right: 12px;
  bottom: 12px;
  z-index: 2;
  display: flex;
  gap: 10px;
  padding: 4px 9px;
  background: var(--overlay);
  border: 1px solid var(--border);
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
}
.pfs-legend span {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  white-space: nowrap;
}
.pfs-legend i {
  width: 12px;
  height: 3px;
  display: inline-block;
  flex: none;
}
</style>

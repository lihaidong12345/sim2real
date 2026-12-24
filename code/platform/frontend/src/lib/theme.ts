/**
 * 设计令牌读取（票104）。
 * CSS 是唯一色值来源（styles/main.css）；三 3D/Canvas/ECharts 等 JS 侧
 * 在装配时读一次令牌，避免在 TS 里散落十六进制色值。
 */
const cache = new Map<string, string>()

export function cssVar(name: string, fallback = ''): string {
  const hit = cache.get(name)
  if (hit !== undefined) return hit
  const raw =
    typeof document === 'undefined'
      ? ''
      : getComputedStyle(document.documentElement).getPropertyValue(name).trim()
  if (raw) {
    cache.set(name, raw)
    return raw
  }
  return fallback
}

/** 连续色板一次取齐（图表系列等固定长度场景）。 */
export function cssVars(names: string[], fallbacks: string[]): string[] {
  return names.map((name, i) => cssVar(name, fallbacks[i] ?? ''))
}

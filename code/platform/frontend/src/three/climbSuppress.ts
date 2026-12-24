/**
 * 票68 续：接力交棒「落地重生爬升段」显示层抑制（纯逻辑，无 three 依赖）。
 *
 * 背景：接力段间是「上段实例空中收尾→下一段正下地面重生」（票24/61 拍板物理形态），
 * 票68 已把拼接缝断线，但新段自地面的爬升轨迹仍照画——贴墙出生点（实测距足印外
 * 4.7m~36m，零穿模）+ 巡航 27m 与最高段屋顶同高，观感上爬升柱贴屋檐拔起，用户判突兀。
 *
 * 口径（2026-09-28 用户拍板=过滤爬升段+交接标注）：真值数据零改动；回放/监控的
 * 3D 轨迹与机体在 seg_break 后进入抑制——机体保持上段末巡航点，直到新段爬升完成
 * （vz 回落平台）才 snap 过去并打「交棒·落地重生（爬升已省略）」标注。任务起始的
 * seg_break（首份 trace）是正常起飞段，不过滤。
 *
 * 失效保护（fail-open）：sample 时间倒退（回放 scrub）、armed 60s 未见爬升、抑制全程
 * 超 180s——任一命中即恢复逐样本直显，宁可多画不丢真值。
 */

export interface SuppressSample {
  t: number
  pos: { e: number; n: number; u: number }
  seg_break?: boolean
}

export interface SuppressDecision {
  /** 样本是否进 3D（轨迹线+机体插值目标）。false=显示层吞掉（HUD 等真值文本不受影响） */
  pass: boolean
  /** pass 且 true：以 seg_break 语义入（轨迹断线+机体 snap+航向重锚） */
  snap: boolean
  /** true=本次 snap 是交棒爬升收敛点（视图负责生成标注文案；序号由视图按样本数组数出，
   * 状态机内部计数会随回放重放累计，不可用作序号——验收实锤第二课） */
  relay: boolean
}

const ARM_TIMEOUT_S = 60 // armed 后未见爬升的放行时限
const TOTAL_TIMEOUT_S = 180 // 抑制全程兜底时限
const CLIMB_VZ = 1.5 // m/s，判定进入爬升
// 票68 续验收实锤（第三棒漏滤）两课：
// ①trace 近重复时间戳样本（dt≈0.02s）的 u 噪声被算成 vz≈15m/s 假尖峰，armed 在地面
//   误入 climbing 随即假收敛——与票32「dt 抖动致 SPD 尖峰」同病灶 → vz 判型只认 dt≥0.2s；
// ②爬升中途有 1s 级减速停顿（5.5m 处 vz 短暂 <0.5 后以 3m/s 续爬），固定 3 样本
//   plateau 计数在停顿处假收敛 → 收敛判据改滑窗净升量：最近 ~3s 净升 <1.5m 才算到顶。
const MIN_DT_FOR_VZ = 0.2
const CLIMB_MIN_RISE_M = 2.0
const WINDOW_N = 10 // 收敛滑窗样本数（≈3s @10Hz/抽稀 dt0.3s）
const WINDOW_FLAT_M = 1.5 // 窗口净升量低于此值=爬升收敛

export function createClimbSuppress() {
  let state: 'idle' | 'armed' | 'climbing' = 'idle'
  let firstBreakSeen = false // 首个 seg_break=任务起始（起飞段照常显示），其余=交棒
  let lastT = 0
  let lastU = 0
  let breakU = 0
  let windowU: number[] = []
  let stateT0 = 0

  function reset() {
    state = 'idle'
    firstBreakSeen = false
    lastT = 0
    lastU = 0
    breakU = 0
    windowU = []
    stateT0 = 0
  }

  function release(snap: boolean, relay: boolean): SuppressDecision {
    state = 'idle'
    return { pass: true, snap, relay }
  }

  function feed(s: SuppressSample): SuppressDecision {
    if (s.seg_break) {
      lastT = s.t
      lastU = s.pos.u
      if (!firstBreakSeen) {
        // 任务起始：起飞段照常显示（视图按 seg_break 语义 snap+断线）
        firstBreakSeen = true
        state = 'idle'
        return { pass: true, snap: true, relay: false }
      }
      // 交棒：进入抑制，机体保持上段末位（本样本不进 3D）
      state = 'armed'
      breakU = s.pos.u
      windowU = []
      stateT0 = s.t
      return { pass: false, snap: false, relay: false }
    }
    const dt = s.t - lastT
    // 近重复时间戳：vz 不可信，不参与判型也不进滑窗（lastT 不更新，区间累计）
    const vzTrust = dt >= MIN_DT_FOR_VZ
    const vz = vzTrust && dt > 0 ? (s.pos.u - lastU) / dt : 0
    if (vzTrust) {
      lastT = s.t
      lastU = s.pos.u
    }
    if (state === 'idle') return { pass: true, snap: false, relay: false }
    // 失效保护：时间倒退（scrub）/armed 久无爬升/抑制全程超时 → 恢复直显
    if (dt < -0.5 || s.t - stateT0 > TOTAL_TIMEOUT_S)
      return release(false, false)
    if (state === 'armed') {
      if (vz > CLIMB_VZ && s.pos.u - breakU >= CLIMB_MIN_RISE_M) {
        state = 'climbing'
        windowU = [s.pos.u]
      } else if (s.t - stateT0 > ARM_TIMEOUT_S) {
        return release(false, false)
      }
      return { pass: false, snap: false, relay: false }
    }
    // climbing：滑窗净升量判收敛（中途减速停顿不再误判）
    if (vzTrust) {
      windowU.push(s.pos.u)
      if (windowU.length > WINDOW_N) windowU.shift()
    }
    if (windowU.length >= WINDOW_N && s.pos.u - windowU[0] < WINDOW_FLAT_M)
      return release(true, true)
    return { pass: false, snap: false, relay: false }
  }

  /** 回放 scrub/换景：仅解除当前抑制态（任务起始标志保留——scrub 后再遇交棒仍正确抑制）。 */
  function invalidate() {
    state = 'idle'
  }

  return { feed, reset, invalidate }
}

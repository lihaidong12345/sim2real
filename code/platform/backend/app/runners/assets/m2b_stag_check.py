#!/usr/bin/env python3
"""票63 轨迹停滞看门狗（纯后端，链路盲区补齐）：m2b 实时 trace 位置长时间不动=规划器
连败悬停特征（实飞两锤：869/4205 次连败、机体冻结 100s/130s，链路全盲任务烧完时长）。

用法: python3 m2b_stag_check.py <trace.csv> <DUR秒>
判定: 最近 20s 窗口内样本 ≥50 且三轴位置极差 < 0.1m（毫米级微噪=物理真悬停）
      且任务中途（首样本起 60s < elapsed < DUR−45s，避开起飞前静置与收尾降落）。
输出: 停滞时打一行原因（m2b_route_flight.sh 据此 STAGNATION_ABORT exit 43）；
      未停滞/样本不足/文件缺失静默退出 0。

排除口径：起飞前地面静置（elapsed≤60s）与末段降落保持（elapsed>DUR−45s）不算停滞；
接力段间互不影响（每段独立脚本实例独立判定）。"""
import csv
import sys

WINDOW_S = 20.0
MIN_SAMPLES = 50
SPREAD_M = 0.1
GRACE_START_S = 60.0
GRACE_END_S = 45.0


def _stationary_duration_s(rows: list[tuple[float, float, float, float]],
                           spread_m: float) -> float:
    """尾向扩窗算真实静止时长：从末样本往回累计，直到三轴极差 ≥ spread_m。
    票70 修正：旧文案打 elapsed（trace 总时长）冒充"无移动"时长——0927 实飞
    seg2 打了"151s 无移动"，真实静止仅 ~25s，排查时严重误导。"""
    mins = maxs = None
    dur = 0.0
    for t, x, y, z in reversed(rows):
        if mins is None:
            mins = [x, y, z]
            maxs = [x, y, z]
        else:
            for i, v in enumerate((x, y, z)):
                mins[i] = min(mins[i], v)
                maxs[i] = max(maxs[i], v)
        if max(maxs[i] - mins[i] for i in range(3)) >= spread_m:
            break
        dur = rows[-1][0] - t
    return dur


def main() -> int:
    if len(sys.argv) < 3:
        return 0
    path, dur = sys.argv[1], float(sys.argv[2])
    rows = []
    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            for r in csv.reader(fh):
                if not r or not r[0] or r[0][0] not in "0123456789":
                    continue  # 表头 / F, 冻结标记行
                try:
                    rows.append((float(r[0]), float(r[1]), float(r[2]), float(r[3])))
                except ValueError:
                    continue
    except OSError:
        return 0
    if len(rows) < MIN_SAMPLES:
        return 0
    t_last = rows[-1][0]
    win = [x for x in rows if x[0] >= t_last - WINDOW_S]
    if len(win) < MIN_SAMPLES:
        return 0
    axes = list(zip(*((x[1], x[2], x[3]) for x in win)))
    spread = max(max(a) - min(a) for a in axes)
    if spread >= SPREAD_M:
        return 0
    elapsed = t_last - rows[0][0]
    if elapsed <= GRACE_START_S or elapsed > dur - GRACE_END_S:
        return 0
    _, x, y, z = win[-1]
    still = _stationary_duration_s(rows, SPREAD_M)
    print(
        f"trace 位置已 {still:.0f}s 无移动（近{WINDOW_S:.0f}s 三轴极差 {spread:.3f}m<"
        f"{SPREAD_M}m）@(x={x:.1f},y={y:.1f},z={z:.1f})——悬停停滞特征（票63/票70："
        f"连败或贴障钳制到达自停均此形态），提前收尾判异常"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

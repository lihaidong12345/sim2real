#!/usr/bin/env python3
"""票66-A 单程交棒末点侦测：m2b trace 位置进入末航点到达半径 → 打一行原因
（m2b_route_flight.sh 连续 3 次命中即提前收尾交棒，不再烧完段时长）。

帧口径：末航点来自 route_meta.json（m2b_make_route_params.py 单程模式产出，
planner 帧=ENU−spawn）；m2b trace 原点=boot=spawn，仅 ned→ENU 换轴——同帧可直接
算距离。到达半径=fsm/thresh_no_replan_meter（FSM odom 门同一口径）。
未命中/样本不足/文件缺失/契约残缺一律静默退出 0（与 m2b_stag_check.py 同纪律，
误收尾比晚收尾危害大，判据不足宁可交给既有停滞看门狗）。
"""
import csv
import json
import math
import sys


def main() -> int:
    if len(sys.argv) < 3:
        return 0
    trace_path, meta_path = sys.argv[1], sys.argv[2]
    try:
        with open(meta_path, encoding="utf-8") as fh:
            meta = json.load(fh)
        if meta.get("loop_mode", True):
            return 0
        fx, fy, fz = (float(v) for v in meta["final_wp"])
        radius = float(meta.get("arrival_radius", 2.0))
    except (OSError, ValueError, TypeError, KeyError):
        return 0
    last = None
    try:
        with open(trace_path, encoding="utf-8", errors="replace") as fh:
            for r in csv.reader(fh):
                if not r or not r[0] or r[0][0] not in "0123456789":
                    continue  # 表头 / F, 冻结标记行
                try:
                    last = (float(r[1]), float(r[2]), float(r[3]))
                except (ValueError, IndexError):
                    continue
    except OSError:
        return 0
    if last is None:
        return 0
    d = math.dist(last, (fx, fy, fz))
    if d >= radius:
        return 0
    print(
        f"末航点到达：trace ({last[0]:.1f},{last[1]:.1f},{last[2]:.1f}) 距末航点 "
        f"({fx:.1f},{fy:.1f},{fz:.1f}) {d:.2f}m < 半径 {radius:.1f}m —— "
        f"单程交棒提前收尾（票66-A）"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

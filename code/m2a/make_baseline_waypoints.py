#!/usr/bin/env python3
"""M2a I3: 由覆盖目标点 CSV 生成安全基线航线 (.waypoints v1)。

基线模式（naive，顺序巡检，优化器的"零号对手"）：
  每塔 5 点：巡航高度到达塔侧上方 → 降左挂点侧悬停 → 越塔顶悬停 →
            降右挂点侧悬停 → 回巡航高度 → 下一塔
安全性依据见 code/m2a/waypoints-format.md 的安全约束一节。

用法: python3 make_baseline_waypoints.py <targets.csv> <out.waypoints>
"""
import sys

CRUISE_ALT = 27.0      # 跨塔巡航高（> 地线 24.2 + 余量）
STANDOFF_Y = 8.0       # 挂点侧向观察位（|y|=8，距导线 y=±5 侧向 3m）
INSPECT_ALT = 21.0     # 挂点观察高（与导线同高，侧向 3m 外）
TOP_ALT = 27.0         # 塔顶上方悬停高（塔高 24 + 3）
HOLD_PHASE_S = 4.0     # 挂点悬停
HOLD_TOP_S = 3.0       # 塔顶悬停
SPEED_CRUISE = 8.0
SPEED_INSPECT = 3.0
SPEED_TOP = 4.0


def parse_targets(path):
    rows = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split(",")
            rows.append({"x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
                         "type": p[3], "side": p[4], "note": p[5] if len(p) > 5 else ""})
    return rows


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    targets = parse_targets(sys.argv[1])

    # 按塔分组（x 相同为一塔），塔序按 x 升序
    towers = {}
    for t in targets:
        towers.setdefault(t["x"], []).append(t)
    xs = sorted(towers)

    lines = [
        "# M2A waypoints v1 — baseline_v0 (naive sequential, generated)",
        f"# source: {sys.argv[1]}  pattern: per-tower L/R phase + top, cruise above wires",
        "ORIGIN 30.0 114.0 50.0",
        f"TAKEOFF_ALT {CRUISE_ALT}",
        f"SPEED_DEFAULT {SPEED_CRUISE}",
    ]
    for x in xs:
        sides = {t["side"]: t for t in towers[x]}
        assert set(sides) >= {"left", "right"}, f"tower x={x} missing phase targets"
        # 1) 巡航高度到塔左侧上方（首塔此点即起飞后的去向）
        lines.append(f"WP {x} {-STANDOFF_Y} {CRUISE_ALT} 0 {SPEED_CRUISE} 1")
        # 2) 降至左挂点侧观察
        lines.append(f"WP {x} {-STANDOFF_Y} {INSPECT_ALT} {HOLD_PHASE_S} {SPEED_INSPECT} 0")
        # 3) 越塔顶（塔顶上方悬停）
        lines.append(f"WP {x} 0 {TOP_ALT} {HOLD_TOP_S} {SPEED_TOP} 0")
        # 4) 降至右挂点侧观察
        lines.append(f"WP {x} {STANDOFF_Y} {INSPECT_ALT} {HOLD_PHASE_S} {SPEED_INSPECT} 0")
        # 5) 回巡航高度
        lines.append(f"WP {x} {STANDOFF_Y} {CRUISE_ALT} 0 {SPEED_CRUISE} 1")
    lines.append("# end: executor lands at final position")

    out = sys.argv[2]
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    n_wp = sum(1 for l in lines if l.startswith("WP "))
    print(f"wrote {out}: {n_wp} waypoints, {len(xs)} towers")


if __name__ == "__main__":
    main()

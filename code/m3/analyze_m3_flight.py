#!/usr/bin/env python3
"""M3-I2 轨迹分析与证据图：到点误差、环径统计、俯视轨迹图（Windows venv 运行）.

用法: python analyze_m3_flight.py <trace.csv> [--out <png>]
坐标系: trace 为 PX4 local NED（x=北, y=东, z=下，原点=空中出生点 世界 z=1.0）
输出: 控制台指标 JSON + 俯视轨迹图（场景包围盒 + 环目标点 + 实飞轨迹）
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

HOME_WORLD_Z = 1.0
RING_CENTER = (0.1, -1.105)
RING_R = 0.5
# 与 fly_ring_offboard.py 一致的环点（场景坐标）
ANG = [(1, 0), (0.707, -0.707), (0, -1), (-0.707, -0.707), (-1, 0), (-0.707, 0.707), (0, 1), (0.707, 0.707)]
TARGETS = [(RING_CENTER[0] + RING_R * i, RING_CENTER[1] + RING_R * j) for i, j in ANG] + [RING_CENTER]
SCENE_BBOX = (-0.88, -2.37, 2.2, 2.5)  # 网格覆盖范围 (xmin, ymin, xmax, ymax)


def ned_to_scene(x_n: float, y_e: float):
    """NED(x=北,y=东) → 场景(x=东,y=北): x_e = y_ned, y_n = x_ned"""
    return y_e, x_n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace", type=Path)
    ap.add_argument("--out", type=Path, default=None)
    args = ap.parse_args()

    rows = list(csv.DictReader(open(args.trace)))
    for r in rows:
        r["t"] = float(r["t_s"])
        r["x"] = float(r["x_ned"])
        r["y"] = float(r["y_ned"])
        r["z"] = float(r["z_ned"])

    phases = {}
    for r in rows:
        phases.setdefault(r["phase"], []).append(r)

    report = {"rows": len(rows), "duration_s": rows[-1]["t"] - rows[0]["t"]}

    # 环飞段逐航点统计（按 seq 分组）
    ring = phases.get("ring", [])
    per_wp = {}
    for r in ring:
        per_wp.setdefault(int(r["seq"]), []).append(r)
    errs, radii = [], []
    for seq in sorted(per_wp):
        tx, ty = TARGETS[seq - 1]
        pts = per_wp[seq]
        # 悬停段后半程均值作为到位位置（滤掉转移瞬态）
        settle = pts[len(pts) // 2:] if len(pts) >= 4 else pts
        ex = sum(ned_to_scene(p["x"], p["y"])[0] for p in settle) / len(settle)
        ey = sum(ned_to_scene(p["x"], p["y"])[1] for p in settle) / len(settle)
        err = math.hypot(ex - tx, ey - ty)
        rad = math.hypot(ex - RING_CENTER[0], ey - RING_CENTER[1])
        errs.append(err)
        radii.append(rad if seq <= 8 else None)
    ring_errs = [e for e, s in zip(errs, sorted(per_wp)) if s <= 8]
    report["ring_waypoint_error_m"] = {
        "mean": round(sum(ring_errs) / len(ring_errs), 3),
        "max": round(max(ring_errs), 3),
        "per_wp": [round(e, 3) for e in errs],
    }
    rr = [r for r in radii if r is not None]
    report["ring_radius_m"] = {"mean": round(sum(rr) / len(rr), 3), "min": round(min(rr), 3), "max": round(max(rr), 3)}

    # 高度统计（环飞段）
    z_world = [HOME_WORLD_Z - p["z"] for p in ring]
    report["ring_alt_world_m"] = {"mean": round(sum(z_world) / len(z_world), 3),
                                  "min": round(min(z_world), 3), "max": round(max(z_world), 3)}

    # 全程水平范围（是否越出场景）
    xs = [ned_to_scene(p["x"], p["y"])[0] for p in rows]
    ys = [ned_to_scene(p["x"], p["y"])[1] for p in rows]
    report["flight_xy_extent_scene"] = [round(min(xs), 2), round(min(ys), 2), round(max(xs), 2), round(max(ys), 2)]
    report["inside_scene_bbox"] = bool(
        SCENE_BBOX[0] <= min(xs) and min(ys) <= SCENE_BBOX[1] and
        max(xs) <= SCENE_BBOX[2] and max(ys) <= SCENE_BBOX[3])

    print(json.dumps(report, indent=2, ensure_ascii=False))

    if args.out:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(figsize=(7, 8))
        ax.add_patch(plt.Rectangle((SCENE_BBOX[0], SCENE_BBOX[1]),
                                   SCENE_BBOX[2] - SCENE_BBOX[0], SCENE_BBOX[3] - SCENE_BBOX[1],
                                   fill=False, edgecolor="gray", lw=1.5, label="mesh 覆盖范围"))
        circ = plt.Circle(RING_CENTER, RING_R, fill=False, edgecolor="green", ls="--", label="目标环 r=0.5m")
        ax.add_patch(circ)
        tx = [t[0] for t in TARGETS]
        ty = [t[1] for t in TARGETS]
        ax.scatter(tx, ty, c="green", s=28, zorder=3, label="目标航点")
        for phase, color in (("climb", "orange"), ("ring", "tab:blue"), ("descend", "red"), ("land", "darkred")):
            pts = phases.get(phase, [])
            if pts:
                ax.plot([ned_to_scene(p["x"], p["y"])[0] for p in pts],
                        [ned_to_scene(p["x"], p["y"])[1] for p in pts],
                        ".", ms=2.5, color=color, label=phase)
        ax.set_aspect("equal")
        ax.set_xlabel("scene x [m] (E)")
        ax.set_ylabel("scene y [m] (N)")
        ax.set_title("M3 · Replica office_0 室内环飞轨迹（俯视）")
        ax.legend(loc="upper right", fontsize=8)
        ax.grid(alpha=0.3)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.out, dpi=150, bbox_inches="tight")
        print(f"plot -> {args.out}")


if __name__ == "__main__":
    main()

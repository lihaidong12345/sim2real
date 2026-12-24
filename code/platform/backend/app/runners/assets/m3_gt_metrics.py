#!/usr/bin/env python3
"""平台 M3 真值指标（票据 21，C17 口径：估计在假 GPS 下会漂移，gz ground truth 才是物理事实）.

基于 v1 code/m3/gt_metrics.py 思路改造（v1 只读）：房间保持 → 场地保持（flight_plan bbox）、
环心距离来自 flight_plan（v1 为脚本常量）。PX4-gz 映射：groundtruth local NED 原点=世界原点，
x=北=世界 y，y=东=世界 x，z_ned=-z_world —— trace（世界系）同框。

用法: python3 m3_gt_metrics.py <file.ulg> --plan <flight_plan.json> [--out metrics_gt.json]
依赖: pyulog（WSL 系统 python3，v1 gen_m3_gt_metrics.sh 同款运行方式）
"""
import argparse
import json
import time

import numpy as np
import pyulog


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg")
    ap.add_argument("--plan", required=True)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    with open(args.plan, "r", encoding="utf-8") as f:
        plan = json.load(f)
    bbox = plan.get("bbox_local_m") or plan.get("bbox") or {}
    lo = bbox.get("min") or [-1e9, -1e9]
    hi = bbox.get("max") or [1e9, 1e9]
    margin = 1.0  # 场地边界外 1m 容差（网格边缘重建残差）
    ring = plan.get("ring_center_enu", [0.0, 0.0])

    u = pyulog.ULog(args.ulg)
    names = {d.name: d for d in u.data_list}
    g = names["vehicle_local_position_groundtruth"]
    # 映射（v1 gt_metrics 实锤）：north=g.x=世界 y，east=g.y=世界 x，world_z=-g.z
    north = g.data["x"]
    east = g.data["y"]
    down = g.data["z"]
    t = g.data["timestamp"] / 1e6
    # 场景系（x=东=世界 x, y=北=世界 y）—— flight_plan 的 ENU 即此系
    sx, sy = east, north

    in_scene = ((lo[0] - margin <= sx) & (sx <= hi[0] + margin) &
                (lo[1] - margin <= sy) & (sy <= hi[1] + margin))
    seg = np.hypot(np.diff(sx), np.diff(sy))
    path_len = float(seg.sum())

    # 在飞口径：高于地面 0.5m（地面 z≈0，spawn 1.2m）
    flying = down < -0.5
    d_ring = np.hypot(sx - ring[0], sy - ring[1])
    landed_pts = down > -0.3

    metrics = {
        "gt_source": str(args.ulg),
        "gt_samples": int(len(t)),
        "gt_span_s": round(float(t[-1] - t[0]), 1) if len(t) else 0.0,
        "frame": "scene ENU（x=东,y=北,地板 z=0；gz ground truth 世界系）",
        "path_length_m": round(path_len, 2),
        "down_range_m": [round(float(down.min()), 2), round(float(down.max()), 2)] if len(t) else [0, 0],
        "xy_extent_scene": [round(float(sx.min()), 2), round(float(sy.min()), 2),
                            round(float(sx.max()), 2), round(float(sy.max()), 2)] if len(t) else [],
        "in_scene_fraction": round(float(in_scene.mean()), 4) if len(t) else None,
        "scene_bbox_m": {"min": lo, "max": hi, "margin_m": margin},
        "flying_fraction": round(float(flying.mean()), 4) if len(t) else None,
        "flying_ring_dist_m": {
            "mean": round(float(d_ring[flying].mean()), 3) if flying.any() else None,
            "max": round(float(d_ring[flying].max()), 3) if flying.any() else None,
            "center": ring,
        },
        "landing": {
            "x_east": round(float(np.median(sx[landed_pts])) if landed_pts.any() else float(sx[-1]), 3),
            "y_north": round(float(np.median(sy[landed_pts])) if landed_pts.any() else float(sy[-1]), 3),
            "down_at_landing": round(float(np.median(down[landed_pts])) if landed_pts.any() else float(down[-1]), 3),
        },
        "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    print(json.dumps(metrics, indent=2, ensure_ascii=False))
    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            f.write(json.dumps(metrics, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

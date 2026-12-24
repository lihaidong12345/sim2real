#!/usr/bin/env python3
"""M3 真值指标：从 ulog groundtruth 计算真实飞行质量（WSL 内运行，pyulog）.

估计(EKF/trace)在室内假 GPS 下会漂移，真值(gz ground truth)才是物理事实。
输出: gt 指标 JSON（路径长、房间保持、着陆点、环心距离统计）。
用法: python3 gt_metrics.py <file.ulg> [--out metrics_gt.json]
"""
import argparse
import json
import math

import numpy as np
import pyulog

HOME_WORLD_Z = 1.0
RING_CENTER_SCENE = (0.1, -1.105)   # 场景 (x_east, y_north)
ROOM = {"x": (-0.88, 2.2), "y": (-2.37, 2.5)}  # mesh 覆盖范围（场景系）


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()

    u = pyulog.ULog(args.ulg)
    names = {d.name: d for d in u.data_list}
    g = names["vehicle_local_position_groundtruth"]
    # PX4-gz 映射: x_ned = y_gz(北), y_ned = x_gz(东), z_ned = -z_gz_world
    north = g.data["x"]
    east = g.data["y"]
    down = g.data["z"]
    t = g.data["timestamp"] / 1e6
    world_z = -down  # gt local 原点 = 世界原点(gz z=0)，NED down 正 → world z = -down

    # 场景系（x=东, y=北）= (east, north)
    sx, sy = east, north
    in_room = ((ROOM["x"][0] <= sx) & (sx <= ROOM["x"][1]) &
               (ROOM["y"][0] <= sy) & (sy <= ROOM["y"][1]))
    #  path length
    seg = np.hypot(np.diff(sx), np.diff(sy))
    path_len = float(seg.sum())

    # 垂直运动（gt local 原点=PX4 上电点，绝对世界高度不可直接换算，报 down 相对值）
    flying = down < -0.3   # 高于原点基准 0.3m 视为在飞
    d_ring = np.hypot(sx - RING_CENTER_SCENE[0], sy - RING_CENTER_SCENE[1])

    # 起飞前/降落后的静止段识别（高度低于基准 0.3m）
    landed_pts = down > -0.3

    metrics = {
        "gt_source": args.ulg,
        "gt_samples": int(len(t)),
        "gt_span_s": round(float(t[-1] - t[0]), 1),
        "path_length_m": round(path_len, 2),
        "down_range_m": [round(float(down.min()), 2), round(float(down.max()), 2)],
        "xy_extent_scene": [round(float(sx.min()), 2), round(float(sy.min()), 2),
                            round(float(sx.max()), 2), round(float(sy.max()), 2)],
        "in_room_fraction": round(float(in_room.mean()), 4),
        "flying_fraction": round(float(flying.mean()), 4),
        "flying_ring_dist_m": {"mean": round(float(d_ring[flying].mean()), 3),
                               "max": round(float(d_ring[flying].max()), 3)},
        "landing": {"x_east": round(float(np.median(sx[landed_pts])) if landed_pts.any() else float(sx[-1]), 3),
                    "y_north": round(float(np.median(sy[landed_pts])) if landed_pts.any() else float(sy[-1]), 3),
                    "down_at_landing": round(float(np.median(down[landed_pts])) if landed_pts.any() else float(down[-1]), 3)},
    }
    print(json.dumps(metrics, indent=2, ensure_ascii=False))
    if args.out:
        open(args.out, "w", encoding="utf-8").write(json.dumps(metrics, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()

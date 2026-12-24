#!/usr/bin/env python3
"""M2b 飞行指标计算器：航程/时长/障碍间隙/绕障验证（票据 12 未决 3、4）。

输入（.scratch/evidence 回拷产物）:
  trace.csv      ros_udp_bridge --trace 产出（t,x,y,z；ENU 世界系，wall time 秒）
  obstacles.csv  make_obstacle_cloud.py 产出（合成障碍点云，ENU 世界系，表面采样 r≈0.6）

指标:
  - 航程 / 任务时长 / 平均速度
  - 障碍间隙: 轨迹到障碍点云的全局最小距离（云为表面采样：到云 0.5m ≈ 距塔轴/导线 ~1.1m）
  - 绕障验证(--leg): 指定穿越段两端点，报告窗口内轨迹对该弦线的最大垂距（弓形深度）
    与窗口内最小障碍间隙——直线穿越应为 ~0 垂距，绕障应 ≥1m 量级

用法:
  python3 metrics.py <trace.csv> --obstacles <obstacles.csv> \
      [--leg 100,-3,15:100,3,15] [--out report.json]
"""
import argparse
import csv
import json
import math

import numpy as np


def load_trace(path):
    pts = []
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            pts.append((float(row["t"]), float(row["x"]), float(row["y"]), float(row["z"])))
    if len(pts) < 2:
        raise SystemExit(f"trace 样本不足: {len(pts)}")
    return pts


def load_obstacles(path):
    data = np.loadtxt(path, delimiter=",", skiprows=1)
    return data[:, :3]


def path_stats(pts):
    arr = np.array([(p[1], p[2], p[3]) for p in pts])
    seg = np.linalg.norm(np.diff(arr, axis=0), axis=1)
    length = float(seg.sum())
    duration = pts[-1][0] - pts[0][0]
    return length, duration


def obstacle_clearance(pts, obs):
    """轨迹逐点到障碍点云的最小距离（暴力+分块，2600x23776 可接受）。"""
    tr = np.array([(p[1], p[2], p[3]) for p in pts])
    best = np.full(len(tr), np.inf)
    for i in range(0, len(obs), 4000):
        chunk = obs[i:i + 4000]
        d = np.sqrt(((tr[:, None, :] - chunk[None, :, :]) ** 2).sum(-1)).min(axis=1)
        best = np.minimum(best, d)
    k = int(best.argmin())
    return float(best.min()), tr[k]


def point_seg_dist(p, a, b):
    """点到三维线段垂距。"""
    ab = b - a
    t = float(np.dot(p - a, ab) / max(float(np.dot(ab, ab)), 1e-9))
    t = min(1.0, max(0.0, t))
    return float(np.linalg.norm(p - (a + t * ab)))


def avoid_check(pts, leg, win=8.0, zwin=3.0):
    """穿越段绕障验证：leg=(p0,p1) 弦线端点；窗口=弦线中段 ±win(垂直向)/±zwin(垂向)。"""
    a = np.array(leg[0], dtype=float)
    b = np.array(leg[1], dtype=float)
    mid = (a + b) / 2
    axis = b - a
    axis_len = float(np.linalg.norm(axis))
    u = axis / axis_len
    v = np.array([-u[1], u[0], 0.0])  # 水平面内法向（绕障偏转方向）
    tr = np.array([(p[1], p[2], p[3]) for p in pts])
    rel = tr - mid
    along = rel @ u
    perp = rel @ v
    dz = np.abs(rel[:, 2])
    # 窗口：弦线轴向 ±2m 余量、法向 ±6m（容纳绕障弓形本身）、垂向 ±zwin——
    # 只圈住穿越邻域，排除进场/爬升段的远点（否则垂距统计被污染）
    m = (np.abs(along) <= axis_len / 2 + 2.0) & (np.abs(perp) <= 6.0) & (dz <= zwin)
    if m.sum() < 5:
        return None
    w = tr[m]
    aw = along[m]
    # 弓形深度 = 窗口内轨迹点到弦线的最大垂距（直线穿越≈0）
    depth = max(point_seg_dist(p, a, b) for p in w)
    # 弦线中点附近的法向偏转峰值（符号=绕行侧向）
    near = np.abs(aw) <= 2.0
    side_peak = 0.0
    if near.sum():
        offsets = (w[near] - mid) @ v
        side_peak = float(offsets[np.argmax(np.abs(offsets))])
    return {
        "window_samples": int(m.sum()),
        "chord_m": [list(a), list(b)],
        "chord_len_m": round(axis_len, 2),
        "bulge_depth_m": round(depth, 2),
        "bulge_side_peak_m": round(side_peak, 2),
        "window_z_range": [round(float(w[:, 2].min()), 1), round(float(w[:, 2].max()), 1)],
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace", help="m2b trace.csv（t,x,y,z）")
    ap.add_argument("--obstacles", default=None, help="obstacles.csv（世界系点云）")
    ap.add_argument("--leg", default=None,
                    help="穿越段端点 'x0,y0,z0:x1,y1,z1'（绕障弓形验证）")
    ap.add_argument("--out", default=None, help="JSON 报告输出路径")
    args = ap.parse_args()

    pts = load_trace(args.trace)
    length, duration = path_stats(pts)

    clearance = None
    if args.obstacles:
        obs = load_obstacles(args.obstacles)
        dmin, at = obstacle_clearance(pts, obs)
        clearance = {"min_dist_to_cloud_m": round(dmin, 2),
                     "at_xyz": [round(float(v), 1) for v in at]}

    leg_report = None
    if args.leg:
        p0, p1 = args.leg.split(":")
        leg_report = avoid_check(pts, (p0.split(","), p1.split(",")))
        if leg_report is None:
            print("[!] 绕障窗口内样本不足（未飞到穿越段？）")

    print(f"=== M2b 飞行指标（trace: {args.trace}）===")
    print(f"任务时长:   {duration:.1f} s   样本 {len(pts)}")
    print(f"航程:       {length:.1f} m   平均速度 {length / max(duration, 0.1):.2f} m/s")
    if clearance:
        print(f"障碍间隙:   全局最小 {clearance['min_dist_to_cloud_m']:.2f} m "
              f"@ (x={clearance['at_xyz'][0]}, y={clearance['at_xyz'][1]}, z={clearance['at_xyz'][2]})"
              "   （云=表面采样，>0.5 即未穿模）")
    if leg_report:
        print(f"绕障验证:   弦长 {leg_report['chord_len_m']} m，"
              f"弓形深度 {leg_report['bulge_depth_m']} m，"
              f"偏转峰值 {leg_report['bulge_side_peak_m']} m，"
              f"窗口 z∈{leg_report['window_z_range']}（样本 {leg_report['window_samples']}）")

    if args.out:
        report = {
            "source": args.trace,
            "time": {"mission_s": round(duration, 1), "samples": len(pts)},
            "path": {"length_m": round(length, 1),
                     "mean_speed_mps": round(length / max(duration, 0.1), 2)},
            "obstacle_clearance": clearance,
            "avoid_case": leg_report,
        }
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=1)
        print(f"JSON 报告: {args.out}")


if __name__ == "__main__":
    main()

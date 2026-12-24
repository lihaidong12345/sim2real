#!/usr/bin/env python3
"""M2a I4: 巡检飞行指标计算器 —— 覆盖度 + 耗时 + 航程。

输入（二选一，按扩展名自动识别）:
  <file.csv>   MAVSDK 轨迹（run_mission.py --trace 产出，经纬度+相对高度）
  <file.ulg>   PX4 ulog（vehicle_local_position + vehicle_status，NED）
目标: code/sim_scene/waypoints/targets_v0.csv（覆盖判定对象）

覆盖度模型 v0（邻近判定）: 目标被覆盖 = 飞行轨迹与目标的三维最小距离 ≤ R。
多档半径（3/5/8m）同时报告；相机视锥/挂点投影模型留待 v1（票据 10 记录）。

用法:
  python3 metrics.py <trace.csv|flight.ulg> --targets <targets.csv> [--out report.json]
"""
import argparse
import csv
import json
import math
import sys

# 场景 GPS 原点（与 powerline_inspection.sdf 的 <spherical_coordinates> 一致）
ORIGIN_LAT, ORIGIN_LON, ORIGIN_ALT = 30.0, 114.0, 50.0
WGS84_A = 6378137.0
WGS84_E2 = 0.00669437999014
D2R = math.pi / 180.0
RADII = [3.0, 5.0, 8.0]
NAV_STATE_AUTO_MISSION = 3  # PX4 navigation_state


def enu_scalers(lat0):
    s = math.sin(lat0 * D2R)
    r1 = WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s * s) ** 1.5
    r2 = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    return r1, r2 * math.cos(lat0 * D2R)


def parse_targets(path):
    targets = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split(",")
            targets.append({"x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
                            "type": p[3], "side": p[4], "note": p[5] if len(p) > 5 else ""})
    return targets


def load_trace_csv(path):
    """返回 mission 阶段样本 [(t,x,y,z)] 与总飞行时长。"""
    r1, r2cos = enu_scalers(ORIGIN_LAT)
    mission, t_first_all, t_last_all = [], None, None
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = float(row["t_s"])
            t_first_all = t if t_first_all is None else t_first_all
            t_last_all = t
            if row["phase"] != "mission":
                continue
            x = (float(row["lon_deg"]) - ORIGIN_LON) * D2R * r2cos
            y = (float(row["lat_deg"]) - ORIGIN_LAT) * D2R * r1
            mission.append((t, x, y, float(row["rel_alt_m"])))
    if not mission:
        raise SystemExit("trace 中没有 mission 阶段样本")
    return mission, (t_last_all - t_first_all)


def _ts_key(fields):
    for k in ("timestamp [us]", "timestamp"):
        if k in fields:
            return k
    raise SystemExit(f"ulog 数据集中找不到时间戳字段: {list(fields)[:6]}...")


def load_ulog(path):
    """ulog → mission 阶段样本（NED→ENU，世界原点=home）与总飞行时长。"""
    from pyulog import ULog
    ulog = ULog(path)
    pos = stat = None
    for d in ulog.data_list:
        if d.name == "vehicle_local_position" and pos is None:
            pos = d.data
        if d.name == "vehicle_status" and stat is None:
            stat = d.data
    if pos is None:
        raise SystemExit("ulog 中无 vehicle_local_position")
    t_us = pos[_ts_key(pos)]
    # NED(x=N,y=E,z=D) → ENU(x=E,y=N,z=up)
    samples_all = [(t / 1e6, y, x, -z) for t, x, y, z in
                   zip(t_us, pos["x"], pos["y"], pos["z"])]
    total_s = samples_all[-1][0] - samples_all[0][0]

    nav = None
    if stat is not None:
        tk = _ts_key(stat)
        nav = list(zip([t / 1e6 for t in stat[tk]], stat["nav_state"]))
    hist = {}
    for _, ns in (nav or []):
        hist[ns] = hist.get(ns, 0) + 1
    print(f"nav_state histogram: {dict(sorted(hist.items()))} (3=AUTO_MISSION)")

    # mission 窗口 = nav_state==3 的首尾（含短暂的 RL/land 前段）
    mission_t = [t for t, ns in (nav or []) if ns == NAV_STATE_AUTO_MISSION]
    if not mission_t:
        raise SystemExit("ulog 中没有 AUTO_MISSION 时段")
    t0, t1 = mission_t[0], mission_t[-1]
    mission = [p for p in samples_all if t0 <= p[0] <= t1]
    return mission, total_s


def coverage_stats(samples, targets):
    per = []
    for tg in targets:
        md = min(math.sqrt((x - tg["x"]) ** 2 + (y - tg["y"]) ** 2 + (z - tg["z"]) ** 2)
                 for _, x, y, z in samples)
        per.append({**tg, "min_dist_m": round(md, 2)})
    by_radius = {r: sum(1 for p in per if p["min_dist_m"] <= r) for r in RADII}
    return per, by_radius


def path_stats(samples):
    length = 0.0
    for a, b in zip(samples, samples[1:]):
        length += math.sqrt((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2 + (b[3] - a[3]) ** 2)
    duration = samples[-1][0] - samples[0][0]
    return length, duration


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("flight", help="trace .csv 或 ulog")
    ap.add_argument("--targets", default=None)
    ap.add_argument("--out", default=None, help="JSON 报告输出路径")
    args = ap.parse_args()
    targets_path = args.targets or "code/sim_scene/waypoints/targets_v0.csv"

    targets = parse_targets(targets_path)
    if args.flight.lower().endswith(".ulg"):
        samples, total_s = load_ulog(args.flight)
        src = "ulog"
    else:
        samples, total_s = load_trace_csv(args.flight)
        src = "trace"

    per, by_radius = coverage_stats(samples, targets)
    length, duration = path_stats(samples)

    # 走廊外异常样本计数（数据质量哨兵）
    anomaly = sum(1 for _, x, y, z in samples
                  if abs(x) > 700 or abs(y) > 100 or not (0 <= z <= 60))

    print(f"=== M2a 飞行指标（输入: {src}, 目标: {targets_path}）===")
    print(f"任务时长:   {duration:.1f} s   （全程记录 {total_s:.1f} s）")
    print(f"航程:       {length:.1f} m   平均速度 {length/max(duration,0.1):.2f} m/s")
    print(f"覆盖度:     " + "   ".join(f"R={r:.0f}m: {by_radius[r]}/{len(targets)}" for r in RADII))
    print(f"异常样本:   {anomaly}")
    print(f"{'目标(x,y,z)':<22}{'type':<7}{'最小距离 m':>10}{'covered@5m':>12}")
    for p in per:
        flag = " ✓" if p["min_dist_m"] <= 5.0 else " ✗"
        print(f"({p['x']:5.0f},{p['y']:3.0f},{p['z']:2.0f}){'':<6}{p['type']:<7}"
              f"{p['min_dist_m']:>10.2f}{flag:>12}")

    if args.out:
        report = {
            "source": {"file": args.flight, "type": src},
            "time": {"mission_s": round(duration, 1), "recorded_s": round(total_s, 1)},
            "path": {"length_m": round(length, 1),
                     "mean_speed_mps": round(length / max(duration, 0.1), 2)},
            "coverage": {
                "targets_total": len(targets),
                "by_radius_m": {str(int(r)): by_radius[r] for r in RADII},
                "per_target": [{k: p[k] for k in ("x", "y", "z", "type", "side", "min_dist_m")}
                               for p in per],
            },
            "anomaly_samples": anomaly,
        }
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump(report, f, ensure_ascii=False, indent=1)
        print(f"JSON 报告: {args.out}")


if __name__ == "__main__":
    main()

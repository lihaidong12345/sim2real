#!/usr/bin/env python3
"""M3 冒烟 ulog 分析：EKF 是否输出 local position、观测源、最终 z（WSL 内运行）.

用法: python3 analyze_ulg_spawn.py <file.ulg>
"""
import sys

import numpy as np
import pyulog

u = pyulog.ULog(sys.argv[1])
names = {d.name: d for d in u.data_list}

want = [n for n in (
    "vehicle_local_position", "vehicle_local_position_setpoint",
    "vehicle_visual_odometry", "vehicle_mocap_odometry", "vehicle_gps_position",
    "vehicle_global_position", "estimator_status_flags", "vehicle_land_detected") if n in names]
print("present:", want)
missing = [n for n in ("vehicle_visual_odometry", "vehicle_mocap_odometry", "vehicle_gps_position")
           if n not in names]
print("missing:", missing)

if "vehicle_local_position" in names:
    d = names["vehicle_local_position"]
    t = d.data["timestamp"] / 1e6
    z = d.data["z"]
    vxy = np.hypot(d.data["vx"], d.data["vy"])
    xyv = d.data["xy_valid"]
    zv = d.data["z_valid"]
    print(f"local_position: n={len(t)} t_span={t[-1]-t[0]:.1f}s")
    print(f"  z: first={z[0]:+.2f} min={z.min():+.2f} max={z.max():+.2f} last={z[-1]:+.2f}")
    print(f"  xy_valid ratio={xyv.mean():.2f} z_valid ratio={zv.mean():.2f} vxy_max={vxy.max():.2f}")
    i = int(np.argmin(z))
    print(f"  z_min at t={t[i]:.1f}s (z 即 NED down，负值=高于 home)")

if "estimator_status_flags" in names:
    f = names["estimator_status_flags"]
    for k in ("cs_tilt_align", "cs_yaw_align", "cs_hgt_fused", "cs_pos_horiz_rel"):
        if k in f.data:
            v = f.data[k]
            print(f"  {k}: ever_true={bool(v.max())} final={bool(v[-1])}")

if "vehicle_gps_position" in names:
    g = names["vehicle_gps_position"]
    n = len(g.data["timestamp"])
    print(f"  gps: n={n} fix={g.data['fix_type'][-1] if n else 'NA'}")

if "vehicle_land_detected" in names:
    l = names["vehicle_land_detected"]
    print(f"  landed: final={int(l.data['landed'][-1])} (1=on ground)")

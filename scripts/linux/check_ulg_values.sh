#!/usr/bin/env bash
# 检查 M3 ulog 传感器数值：NaN/异常值假设 + 机体真实落点（groundtruth z）
set -u
M3_ULG=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
python3 - "$M3_ULG" <<'EOF'
import sys
import numpy as np
import pyulog

u = pyulog.ULog(sys.argv[1])
D = {d.name: d for d in u.data_list}

def stat(name, fields):
    if name not in D:
        print(f"{name}: MISSING")
        return
    d = D[name]
    t = d.data["timestamp"] / 1e6
    print(f"{name}: n={len(t)} span={t[-1]-t[0]:.1f}s")
    for f in fields:
        if f not in d.data:
            continue
        v = d.data[f]
        nan = int(np.isnan(v).sum())
        print(f"  {f:12s} min={np.nanmin(v):+.3f} max={np.nanmax(v):+.3f} "
              f"last={v[-1]:+.3f} NaN={nan}")

stat("sensor_accel", ["x", "y", "z"])
stat("sensor_gyro", ["x", "y", "z"])
stat("sensor_mag", ["x", "y", "z"])
stat("sensor_baro", ["pressure"])
stat("vehicle_local_position_groundtruth", ["x", "y", "z"])
stat("vehicle_attitude_groundtruth", ["q[0]", "q[1]", "q[2]", "q[3]"])
EOF

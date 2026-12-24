#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# 对比 M2b 健康 ulog 与 M3 故障 ulog：哪些 uORB 通道活着/死了
set -u
M2B_ULG="$ROOT/.scratch/evidence/m2b_i5/m2b.ulg"
M3_ULG=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
python3 - "$M2B_ULG" "$M3_ULG" <<'EOF'
import sys
import pyulog

keys = ["sensor_combined", "vehicle_magnetometer", "vehicle_air_data",
        "vehicle_mocap_odometry", "vehicle_visual_odometry", "vehicle_odometry",
        "vehicle_gps_position", "vehicle_attitude", "vehicle_local_position",
        "vehicle_global_position", "estimator_states", "estimator_status_flags"]
sets = {}
for tag, path in (("M2b(健康)", sys.argv[1]), ("M3(故障)", sys.argv[2])):
    u = pyulog.ULog(path)
    names = {d.name: len(d.data["timestamp"]) for d in u.data_list}
    sets[tag] = names
print(f"{'topic':28s} {'M2b':>10s} {'M3':>10s}")
for k in keys:
    a = sets["M2b(健康)"].get(k, "-")
    b = sets["M3(故障)"].get(k, "-")
    print(f"{k:28s} {str(a):>10s} {str(b):>10s}")
EOF

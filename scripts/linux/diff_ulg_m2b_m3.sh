#!/usr/bin/env bash
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
# M2b 健康 ulog vs M3 故障 ulog：数据集集合 diff
set -u
M2B_ULG="$ROOT/.scratch/evidence/m2b_i5/m2b.ulg"
M3_ULG=$(ls -t ~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/*/*.ulg 2>/dev/null | head -1)
python3 - "$M2B_ULG" "$M3_ULG" <<'EOF'
import sys
import pyulog
m2b = {d.name: len(d.data["timestamp"]) for d in pyulog.ULog(sys.argv[1]).data_list}
m3 = {d.name: len(d.data["timestamp"]) for d in pyulog.ULog(sys.argv[2]).data_list}
print("only-in-M2b (missing in M3):")
for k in sorted(set(m2b) - set(m3)):
    print(f"  {k:42s} {m2b[k]}")
print("only-in-M3:")
for k in sorted(set(m3) - set(m2b)):
    print(f"  {k:42s} {m3[k]}")
print("key shared topics (counts):")
for k in ("sensor_combined", "vehicle_magnetometer", "vehicle_air_data", "vehicle_gps_position",
          "vehicle_imu", "ekf2_timestamps", "sensor_accel", "sensor_mag", "sensor_baro",
          "vehicle_attitude_groundtruth", "vehicle_local_position_groundtruth"):
    print(f"  {k:38s} M2b:{m2b.get(k, 0):7d} M3:{m3.get(k, 0):7d}")
EOF

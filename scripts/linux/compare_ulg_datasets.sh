#!/usr/bin/env bash
# 对比两次冒烟 ulog 的数据集清单（定位 odometry 缺失）
set -u
LOGROOT=~/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-09-06
for u in "$@"; do
  echo "=== $u ==="
  python3 - "$LOGROOT/$u.ulg" <<'EOF'
import sys
import pyulog
u = pyulog.ULog(sys.argv[1])
names = [d.name for d in u.data_list]
for k in ("vehicle_local_position", "vehicle_visual_odometry", "vehicle_mocap_odometry",
          "vehicle_global_position", "vehicle_attitude", "sensor_combined",
          "estimator_states", "vehicle_odometry", "vehicle_gps_position"):
    print(f"  {k}: {'Y' if k in names else '-'}")
print("  total datasets:", len(names))
EOF
done

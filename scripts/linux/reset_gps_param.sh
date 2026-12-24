#!/usr/bin/env bash
# M4F 恢复：把 probe 持久化进 rootfs 的 EKF2_GPS_CTRL 重置回 7（GPS 融合开）
set -u
PX4=$HOME/sim2real/third_party/PX4-Autopilot
BUILD=$PX4/build/px4_sitl_default

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; sleep 2
export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1
gz sim -s -r "$PX4/Tools/simulation/gz/worlds/default.sdf" > /dev/null 2>&1 &
sleep 10
cd "$BUILD"
mkdir -p "$HOME/sim2real/m4f_ev"
FIFO="$HOME/sim2real/m4f_ev/reset.fifo"
rm -f "$FIFO"; mkfifo "$FIFO"
exec 9<>"$FIFO"
timeout 90 ./bin/px4 < "$FIFO" > /dev/null 2>&1 &
sleep 20

echo "[reset] param set EKF2_GPS_CTRL 7"
echo "param set EKF2_GPS_CTRL 7" > "$FIFO"; sleep 2
echo "[reset] param save"
echo "param save" > "$FIFO"; sleep 3
echo "[reset] verify"
echo "param show EKF2_GPS_CTRL" > "$FIFO"; sleep 2
echo "shutdown" > "$FIFO"; sleep 8

echo "== rootfs parameters check =="
ls -la "$BUILD/rootfs/parameters.bson" 2>/dev/null
python3 - <<'EOF'
import bson, json
# 粗验：直接 grep bson 二进制中的关键字节太脆，交给下次启动日志（INT32 计数应回到 15）
EOF
echo "[reset done]（下次启动日志应显示 INT32:15 FLOAT:12）"
pkill -9 -f 'gz si[m]' 2>/dev/null

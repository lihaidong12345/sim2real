#!/usr/bin/env bash
# M2a I3: 基线航线 MAVSDK 下发实飞验证（WSL 内运行）
# 用法: MSYS_NO_PATHCONV=1 wsl -d Ubuntu-24.04 -u dev -- bash <repo-wsl>/scripts/linux/check_m2a_mission.sh
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$ROOT/code/sim_scene
M2A=$ROOT/code/m2a
EV=$ROOT/.scratch/evidence
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EV" "$M2A/waypoints"

# 预清理：任何残留的 px4/gz/mavsdk（脚本文件不含这些模式，pkill -f 不会自杀）
pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz sim' 2>/dev/null; pkill -9 -f mavsdk_server 2>/dev/null
sleep 1

export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=powerline_inspection
export PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1
export HEADLESS=1
export GZ_VERBOSE=1

# 1) 航线文件：参数1 指定 .waypoints（如 optimized_v0），缺省重新生成基线
if [ -n "${1:-}" ]; then
  WP_FILE=$1; TAG=$(basename "$WP_FILE" .waypoints)
else
  WP_FILE=$M2A/waypoints/baseline_v0.waypoints; TAG=baseline_v0
  python3 "$M2A/make_baseline_waypoints.py" "$SCENE/waypoints/targets_v0.csv" "$WP_FILE" || exit 1
fi
echo "[i] flying $WP_FILE (tag=$TAG)"

# 2) 世界服务器
gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EV/m2a_mission_gz.log" 2>&1 &
GZPID=$!
sleep 12

# 3) PX4 SITL（挂接世界，超时覆盖整个飞行）
cd "$BUILD"
timeout 720 ./bin/px4 > "$EV/m2a_mission_px4.log" 2>&1 < /dev/null &
PXPID=$!
sleep 25
kill -0 $PXPID 2>/dev/null && echo "[ok] px4 alive" || { echo "[!!] px4 DEAD"; kill $GZPID; exit 1; }

# 4) 实飞（含轨迹 CSV）
timeout 600 python3 "$M2A/run_mission.py" "$WP_FILE" --trace "$EV/m2a_flight_${TAG}_trace.csv" 2>&1 | tee "$EV/m2a_flight_${TAG}_run.log"
RC=${PIPESTATUS[0]}

# 5) ulog 回流（px4 完全退出落盘后取最新；px4 可能无视 TERM，分级清理）
kill $PXPID 2>/dev/null
pkill -TERM -f 'bin/px4' 2>/dev/null
for i in 1 2 3 4 5; do pgrep -x px4 >/dev/null || break; sleep 1; done
pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f mavsdk_server 2>/dev/null
sleep 2
ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [ -n "$ULOG" ]; then
  cp "$ULOG" "$EV/m2a_flight_${TAG}.ulg"
  echo "[ok] ulog: $ULOG -> $EV/m2a_flight_${TAG}.ulg ($(stat -c%s "$EV/m2a_flight_${TAG}.ulg") bytes)"
else
  echo "[!!] no ulog found"
fi

kill $GZPID 2>/dev/null; pkill -9 -f 'gz sim' 2>/dev/null
echo "=== mission run tail ==="
tail -6 "$EV/m2a_flight_${TAG}_run.log"
echo "RC=$RC"

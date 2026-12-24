#!/usr/bin/env bash
# M2a I2: PX4 SITL x500 挂接自定义电力巡检世界 + MAVSDK 健康验证（WSL 内运行）
# 用法: MSYS_NO_PATHCONV=1 wsl -d Ubuntu-24.04 -u dev -- bash <repo-wsl>/scripts/linux/check_m2a_sitl.sh
# 原理: 先自启世界服务器（rcS 会探测已运行世界并挂接），px4 从 build 目录直启（make 会抢 stdin 进 pxh）
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$ROOT/code/sim_scene
EV=$ROOT/.scratch/evidence
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EV"

pkill -f powerline_inspection 2>/dev/null; sleep 1

# --- 环境：先放我们的模型路径，再 source PX4 的 gz_env（追加式） ---
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=powerline_inspection
export PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1
export HEADLESS=1
export GZ_VERBOSE=1

# --- 1) 世界服务器 ---
gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EV/m2a_sitl_gz.log" 2>&1 &
GZPID=$!
sleep 12

# --- 2) PX4 SITL（探测到已运行世界 → 挂接 + spawn x500） ---
cd "$BUILD"
timeout 180 ./bin/px4 > "$EV/m2a_sitl_px4.log" 2>&1 < /dev/null &
PXPID=$!
sleep 25
if ! kill -0 $PXPID 2>/dev/null; then
  echo "[i] px4 exited early (stdin EOF?), retry with open pipe"
  sleep 300 | timeout 180 ./bin/px4 > "$EV/m2a_sitl_px4.log" 2>&1 &
  PXPID=$!
  sleep 25
fi
kill -0 $PXPID 2>/dev/null && echo "[ok] px4 alive" || echo "[!!] px4 DEAD"

# --- 3) MAVSDK 健康（复用 M0 脚本，udp 14540） ---
timeout 90 python3 "$ROOT/scripts/linux/check_sitl_mavsdk.py" 2>&1 | tee "$EV/m2a_sitl_mavsdk.log"

# --- 收尾 ---
kill $PXPID 2>/dev/null; sleep 1
kill $GZPID 2>/dev/null; pkill -f "gz sim" 2>/dev/null

echo "=== px4 log key lines ==="
grep -aE "Starting gazebo|already running|Spawning|gz_bridge. world|Ready for takeoff|ERROR" "$EV/m2a_sitl_px4.log" | head -12

#!/usr/bin/env bash
# A/B 测试：不带 PX4_GZ_MODEL_POSE 的地面出生——odometry 是否流动（对照 M3 pose 路径 EKF 卡死）
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$HOME/sim2real/sim_scene
EVW=$HOME/sim2real/m3_ev/ab_nopose
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

set +u
source /opt/ros/jazzy/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=m3_office0 PX4_GZ_WORLDS=$SCENE/worlds
# 关键：不设 PX4_GZ_MODEL_POSE —— 走默认 spawn 路径（与 M2b 完全一致）
unset PX4_GZ_MODEL_POSE
export GZ_IP=127.0.0.1 HEADLESS=1
export LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
GZPID=$!
sleep 12
cd "$BUILD"
sleep 40 | timeout 40 ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 15

echo "--- gz 话题里的 odometry ---"
timeout 10 gz topic -l 2>/dev/null | grep -iE "odom|pose" | head -10

sleep 25
kill_all

U=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
echo "ULG=$U"
python3 "$ROOT/code/m3/analyze_ulg_spawn.py" "$U" 2>&1 | head -12
echo "--- px4 spawn 行 ---"
grep -iE "gazebo|gz_bridge" "$EVW/px4.log" | head -8

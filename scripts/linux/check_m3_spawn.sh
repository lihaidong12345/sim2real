#!/usr/bin/env bash
# M3-I2 冒烟 1：m3_office0 世界 + PX4 空中出生（PX4_GZ_MODEL_POSE）+ 下落着地探针
# 验证：世界加载 ✓(check_m3_world.sh) / 出生位姿生效 / 场景碰撞地板有效 / z_home 实测
# 用法: M3_EV_NAME=m3_spawn_smoke bash check_m3_spawn.sh [采样秒数]
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
M3=$ROOT/code/m3
SCENE=$HOME/sim2real/sim_scene
EV=$ROOT/.scratch/evidence/${M3_EV_NAME:-m3_spawn_smoke}
EVW=$HOME/sim2real/m3_ev/run_$(date +%H%M%S)
BUILD=$PX4/build/px4_sitl_default
PROBE_DUR=${1:-30}
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f probe_m3_hol[d] 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

# ===== 环境（机型与出生位姿都在 px4 启动前定死——C14 教训）=====
set +u
source /opt/ros/jazzy/setup.bash
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}  # gz_env.sh 在 set -u 下要求已定义
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=m3_office0 PX4_GZ_WORLDS=$SCENE/worlds
# 空中出生：环心 (0.1,-1.105) 上方 1.0m（process_report.json 飞行带净空 1.0m）
export PX4_GZ_MODEL_POSE="0.1,-1.105,1.0"
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1

# ===== 仿真 =====
gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
sleep $((PROBE_DUR + 60)) | timeout $((PROBE_DUR + 60)) ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 8

# ===== MAVSDK 探针（出生 z / 下落 / 着地 settle）=====
python3 "$M3/probe_m3_hold.py" "$PROBE_DUR" > "$EVW/probe.log" 2>&1
PROBE_RC=$?
echo "probe rc=$PROBE_RC"
cat "$EVW/probe.log"

kill_all
echo "--- gz.log 关键行 ---"
grep -iE "error|fail|spawn|pose" "$EVW/gz.log" | head -10
echo "--- px4.log 关键行 ---"
grep -iE "Gazebo model pose|Spawning|Ready|ERROR" "$EVW/px4.log" | head -10

mkdir -p "$EV"
cp -f "$EVW"/* "$EV"/ 2>/dev/null
echo "CHECK_M3_SPAWN_DONE — 证据: $EV"

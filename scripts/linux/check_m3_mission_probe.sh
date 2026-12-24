#!/usr/bin/env bash
# M3 任务协议探针载体：gz + px4 起来后跑 probe_m3_mission.py
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
M3=$ROOT/code/m3
SCENE=$HOME/sim2real/sim_scene
EVW=$HOME/sim2real/m3_ev/mission_probe
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f probe_m3_missio[n] 2>/dev/null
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
export PX4_GZ_MODEL_POSE="0.1,-1.105,1.0"
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
sleep 120 | timeout 120 ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 10

timeout 90 python3 "$M3/probe_m3_mission.py" 2>&1 | tee "$EVW/probe.log"

kill_all
echo PROBE_CARRIER_DONE

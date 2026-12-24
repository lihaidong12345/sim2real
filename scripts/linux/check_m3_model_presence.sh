#!/usr/bin/env bash
# 确认场景模型是否在世界里：pose/info 含静态模型（一次抓取，grep replica）
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$HOME/sim2real/sim_scene
EVW=$HOME/sim2real/m3_ev/pose_info
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EVW"

kill_all() {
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
export GZ_IP=127.0.0.1

gz sim -s -r -v 3 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
GZPID=$!
sleep 20

timeout 30 gz topic -e -t /world/m3_office0/pose/info -n 1 > "$EVW/pose_info.txt" 2>&1
echo "pose_info bytes: $(wc -c < "$EVW/pose_info.txt")"
echo "--- 模型名清单 ---"
grep -A0 'name:' "$EVW/pose_info.txt" | sort | uniq -c | sort -rn | head -10
echo "--- gz.log 中 replica/mesh/assimp 相关（v3 冗长）---"
grep -iE "replica|mesh|assimp|collision" "$EVW/gz.log" | head -15

kill $GZPID 2>/dev/null; sleep 2; kill -9 $GZPID 2>/dev/null; kill -9 -- -$GZPID 2>/dev/null
echo done

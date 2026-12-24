#!/usr/bin/env bash
# 球体投放实验：出生点正上方投一个 0.2m 球，观察它是否停在场景地板上
# 同时抓 dynamic_pose/info——正明确认 x500 与场景模型的实况位姿
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$HOME/sim2real/sim_scene
EVW=$HOME/sim2real/m3_ev/sphere_test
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
export GZ_IP=127.0.0.1

# 纯 gz（无 px4）——最小变量
gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
GZPID=$!
sleep 15

echo "--- 场景服务是否就绪 ---"
timeout 10 gz service -s /world/m3_office0/control --reqtype gz.msgs.WorldControl --reptype gz.msgs.Boolean --timeout 2000 --req 'pause: false' 2>&1 | head -2

echo "--- 投放球体 (0.1,-1.105,2.0) ---"
timeout 10 gz service -s /world/m3_office0/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 3000 --req 'name: "test_sphere", allow_renaming: true, pose: {position: {x: 0.1, y: -1.105, z: 2.0}}, sdf: "<?xml version=\"1.0\"?><sdf version=\"1.10\"><model name=\"test_sphere\"><link name=\"l\"><collision name=\"c\"><geometry><sphere><radius>0.2</radius></sphere></geometry></collision><visual name=\"v\"><geometry><sphere><radius>0.2</radius></sphere></geometry></visual></link></model></sdf>"' 2>&1 | head -3

sleep 8
echo "--- 动态模型位姿 ---"
timeout 15 gz topic -e -t /world/m3_office0/dynamic_pose/info -n 1 > "$EVW/poses.txt" 2>&1
head -80 "$EVW/poses.txt"

kill $GZPID 2>/dev/null; sleep 2; kill -9 $GZPID 2>/dev/null; kill -9 -- -$GZPID 2>/dev/null
echo done

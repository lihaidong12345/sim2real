#!/usr/bin/env bash
# 活体诊断：地图融合链路三查——订阅关系 / 消息流 / 地图内容
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
M2B=$ROOT/code/m2b
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
SCENE=$HOME/sim2real/sim_scene
BUILD=$PX4/build/px4_sitl_default
EVW=$HOME/sim2real/m2b_bisect/diag_$(date +%H%M%S)
mkdir -p "$EVW"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null
pkill -9 -f ros_udp_bridge.p[y] 2>/dev/null; pkill -9 -f obstacle_pu[b] 2>/dev/null
pkill -9 -f ego_planner_nod[e] 2>/dev/null; sleep 1

set +u
source /opt/ros/jazzy/setup.bash; source "$PX4_WS/setup.bash"; source "$EGO_WS/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1 PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
sleep 120 | timeout 150 ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 3
python3 "$M2B/ros_udp_bridge.py" > "$EVW/bridge.log" 2>&1 &
sleep 5
python3 "$M2B/make_obstacle_cloud.py" "$EVW/obstacles.csv" >/dev/null
python3 "$M2B/obstacle_pub.py" "$EVW/obstacles.csv" --rate 1.0 > "$EVW/obspub.log" 2>&1 &
ros2 run ego_planner ego_planner_node --ros-args \
  -r __node:=m2b_ego_planner \
  -r odom_world:=/m2b/odom -r grid_map/odom:=/m2b/odom \
  -r grid_map/depth:=/m2b/depth -r grid_map/cloud:=/m2b/cloud \
  -r /vins_estimator/extrinsic:=/m2b/extrinsic \
  -r planning/bspline:=/m2b/bspline \
  --params-file "${M2B_PARAMS:-$M2B/ego_planner_params.yaml}" \
  --params-file /dev/null > "$EVW/planner.log" 2>&1 &
sleep 15

echo "=== 1) /m2b/cloud 订阅关系 ==="
ros2 topic info /m2b/cloud --verbose --no-daemon 2>&1 | head -20
echo "=== 2) 消息流（5s 计数）==="
timeout 5 ros2 topic echo /m2b/cloud --no-daemon --field width 2>/dev/null | grep -c "width" || true
echo "=== 3) 地图可视化话题内容 ==="
timeout 12 ros2 topic echo --once /grid_map/occupancy_inflate --no-daemon --field width 2>&1 | head -3
timeout 12 ros2 topic echo --once /grid_map/occupancy_inflate --no-daemon 2>/dev/null | grep -c "x:" || true

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null
pkill -9 -f ros_udp_bridge.p[y] 2>/dev/null; pkill -9 -f obstacle_pu[b] 2>/dev/null
pkill -9 -f ego_planner_nod[e] 2>/dev/null
echo "DIAG_DONE $EVW"

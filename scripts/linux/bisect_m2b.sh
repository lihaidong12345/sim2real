#!/usr/bin/env bash
# C14 bisect harness：gz+px4+选择性组件共存，gz 服务端进程级内存取证。
# 一次只加一个变量（票据 12 纪律）；环境与 run_m2b.sh 一致（RMW/URI/GZ_IP/LIBGL/机型），
# 唯一自变量 = STAGE 组件集合。
# 忠实性说明：泄漏实飞（m2b_loop）因 run_m2b.sh 的导出时序，实际机型是 gz_x500_depth
# （gz.log 有 Ogre2Camera 告警），故此处固定 PX4_SIM_MODEL=gz_x500_depth。
# 用法: bash bisect_m2b.sh <STAGE> [秒数]
#   STAGE ∈ pure|trivial|mavsdk|bridge|obspub|planner|trajserver|full
# 证据落 ext4: ~/sim2real/m2b_bisect/<STAGE>_<HHMMSS>/，session 结束统一回拷。
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
M2B=$ROOT/code/m2b
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
SCENE=$HOME/sim2real/sim_scene
BUILD=$PX4/build/px4_sitl_default
EVW=$HOME/sim2real/m2b_bisect

STAGE=${1:?usage: bisect_m2b.sh <pure|trivial|mavsdk|bridge|obspub|planner|trajserver|full> [秒数]}
DUR=${2:-100}
RUN=$EVW/${STAGE}_$(date +%H%M%S)
mkdir -p "$RUN"
echo "[i] STAGE=$STAGE DUR=${DUR}s -> $RUN"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f trivial_ros.p[y] 2>/dev/null
  pkill -9 -f mavsdk_io.p[y] 2>/dev/null
  pkill -9 -f ros_udp_bridge.p[y] 2>/dev/null
  pkill -9 -f obstacle_pu[b] 2>/dev/null
  pkill -9 -f ego_planner_nod[e] 2>/dev/null
  pkill -9 -f m2b_traj_serve[r] 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

# ===== 环境与 run_m2b.sh 逐字一致 =====
set +u
source /opt/ros/jazzy/setup.bash
source "$PX4_WS/setup.bash"
source "$EGO_WS/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
# 机型可切换（2×2 矩阵: 相机×DDS）。默认 gz_x500_depth 忠实于历史泄漏运行。
MODEL=${M2B_BISECT_MODEL:-gz_x500_depth}
export PX4_SIM_MODEL=$MODEL PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1 PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1

# ===== 基座：gz + px4（与泄漏运行同款启动方式）=====
gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$RUN/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
timeout $((DUR + 240)) ./bin/px4 > "$RUN/px4.log" 2>&1 < /dev/null &
sleep 3

# ===== 自变量：按 STAGE 加组件 =====
WP_SRC=$ROOT/.scratch/evidence/m2a_loop/iter3.waypoints
if [ "$STAGE" = obspub ] || [ "$STAGE" = full ]; then
  python3 "$M2B/make_obstacle_cloud.py" "$RUN/obstacles.csv" || exit 4
fi
if [ "$STAGE" = planner ] || [ "$STAGE" = trajserver ] || [ "$STAGE" = full ]; then
  python3 "$M2B/make_wp_params.py" "$WP_SRC" "$RUN/wp_params.yaml" || exit 5
fi
case $STAGE in
  trivial)
    python3 "$M2B/trivial_ros.py" > "$RUN/trivial.log" 2>&1 &
    echo "[i] +trivial_ros（1 个 rclpy 参与者，零话题零数据）" ;;
  mavsdk)
    python3 "$M2B/mavsdk_io.py" > "$RUN/mavsdk.log" 2>&1 &
    echo "[i] +mavsdk_io（0 个 DDS 参与者，纯 asyncio/UDP 对照）" ;;
  bridge)
    python3 "$M2B/ros_udp_bridge.py" > "$RUN/bridge.log" 2>&1 &
    echo "[i] +ros_udp_bridge（1 个 rclpy 参与者，无 UDP 输入=零数据流）" ;;
  obspub)
    python3 "$M2B/obstacle_pub.py" "$RUN/obstacles.csv" --rate 1.0 > "$RUN/obspub.log" 2>&1 &
    echo "[i] +obstacle_pub（1 个 rclpy 参与者，~2MB/s 真实点云数据）" ;;
esac
if [ "$STAGE" = planner ] || [ "$STAGE" = full ]; then
  ros2 run ego_planner ego_planner_node --ros-args \
    -r __node:=m2b_ego_planner \
    -r odom_world:=/m2b/odom -r grid_map/odom:=/m2b/odom \
    -r grid_map/depth:=/m2b/depth -r grid_map/cloud:=/m2b/cloud \
    -r /vins_estimator/extrinsic:=/m2b/extrinsic \
    -r planning/bspline:=/m2b/bspline \
    --params-file "$M2B/ego_planner_params.yaml" \
    --params-file "$RUN/wp_params.yaml" > "$RUN/planner.log" 2>&1 &
  echo "[i] +ego_planner_node（C++ 参与者，无 odom=只订阅不规划）"
fi
if [ "$STAGE" = trajserver ] || [ "$STAGE" = full ]; then
  ros2 run ego_planner traj_server --ros-args \
    -r __node:=m2b_traj_server -r planning/bspline:=/m2b/bspline -r position_cmd:=/m2b/pos_cmd \
    -p traj_server/time_forward:=1.0 > "$RUN/trajserver.log" 2>&1 &
  echo "[i] +traj_server（C++ 参与者）"
fi
if [ "$STAGE" = bridge ] || [ "$STAGE" = full ]; then
  # bridge：仅 ros_udp_bridge（无 mavsdk_io → 无数据流）；full：成对补齐
  if [ "$STAGE" = full ]; then
    python3 "$M2B/mavsdk_io.py" > "$RUN/mavsdk.log" 2>&1 &
    echo "[i] +mavsdk_io（full）"
  fi
  python3 "$M2B/ros_udp_bridge.py" > "$RUN/bridge.log" 2>&1 &
  echo "[i] +ros_udp_bridge"
fi
if [ "$STAGE" = full ]; then
  python3 "$M2B/obstacle_pub.py" "$RUN/obstacles.csv" --rate 1.0 > "$RUN/obspub.log" 2>&1 &
  echo "[i] +obstacle_pub（full）"
fi
sleep 5

# ===== 取证采样（gz 服务端 = ruby 进程）=====
( for i in $(seq 1 $((DUR / 2))); do
    ts=$(date +%H:%M:%S)
    for p in $(pgrep -x ruby 2>/dev/null); do
      rss=$(awk '/VmRSS/{print $2}' "/proc/$p/status" 2>/dev/null)
      thr=$(awk '/^Threads/{print $2}' "/proc/$p/status" 2>/dev/null)
      fds=$(ls "/proc/$p/fd" 2>/dev/null | wc -l)
      echo "$ts,pid=$p,rss_kb=${rss:-NA},threads=${thr:-NA},fds=$fds" >> "$RUN/forensics.csv"
      if [ $((i % 5)) = 1 ]; then
        anon=$(grep -h '^Anonymous' "/proc/$p/smaps_rollup" 2>/dev/null | awk '{print $2}')
        echo "$ts,pid=$p,anon_kb=$anon" >> "$RUN/smaps.csv"
      fi
    done
    free -m | awk -v t="$ts" 'NR==2{print t" avail_mb="$7}' >> "$RUN/avail.log"
    sleep 2
  done ) &
SAMPLER=$!

# ===== t+20s 一次性快照：UDP socket 表 / ROS 节点表 / fd 类型 =====
(
  sleep 20
  ss -uapn > "$RUN/udp_sockets.txt" 2>&1
  ss -tlnp >> "$RUN/udp_sockets.txt" 2>&1
  RP=$(pgrep -x ruby | head -1)
  if [ -n "$RP" ]; then
    ls -l "/proc/$RP/fd" 2>/dev/null | awk '{print $NF}' | \
      sed 's/[0-9]\+/N/g' | sort | uniq -c | sort -rn | head -15 > "$RUN/fd_kinds.txt"
  fi
  if [ "$STAGE" != pure ]; then
    ros2 node list --no-daemon > "$RUN/ros_nodes.txt" 2>&1
  fi
  ps -eo pid,rss,comm --sort=-rss | head -8 > "$RUN/ps_top.txt"
) &
SNAP=$!

sleep "$DUR"
kill "$SAMPLER" "$SNAP" 2>/dev/null
kill_all
ps -eo pid,rss,comm --sort=-rss | head -8 > "$RUN/ps_top_end.txt"
echo "STAGE_DONE $STAGE evidence=$RUN"

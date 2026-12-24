#!/usr/bin/env bash
# M2b I5: 避障强化一键闭环（WSL 内运行）
# 链路: gz(powerline_inspection) + PX4(gz_x500_depth) + MAVSDK 桥 + ego-planner(flight_type=2)
# 架构纪律（票据 12 实测教训）：
#   1) 场景 + 全部运行日志走 WSL ext4（/mnt/c 9P 停摆会冻结所有写 NTFS 的进程）
#   2) 结束时才把证据拷回 /mnt/c 的 .scratch/evidence/
#   3) 勿调 `gz topic` CLI（ruby 实现，实测内存膨胀至 GB 级）
# 用法: M2B_NO_DEPTH=1 bash run_m2b.sh [waypoints] [运行时长s]
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"  # 仓库根（脚本位置上溯两级；SIM2REAL_ROOT 可覆盖）
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
M2B=$ROOT/code/m2b
SCENE=$HOME/sim2real/sim_scene
EV=$ROOT/.scratch/evidence/${M2B_EV_NAME:-m2b_loop}  # 最终证据（NTFS，结束后拷入；用例间勿混写覆盖）
EVW=$HOME/sim2real/m2b_ev/run_$(date +%H%M%S)  # 运行期工作目录（ext4，按次隔离防混写）
BUILD=$PX4/build/px4_sitl_default
DUR=${2:-240}
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f MicroXRCEAgen[t] 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f mavsdk_io.p[y] 2>/dev/null
  pkill -9 -f ros_udp_bridge.p[y] 2>/dev/null
  pkill -9 -f parameter_bridg[e] 2>/dev/null
  pkill -9 -f obstacle_pu[b] 2>/dev/null
  pkill -9 -f ego_planner_nod[e] 2>/dev/null
  pkill -9 -f m2b_traj_serve[r] 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

WP=${1:-$ROOT/.scratch/evidence/m2a_loop/iter3.waypoints}
# M2B_WP_RAW=1：跳过航段密化（长航段穿障用例，见 make_wp_params.py --raw）
RAW_FLAG=${M2B_WP_RAW:+--raw}
python3 "$M2B/make_wp_params.py" "$WP" "$EVW/wp_params.yaml" $RAW_FLAG || exit 1

# ===== 环境（沿用 M2a 启动机制：自启 gz 世界 + PX4 直启挂接）=====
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
# C14 根因（2026-09-06 2×2 矩阵实测）：泄漏 = 深度相机软件渲染 ~135MB/s（gz 服务端匿名堆），
# 与 ROS/DDS 无关（无相机+全 DDS 栈 100s 恒定 278MB）。机型选择必须在 px4 启动前完成——
# 旧版在启动后才改 PX4_SIM_MODEL 属死代码，导致 Plan B 实际一直带相机跑（泄漏被假象归因 ROS）。
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  export PX4_SIM_MODEL=gz_x500
else
  export PX4_SIM_MODEL=gz_x500_depth
fi
export PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
# WSLg GPU(d3d12) 渲染深度相机疑似触发 VM 硬崩（C1 同族）→ gz 走软件渲染
export LIBGL_ALWAYS_SOFTWARE=1

# ===== 仿真 =====
gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
# stdin 挂常开空管道：/dev/null 会触发 pxh 提示符 EOF 死循环刷屏（~4MB/s 磁盘垃圾）
sleep $((DUR + 120)) | timeout $((DUR + 120)) ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 3

# Plan B（M2B_NO_DEPTH=1）：无相机机型（上方已提前选定）+ 合成障碍点云全局先验，
# **不桥 /clock**（wall time）——无跨话题时间同步约束（无深度图同步），wall time 全链一致。
# 注：机型选择已提前到 px4 启动前（C14 根因修复，2026-09-06）。
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  python3 "$M2B/make_obstacle_cloud.py" "$EVW/obstacles.csv" || exit 4
else
  ros2 run ros_gz_bridge parameter_bridge \
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
    "/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image" \
    --ros-args -r "/depth_camera:=/m2b/depth" > "$EVW/bridge.log" 2>&1 &
fi
sleep 3

# ===== ROS 链路 =====
cd "$M2B"
# trace 落 ext4：/mnt/c 9P 阻塞会冻结 asyncio 事件循环
TRACE_LIVE=$HOME/sim2real/m2b_trace_live.csv
# 桥接拆双进程（票据 12：rclpy 与 mavsdk 同进程互锁）：UDP 127.0.0.1 交接
python3 mavsdk_io.py > "$EVW/odom.log" 2>&1 &
PYTHONUNBUFFERED=1 python3 ros_udp_bridge.py --trace "$TRACE_LIVE" > "$EVW/rosbridge.log" 2>&1 &

READY=0
for i in $(seq 1 60); do
  if ros2 topic list --no-daemon 2>/dev/null | grep -q m2b/odom; then READY=1; break; fi
  sleep 2
done
[ "$READY" = "1" ] || { echo "[!] 120s 内未见 /m2b/odom"; kill_all; exit 3; }
echo "[i] /m2b/odom 就绪"

ros2 run ego_planner ego_planner_node --ros-args \
  -r __node:=m2b_ego_planner \
  -r odom_world:=/m2b/odom -r grid_map/odom:=/m2b/odom \
  -r grid_map/depth:=/m2b/depth -r grid_map/cloud:=/m2b/cloud \
  -r /vins_estimator/extrinsic:=/m2b/extrinsic \
  -r planning/bspline:=/m2b/bspline \
  --params-file "${M2B_PARAMS:-$M2B/ego_planner_params.yaml}" \
  --params-file "$EVW/wp_params.yaml" > "$EVW/planner.log" 2>&1 &
ros2 run ego_planner traj_server --ros-args \
  -r __node:=m2b_traj_server -r planning/bspline:=/m2b/bspline -r position_cmd:=/m2b/pos_cmd \
  -p traj_server/time_forward:=1.0 > "$EVW/trajserver.log" 2>&1 &
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  python3 obstacle_pub.py "$EVW/obstacles.csv" --rate 1.0 > "$EVW/obspub.log" 2>&1 &
fi

echo "[i] 闭环运行 ${DUR}s ..."
# 内存监视（5s 采样，留证据）：曾用于定位 gz ruby 包装器内存膨胀与 OOM
( for i in $(seq 1 $((DUR / 5 + 20))); do
    free -m | awk 'NR==2{printf "%s avail=%sMB | ", strftime("%H:%M:%S"), $7}' \
      >> "$EVW/mem.log" 2>/dev/null
    ps -eo rss,comm --sort=-rss | head -3 | tr -s ' ' \
      >> "$EVW/mem.log" 2>/dev/null
    sleep 5
  done ) &
sleep "$DUR"
kill_all
[ -f "$TRACE_LIVE" ] && cp "$TRACE_LIVE" "$EVW/trace.csv"
ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [ -n "$ULOG" ]; then cp "$ULOG" "$EVW/m2b.ulg"; echo "[ok] ulog -> m2b.ulg"; fi

# ===== 证据回拷（此刻起才碰 /mnt/c）=====
mkdir -p "$EV"
cp -f "$EVW"/* "$EV"/ 2>/dev/null
echo "RUN_M2B_DONE — 证据: $EV"

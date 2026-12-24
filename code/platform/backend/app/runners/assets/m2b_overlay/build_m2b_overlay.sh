#!/usr/bin/env bash
# 票42：M2b 平台 overlay 补丁包部署 + 构建（WSL 内执行，一次性；补丁改动后重跑）
#
# 内容：ego_planner 包平行副本（源 third_party/ego-planner-swarm/plan_manage），
# 补丁 = FSM 航点推进/循环重启判定改用真实 odom 位置（见 src/ego_planner/src/ego_replan_fsm.cpp
# 头部「平台补丁」注）。overlay 同名包遮蔽 underlay，v1/third_party 零改动。
#
# 用法（WSL，在仓库根目录执行）: bash code/platform/backend/app/runners/assets/m2b_overlay/build_m2b_overlay.sh
# 产物: ~/sim2real/platform_ws/install/（m2b_route_flight.sh 运行时 source，硬依赖）
set -eu

HERE=$(cd "$(dirname "$0")" && pwd)
WS=~/sim2real/platform_ws

mkdir -p "$WS/src"
rm -rf "$WS/src/ego_planner"
cp -r "$HERE/src/ego_planner" "$WS/src/ego_planner"

# ROS setup.bash 与 set -u 不兼容（run_m2b.sh 同款处理）
set +u
source /opt/ros/jazzy/setup.bash
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
source "$EGO_WS/setup.bash"
set -u

cd "$WS"
colcon build --packages-select ego_planner --cmake-args -DCMAKE_BUILD_TYPE=Release

# 遮蔽自检：overlay source 后 ego_planner 应解析到 platform_ws（colcon 环境与 set -u 不兼容）
set +u
source "$WS/install/setup.bash"
set -u
FOUND=$(ros2 pkg prefix ego_planner)
case "$FOUND" in
  *platform_ws*) echo "[ok] overlay 遮蔽生效: $FOUND" ;;
  *) echo "[!] 遮蔽未生效，ego_planner 仍解析到: $FOUND"; exit 2 ;;
esac

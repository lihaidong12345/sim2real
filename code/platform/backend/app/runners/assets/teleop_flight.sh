#!/usr/bin/env bash
# 票94 遥操作裸 SITL 链：gz + px4 + mavsdk_io(--manual-port)——无规划器/无深度相机/无 ROS 桥。
# 模板=m2b_route_flight.sh（票42/43）；差异：场景部署段同款但**不产规划点云**（无规划器），
# 链路只三进程，px4 不限时（会话生命期=本进程），TERM/INT trap kill_all（三层终止的第 1.5 层，
# WslProcess PGID TERM 触发）；SITL 参数钉扎：COM_OF_LOSS_T=1s→COM_OBL_RC_ACT=0(Position)
# =桥接挂死的第二道网（81 §2.1，PX4 源码默认同值，显式钉扎防漂移）。
# 用法（由 app/services/drone_session.py 派生，env 必填）:
#   M2B_SCENE=<场景名> M2B_SCENE_SRC=<WSL 资产路径> M2B_SPAWN=x,y,z \
#   M2B_FENCE=<n_min,n_max,e_min,e_max>(spawn 相对矩形,票91/97 作业域;单值=旧方形半宽) \
#   M2B_Z_CEIL=<高度顶 m>(票97,0=关) M2B_MANUAL_PORT=<端口> bash teleop_flight.sh
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../../.." && pwd)}"  # 仓库根（脚本位置上溯六级；SIM2REAL_ROOT 可覆盖）
PLATFORM_ASSETS=$ROOT/code/platform/backend/app/runners/assets
PX4=$HOME/sim2real/third_party/PX4-Autopilot
PX4_WS=$HOME/sim2real/ros2_ws/install
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PLATFORM_WS=$HOME/sim2real/platform_ws
M2B=$ROOT/code/m2b
EVW=$HOME/sim2real/teleop_ev/run_$(date +%H%M%S)
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f MicroXRCEAgen[t] 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f mavsdk_io.p[y] 2>/dev/null
  rm -f /tmp/px4-sock-* $BUILD/parameters.bson $BUILD/rootfs/parameters.bson $BUILD/rootfs/parameters_backup.bson  # 票39:残留socket+参数持久化跨会话污染,每会话出厂态
  sleep 2
}
trap 'kill_all; exit 0' TERM INT
kill_all

# ===== 场景部署（票43 同款，无点云段——无规划器）=====
PSCENES=$HOME/sim2real/platform_scenes
SCENE_SRC=${M2B_SCENE_SRC:?M2B_SCENE_SRC required}
M2B_SPAWN=${M2B_SPAWN:?M2B_SPAWN required}
SCENE=$PSCENES/$M2B_SCENE
rm -rf "$SCENE"
mkdir -p "$PSCENES" "$SCENE/models" "$SCENE/worlds"
cp -r "$SCENE_SRC/model" "$SCENE/models/$M2B_SCENE" || { echo "scene model deploy failed"; exit 2; }
cp -r "$SCENE_SRC/worlds/." "$SCENE/worlds/" || { echo "scene world deploy failed"; exit 2; }
WORLD=$SCENE/worlds/$M2B_SCENE.sdf
[ -f "$WORLD" ] || { echo "world missing: $WORLD"; exit 2; }
echo "[scene] deployed $M2B_SCENE ($(du -sh "$SCENE" | cut -f1)) spawn=($M2B_SPAWN)"

# ===== 环境（沿用 m2b 启动机制；overlay 为规划器补丁,遥操作不硬性要求,有则 source）=====
set +u
source /opt/ros/jazzy/setup.bash
source "$PX4_WS/setup.bash"
source "$EGO_WS/setup.bash"
[ -f "$PLATFORM_WS/install/setup.bash" ] && source "$PLATFORM_WS/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}  # gz_env.sh 引用,set -u 下必须先置默认(m2b 同款)
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500  # 无深度机型（遥操作无规划器,不需要深度相机,软件渲染风险面最小）
export GZ_IP=127.0.0.1 HEADLESS=1 PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1  # WSLg GPU(d3d12) 渲染疑触发 VM 硬崩（C1 同族）→ 软件渲染
# 票94 SITL 参数钉扎（rcS 上电生效,票39 同通道）:offboard 断流 1s → Position 定点悬停
export PX4_PARAM_COM_OF_LOSS_T=1 PX4_PARAM_COM_OBL_RC_ACT=0

# ===== 三进程裸链 =====
# 注意次序:PX4_GZ_WORLD/WORLDS/MODEL_POSE 必须在 gz_env.sh 之后 export——gz_env 会把
# PX4_GZ_WORLDS 覆写回 PX4 自带目录（实勘 trace）,放前面=场景世界加载不出（m2b 同序）
export PX4_GZ_WORLD=$M2B_SCENE PX4_GZ_WORLDS=$SCENE/worlds
export PX4_GZ_MODEL_POSE="$M2B_SPAWN"
gz sim -s -r -v 2 "$WORLD" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
# m2b 同款精神:sleep 管|保 stdin 永不 EOF——裸跑时 NuttX shell 见 EOF 会无限刷 pxh> 提示符
# (实锤:15min 写出 2.87GB px4.log,WSL I/O 咽死);会话生命期=进程组,无需限时
sleep infinity | ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 3
cd "$M2B"
python3 mavsdk_io.py --manual-port "${M2B_MANUAL_PORT:?M2B_MANUAL_PORT required}" \
  --fence="${M2B_FENCE:-0}" --z-ceil="${M2B_Z_CEIL:-0}" > "$EVW/io.log" 2>&1 &  # =等号形式:票91 矩形值以 -125.9 开头,argparse 把「--fence "-x,..."」当选项=秒退(409 根因);--z-ceil=票97 高度顶
IO_PID=$!
echo "[teleop] chain up: evw=$EVW io_pid=$IO_PID scene=$M2B_SCENE spawn=($M2B_SPAWN) fence=${M2B_FENCE:-0}"
wait $IO_PID  # 桥退出=链尾(进程组随 WslProcess 三层终止);TERM 走 trap
RC=$?
echo "[teleop] mavsdk_io exited rc=$RC"
kill_all
exit $RC

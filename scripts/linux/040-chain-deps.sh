#!/usr/bin/env bash
# 040-chain-deps.sh — 无人机链路在 WSL 里的其余依赖（幂等）
# 适用于：Ubuntu 24.04（WSL2 或原生 Linux），在 020（ROS 2）和 030（PX4）之后运行
# 用法：sudo bash 040-chain-deps.sh
#       GitHub 直连不通时：GIT_PROXY=ghfast sudo bash 040-chain-deps.sh（含义同 030：源码经由 ghfast.top 中转）
#
# 平台发起 M2a/M2b/M3 和遥操作任务时，链路脚本除了 ROS 2 和 PX4 还要用到下面这些，
# 《环境搭建手册》§4 的 010/020/030 不包含它们：
#   apt      CycloneDDS 通信中间件（M2b、遥操作脚本指定）、numpy（M2b、M3 的链路脚本使用）、
#            CGAL alpha wrap 工具的运行库和编译依赖（手册 §5.3）
#   pip      mavsdk（M2a/M2b/M3 飞行脚本使用；pyulog、pymavlink 由 030 装 PX4 依赖时已经装上）
#   px4_msgs 消息包，建在 ~/sim2real/ros2_ws（M2b、遥操作脚本启动时加载）
#   ego-planner-swarm 建在 ~/sim2real/third_party/ego-planner-swarm：克隆上游，打上仓库里的补丁，
#            用 rosdep 按包清单补齐依赖，构建
#   平台 overlay 建在 ~/sim2real/platform_ws（调用仓库里的 build_m2b_overlay.sh）
# 2026-12-11 按开发机的现状逐项核对过：链路脚本在 WSL 里导入的第三方模块都由 010–040 覆盖。
set -euo pipefail

RUN_USER="${SUDO_USER:-dev}"
WSL_ROOT="/home/$RUN_USER/sim2real"
ROS_DISTRO=jazzy
ROS_SETUP="/opt/ros/$ROS_DISTRO/setup.bash"
# 两个上游仓库在开发机上的提交（2026-12-11 核对）。固定到提交，上游分支更新后装出来的结果不变
EGO_REPO=https://github.com/ZJU-FAST-Lab/ego-planner-swarm.git
EGO_COMMIT=23a8d5a191711dd65633df689bd00f55d4dea8f9
MSG_REPO=https://github.com/PX4/px4_msgs.git
MSG_COMMIT=dfdaf94cb574e4ec344753c1eb83aa1560f069b2
# 开发机 WSL 里的 mavsdk 版本
MAVSDK_VERSION=3.17.2

# GitHub 默认直连。直连不通时设 GIT_PROXY=ghfast：git 命令带上一个 -c，把 github.com 的地址改写成
# ghfast.top 的中转地址。这条配置只挂在当次命令上，不写进任何 git 配置文件。走中转意味着源码经由
# 第三方，脚本不校验拿到的提交。GIT_PROXY 只认 ghfast 和 direct，留空等同 direct（与 030 相同）。
case "${GIT_PROXY:-direct}" in
  direct|ghfast) ;;
  *) echo "FATAL: GIT_PROXY 只认 ghfast 或 direct，当前是 '${GIT_PROXY}'"; exit 1 ;;
esac
GIT_PROXY_OPT=""   # 展开在 su -c 的命令串里，由登录 shell 解析其中的单引号
SWITCH="用 GIT_PROXY=ghfast 走代理重跑，源码会经由 ghfast.top 中转"
if [ "${GIT_PROXY:-direct}" = ghfast ]; then
  GIT_PROXY_OPT="-c 'url.https://ghfast.top/https://github.com/.insteadOf=https://github.com/'"
  SWITCH="用 GIT_PROXY=direct 走直连重跑"
fi

# 仓库根（补丁文件和 overlay 构建脚本在里面）。优先取 SIM2REAL_ROOT，否则由脚本位置上溯两级
if [ -n "${SIM2REAL_ROOT:-}" ]; then
  REPO="$SIM2REAL_ROOT"
elif [ -n "${BASH_SOURCE[0]:-}" ]; then
  REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
else
  echo "FATAL: 取不到仓库路径，请用 SIM2REAL_ROOT 指定仓库在 WSL 里的路径"; exit 1
fi
PATCH="$REPO/scripts/linux/patches/ego-planner-swarm-$EGO_COMMIT.patch"
OVERLAY_BUILD="$REPO/code/platform/backend/app/runners/assets/m2b_overlay/build_m2b_overlay.sh"
for f in "$ROS_SETUP" "$PATCH" "$OVERLAY_BUILD"; do
  [ -f "$f" ] || { echo "FATAL: 找不到 $f"; exit 1; }
done

echo "==> [1/5] apt：CycloneDDS、numpy、CGAL alpha wrap 工具的运行库和编译依赖"
apt-get update -y
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  "ros-$ROS_DISTRO-rmw-cyclonedds-cpp" python3-pip python3-numpy \
  libcgal-dev libgmp-dev libmpfr-dev

echo "==> [2/5] pip：mavsdk"
# 2026-09 实测 PyPI 直连不稳，pip 默认走清华镜像（PIP_INDEX_URL 可覆盖），与 030 相同
PIP_INDEX_URL="${PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}"
su - "$RUN_USER" -c "PIP_INDEX_URL='$PIP_INDEX_URL' python3 -m pip install --user --break-system-packages 'mavsdk==$MAVSDK_VERSION'" </dev/null

echo "==> [3/5] px4_msgs 消息包 → $WSL_ROOT/ros2_ws"
MSG_WS="$WSL_ROOT/ros2_ws"
MSG_SRC="$MSG_WS/src/px4_msgs"
if [ ! -d "$MSG_SRC/.git" ]; then
  rm -rf "$MSG_SRC"
  mkdir -p "$MSG_WS/src"
  chown "$RUN_USER":"$RUN_USER" "$WSL_ROOT" "$MSG_WS" "$MSG_WS/src"
  echo "    克隆 $MSG_REPO"
  su - "$RUN_USER" -c "git $GIT_PROXY_OPT clone --quiet '$MSG_REPO' '$MSG_SRC'" </dev/null || {
    echo "FATAL: px4_msgs 克隆失败（网络）。可重跑本脚本（幂等），或$SWITCH"; exit 1; }
fi
su - "$RUN_USER" -c "cd '$MSG_SRC' && git checkout --quiet --detach $MSG_COMMIT" </dev/null || {
  echo "FATAL: px4_msgs 里找不到提交 $MSG_COMMIT"; exit 1; }
su - "$RUN_USER" -c "set +u; source '$ROS_SETUP'; set -u; cd '$MSG_WS' && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release" </dev/null

echo "==> [4/5] ego-planner-swarm → $WSL_ROOT/third_party/ego-planner-swarm"
EGO_PARENT="$WSL_ROOT/third_party"
EGO_DIR="$EGO_PARENT/ego-planner-swarm"
if [ ! -d "$EGO_DIR/.git" ]; then
  rm -rf "$EGO_DIR"
  mkdir -p "$EGO_PARENT"
  chown "$RUN_USER":"$RUN_USER" "$EGO_PARENT"
  echo "    克隆 $EGO_REPO"
  su - "$RUN_USER" -c "git $GIT_PROXY_OPT clone --quiet --branch ros2_version '$EGO_REPO' '$EGO_DIR'" </dev/null || {
    echo "FATAL: ego-planner-swarm 克隆失败（网络）。可重跑本脚本（幂等），或$SWITCH"; exit 1; }
fi
su - "$RUN_USER" -c "cd '$EGO_DIR' && git checkout --quiet --detach $EGO_COMMIT" </dev/null || {
  echo "FATAL: ego-planner-swarm 里找不到提交 $EGO_COMMIT"; exit 1; }
# 补丁已经打过（重跑）时 git apply 会报打不上，所以先反向检查
if su - "$RUN_USER" -c "cd '$EGO_DIR' && git apply --reverse --check '$PATCH'" </dev/null 2>/dev/null; then
  echo "    补丁已经打过"
else
  su - "$RUN_USER" -c "cd '$EGO_DIR' && git apply '$PATCH'" </dev/null || {
    echo "FATAL: 补丁打不上。补丁对应上游提交 $EGO_COMMIT，见补丁文件开头的说明"; exit 1; }
  echo "    已打上补丁 $(basename "$PATCH")"
fi
# 依赖按 ego_planner 及其上游依赖包的清单解析，由 rosdep 安装（cv_bridge、pcl_conversions、message_filters 等）
rosdep init 2>/dev/null || true
if ! rosdep resolve --rosdistro "$ROS_DISTRO" cv_bridge >/dev/null 2>&1; then
  rosdep update --rosdistro "$ROS_DISTRO"
fi
EGO_DEP_PATHS="$(su - "$RUN_USER" -c "cd '$EGO_DIR' && colcon list --packages-up-to ego_planner --paths-only" </dev/null | tr '\n' ' ')"
[ -n "$EGO_DEP_PATHS" ] || { echo "FATAL: 在 $EGO_DIR 里没有找到 ego_planner 包"; exit 1; }
echo "    安装依赖：$(echo "$EGO_DEP_PATHS" | tr ' ' '\n' | xargs -n1 basename | tr '\n' ' ')"
# 上游的包清单里用了三个 rosdep 规则表里没有的依赖名：Eigen3、PCL、OpenCV，交给 rosdep 会直接报错退出。
# 这三个的系统包在这里直接装，其余依赖交给 rosdep
DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
  libeigen3-dev libpcl-dev libopencv-dev
# colcon list 给出的是相对 ego-planner-swarm 目录的路径，所以 rosdep 在这个目录里执行
(cd "$EGO_DIR" && rosdep install --from-paths $EGO_DEP_PATHS --ignore-src --rosdistro "$ROS_DISTRO" -y \
    --skip-keys "Eigen3 PCL OpenCV")
echo "    构建（ego_planner 及其依赖包，首次约 5 分钟）"
su - "$RUN_USER" -c "set +u; source '$ROS_SETUP'; set -u; cd '$EGO_DIR' && colcon build --packages-up-to ego_planner --symlink-install" </dev/null

echo "==> [5/5] 平台 overlay → $WSL_ROOT/platform_ws"
su - "$RUN_USER" -c "bash '$OVERLAY_BUILD'" </dev/null

echo "==> 验证"
# ROS 的环境脚本与 set -u 不兼容，source 前后切换 nounset
set +u
source "$ROS_SETUP"
source "$EGO_DIR/install/setup.bash"
source "$MSG_WS/install/setup.bash"
source "$WSL_ROOT/platform_ws/install/setup.bash"
set -u
echo "    px4_msgs:    $(ros2 pkg prefix px4_msgs)"
echo "    ego_planner: $(ros2 pkg prefix ego_planner)"
su - "$RUN_USER" -c "python3 -c 'import mavsdk; print(\"    mavsdk:\", mavsdk.__version__)'" </dev/null
echo "==> 完成。无人机链路的依赖就绪"

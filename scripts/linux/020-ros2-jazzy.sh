#!/usr/bin/env bash
# 020-ros2-jazzy.sh — ROS2 Jazzy + Gazebo Harmonic（幂等）
# 适用于：Ubuntu 24.04（WSL2 或原生 Linux）
# 用法：sudo bash 020-ros2-jazzy.sh
# 镜像：默认清华 TUNA（国内网络友好）；ROS2_MIRROR=official 强制官方源
set -euo pipefail
MIRROR="${ROS2_MIRROR:-tuna}"

if ! grep -q '^Name=' /etc/os-release || ! grep -q '24.04' /etc/os-release; then
  echo "警告：本脚本针对 Ubuntu 24.04 (noble) 编写，当前系统：$(grep PRETTY_NAME /etc/os-release)"
fi

echo "==> [1/4] ROS2 apt 仓库（mirror=${MIRROR}）"
apt-get install -y curl gnupg lsb-release software-properties-common
install -d /usr/share/keyrings
if [ "$MIRROR" = "tuna" ]; then
  SRC_LINE="deb [arch=amd64 signed-by=/usr/share/keyrings/ros2.gpg] https://mirrors.tuna.tsinghua.edu.cn/ros2/ubuntu noble main"
else
  SRC_LINE="deb [arch=amd64 signed-by=/usr/share/keyrings/ros2.gpg] http://packages.ros.org/ros2/ubuntu noble main"
fi
# 2026-09 实测：TUNA 与 packages.ros.org 均不再托管独立 ros2.key（404）；
# key 从 raw.githubusercontent.com/rosdistro 获取，keyserver 兜底
if ! curl -fsSL --connect-timeout 20 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros2.gpg; then
  apt-get install -y gnupg
  gpg --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654
  gpg --export C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654 > /usr/share/keyrings/ros2.gpg
fi
[ -s /usr/share/keyrings/ros2.gpg ] || { echo "FATAL: ROS2 GPG key 获取失败"; exit 1; }
echo "$SRC_LINE" > /etc/apt/sources.list.d/ros2.list
apt-get update -y

echo "==> [2/4] ROS2 Jazzy 基础 + Gazebo Harmonic（ros-gz 自动拉取配套 vendor 包）"
apt-get install -y ros-jazzy-ros-base ros-jazzy-ros-gz
# 常用工具链
apt-get install -y ros-dev-tools ros-jazzy-xacro ros-jazzy-robot-state-publisher
apt-get install -y python3-colcon-common-extensions python3-rosdep
rosdep init 2>/dev/null || true
sudo -u "${SUDO_USER:-dev}" rosdep update --rosdistro jazzy 2>/dev/null || rosdep update --rosdistro jazzy 2>/dev/null || true

echo "==> [3/4] 写入 ~/.bashrc source 行"
SUDO_USER_NAME="${SUDO_USER:-dev}"
for HOME_DIR in "/home/$SUDO_USER_NAME" "$HOME"; do
  [ -f "$HOME_DIR/.bashrc" ] || continue
  grep -q "ros/jazzy/setup.bash" "$HOME_DIR/.bashrc" || \
    echo "source /opt/ros/jazzy/setup.bash" >> "$HOME_DIR/.bashrc"
done

echo "==> [4/4] 验证：headless 启动 Gazebo Harmonic 服务器加载 shapes 世界"
# 注意：ROS setup.bash 与 set -u 冲突（AMENT_TRACE_SETUP_FILES unbound variable），source 前后切换 nounset
set +u; source /opt/ros/jazzy/setup.bash; set -u
WORLD=/opt/ros/jazzy/opt/gz_sim_vendor/share/gz/gz-sim8/worlds/shapes.sdf
[ -f "$WORLD" ] || WORLD=$(find /opt/ros/jazzy /usr/share/gz -name shapes.sdf 2>/dev/null | head -1)
timeout 60 gz sim -s -r --iterations 100 --verbose 3 --headless-rendering "$WORLD" > /tmp/gz_check.log 2>&1 || true
if grep -q "Loading SDF world file" /tmp/gz_check.log && ! grep -qiE "\[Err\]" /tmp/gz_check.log; then
  echo "    ✅ Gazebo Harmonic headless 验证通过（世界加载、服务就绪）"
else
  echo "    ⚠️ 请检查 /tmp/gz_check.log："
  tail -5 /tmp/gz_check.log
fi
gz sim --version | head -2
echo "==> 完成。ROS2 Jazzy + Gazebo Harmonic 就绪"

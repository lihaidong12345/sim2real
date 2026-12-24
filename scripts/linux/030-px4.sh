#!/usr/bin/env bash
# 030-px4.sh — PX4 v1.17.0 SITL（幂等）
# 适用于：Ubuntu 24.04（WSL2 或原生 Linux），依赖 020 脚本提供的 Gazebo Harmonic
# 用法：sudo bash 030-px4.sh（构建步骤会切换到普通用户执行）
set -euo pipefail
PX4_VERSION="${PX4_VERSION:-v1.17.0}"
RUN_USER="${SUDO_USER:-dev}"
PX4_DIR="/home/$RUN_USER/sim2real/third_party/PX4-Autopilot"

echo "==> [1/4] 克隆 PX4-Autopilot ${PX4_VERSION}（含子模块，约 2-4GB，首次较慢）"
# GitHub 默认直连。2026-09 实测直连间歇超时；直连不通时设 GIT_PROXY=ghfast 重跑：本脚本里的
# git 命令多带一个 -c，把 github.com 的地址改写成 ghfast.top 的中转地址（子模块的绝对 URL
# 同样生效）。这条配置只挂在当次命令上，不写进任何 git 配置文件。走代理意味着 PX4 源码经由
# 第三方中转，脚本不校验拿到的提交。GIT_PROXY 只认 ghfast 和 direct，留空等同 direct。
case "${GIT_PROXY:-direct}" in
  direct|ghfast) ;;
  *) echo "FATAL: GIT_PROXY 只认 ghfast 或 direct，当前是 '${GIT_PROXY}'"; exit 1 ;;
esac
GIT_PROXY_OPT=""   # 展开在 su -c 的命令串里，由登录 shell 解析其中的单引号
MODE="直连"
SWITCH="用 GIT_PROXY=ghfast 走代理重跑，源码会经由 ghfast.top 中转"
if [ "${GIT_PROXY:-direct}" = "ghfast" ]; then
  GIT_PROXY_OPT="-c 'url.https://ghfast.top/https://github.com/.insteadOf=https://github.com/'"
  MODE="ghfast 代理"
  SWITCH="用 GIT_PROXY=direct 走直连重跑"
  echo "    已启用 ghfast.top 代理：只作用于本脚本当次的 git 命令，不写 git 配置"
else
  echo "    GitHub 直连。直连不通时可 Ctrl-C，改用 GIT_PROXY=ghfast 重跑（源码会经由 ghfast.top 中转）"
fi
if [ ! -d "$PX4_DIR/.git" ]; then
  rm -rf "$PX4_DIR"
  mkdir -p "$(dirname "$PX4_DIR")"
  su - "$RUN_USER" -c "git $GIT_PROXY_OPT clone --branch $PX4_VERSION --recursive --depth 1 \
    https://github.com/PX4/PX4-Autopilot.git $PX4_DIR" </dev/null || {
    echo "FATAL: PX4 克隆失败（网络）。可重跑本脚本（幂等），或$SWITCH"; exit 1; }
else
  echo "    已存在，检查子模块完整性（网络差时自动重试，$MODE）"
  SUBMODULE_OK=0
  for ATTEMPT in 1 2 3 4 5 6; do
    echo "    第 $ATTEMPT 次尝试（$MODE）..."
    if su - "$RUN_USER" -c "cd $PX4_DIR && timeout 900 git $GIT_PROXY_OPT submodule update --init --recursive" </dev/null; then
      SUBMODULE_OK=1; echo "    ✅ 子模块补齐完成（$MODE）"; break
    fi
    echo "    第 $ATTEMPT 次失败，重试...（不想等可 Ctrl-C 后$SWITCH）"
  done
  [ "$SUBMODULE_OK" = "1" ] || { echo "FATAL: 子模块克隆多次失败，请检查网络后重跑，或$SWITCH"; exit 1; }
fi
chown -R "$RUN_USER":"$RUN_USER" "$(dirname "$PX4_DIR")"

echo "==> [2/4] PX4 官方依赖脚本（ubuntu.sh，幂等，会补齐剩余 apt 依赖）"
# 2026-09 实测：files.pythonhosted.org 直连超时——pip 统一走 TUNA 镜像（PIP_INDEX_URL 可覆盖）
export PIP_INDEX_URL="${PIP_INDEX_URL:-https://pypi.tuna.tsinghua.edu.cn/simple}"
su - "$RUN_USER" -c "cd $PX4_DIR && PIP_INDEX_URL=$PIP_INDEX_URL bash ./Tools/setup/ubuntu.sh" </dev/null

echo "==> [3/4] 构建 SITL（gz_x500，约 10-20 分钟，8 核）"
su - "$RUN_USER" -c "cd $PX4_DIR && make px4_sitl gz_x500 -j$(nproc)" </dev/null

echo "==> [4/4] 验证：headless 启动 SITL，等待 'Ready for takeoff' 后自动退出"
# 验证日志落仓库的 .scratch/evidence/（WSL 的 /tmp 重启会被清空）。仓库根优先取 SIM2REAL_ROOT，
# 否则由脚本位置上溯两级；脚本经管道执行（见环境搭建手册的 tr 写法）时两者都没有，退回 /tmp
if [ -n "${SIM2REAL_ROOT:-}" ]; then
  LOG_DIR="$SIM2REAL_ROOT/.scratch/evidence"
elif [ -n "${BASH_SOURCE[0]:-}" ]; then
  LOG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/.scratch/evidence"
else
  LOG_DIR="/tmp"
fi
mkdir -p "$LOG_DIR"
LOG="$LOG_DIR/px4-sitl-check.log"
su - "$RUN_USER" -c "cd $PX4_DIR && timeout 90 make px4_sitl gz_x500 HEADLESS=1" </dev/null > "$LOG" 2>&1 || true
if grep -qE "Ready for takeoff" "$LOG"; then
  echo "    ✅ PX4 SITL 验证通过（Ready for takeoff 已出现）"
else
  echo "    ⚠️ 未捕获 Ready for takeoff，请检查 $LOG 尾部："
  tail -20 "$LOG"
fi
echo "==> 完成。PX4 SITL 就绪"

#!/usr/bin/env bash
# 010-wsl-setup.sh — 基础系统准备（幂等）
# 用途：WSL2 Ubuntu 24.04 首次配置；在原生 Linux 24.04 上也可运行（会跳过 WSL 专属步骤）
# 用法（WSL，Windows 侧执行一次；<仓库路径> 是仓库在 C 盘上的路径，如 Users/me/proj/sim2real）：
#   wsl -d Ubuntu-24.04 -u root -- bash -c "bash /mnt/c/<仓库路径>/scripts/linux/010-wsl-setup.sh"
# 用法（原生 Linux，root 或 sudo）：
#   sudo bash 010-wsl-setup.sh
set -euo pipefail

echo "==> [1/3] 基础包"
apt-get update -y
apt-get install -y curl ca-certificates gnupg lsb-release git build-essential unzip xz-utils locales

echo "==> [2/3] WSL 专属：dev 用户与默认用户（原生 Linux 自动跳过）"
if grep -qi microsoft /proc/version 2>/dev/null; then
  if ! id dev >/dev/null 2>&1; then
    useradd -m -G sudo -s /bin/bash dev
    echo 'dev:dev' | chpasswd
    echo 'dev ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/90-dev
    chmod 440 /etc/sudoers.d/90-dev
  fi
  # 默认用户 + 关闭 systemd 争用（WSL2 自带 systemd 支持，保持开启以便后续服务）
  cat > /etc/wsl.conf <<'EOF'
[user]
default=dev
[boot]
systemd=true
EOF
  echo "    dev 用户已创建，默认登录 dev；Windows 侧需执行 'wsl --shutdown' 后重开生效"
else
  echo "    原生 Linux，跳过用户创建（使用当前用户）"
fi

echo "==> [3/3] 完成。下一步：bash 020-ros2-jazzy.sh"

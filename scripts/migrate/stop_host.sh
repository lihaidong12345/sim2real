#!/usr/bin/env bash
# 停止宿主形态的平台：后端和数据库容器。数据保留在数据卷里，下次启动继续使用。
#
# 用法：bash scripts/migrate/stop_host.sh
# 启动：bash scripts/migrate/start_host.sh
set -euo pipefail

# 盘符加正斜杠的写法（C:/sim2real）：bash 和 Windows 程序都认，传给 Python 时不会被 Git Bash 改写
ROOT="$(cygpath -m "$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)")"
PY="$ROOT/code/platform/backend/.venv/Scripts/python.exe"
HELPER="$ROOT/scripts/migrate/hostproc.py"
PID_FILE="$ROOT/runs/host/backend.pid"
COMPOSE=(docker compose -f "$ROOT/docker/compose.platform.yml")

log() { printf '\n==> %s\n' "$*"; }

log "停止后端"
if [ -f "$PY" ]; then
  # 先让后端自己退出（停掉正在运行的任务、关闭会话），超时才强制结束
  "$PY" "$HELPER" stop --pid "$PID_FILE" --timeout 30 || {
    echo "后端是被强制结束的，它来不及清理 WSL 里的仿真进程。"
    echo "WSL 里有残留进程时，执行 wsl --terminate Ubuntu-24.04 清理。"
  }
else
  echo "找不到 $PY，无法结束后端进程。后端在运行的话，请在任务管理器里结束 python.exe。" >&2
fi

log "停止数据库容器（数据保留）"
if docker info >/dev/null 2>&1; then
  "${COMPOSE[@]}" stop pg >/dev/null
else
  echo "Docker 没有运行，数据库容器已经不在运行"
fi

echo
echo "平台已停止。再次启动：bash scripts/migrate/start_host.sh"

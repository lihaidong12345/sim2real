#!/usr/bin/env bash
# 启动宿主形态的平台（在目标机上运行）：数据库容器和后端。前端构建产物由后端托管，不用单独启动。
# 可以重复执行：已经在运行的后端不重复启动。
#
# 每次启动都会执行一次建库脚本。它可以重复执行；换过迁移包之后，表结构在这里升级到最新。
# 前提：按 install_host.sh 完成过安装，Docker Desktop 已经启动。
#
# 用法：bash scripts/migrate/start_host.sh
# 日志：runs/host/backend.log（后端日志）、runs/host/backend.out.log（后端调用的脚本打印的内容）
# 停止：bash scripts/migrate/stop_host.sh
set -euo pipefail

# 盘符加正斜杠的写法（C:/sim2real）：bash 和 Windows 程序都认，传给 Python 时不会被 Git Bash 改写
ROOT="$(cygpath -m "$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)")"
BACKEND="$ROOT/code/platform/backend"
PY="$BACKEND/.venv/Scripts/python.exe"
HELPER="$ROOT/scripts/migrate/hostproc.py"
RUN_DIR="$ROOT/runs/host"
PID_FILE="$RUN_DIR/backend.pid"
COMPOSE=(docker compose -f "$ROOT/docker/compose.platform.yml")
PG_CONTAINER=sim2real-postgres

log() { printf '\n==> %s\n' "$*"; }
die() { printf '\n启动失败：%s\n' "$*" >&2 ; exit 1 ; }
# env_get 文件 变量名：读取 KEY=VALUE 这一行里的 VALUE
env_get() { sed -n "s/^$2=//p" "$1" | head -1 | tr -d '\r'; }
# http_code 地址：返回状态码，连不上返回 000。输出写到 NUL（Windows 的空设备），不依赖 Git Bash 的路径改写
http_code() {
  local code
  code="$(curl -s -o NUL -m 5 -w '%{http_code}' "$1" 2>/dev/null)" || true
  echo "${code:-000}"
}

[ -f "$PY" ] || die "找不到后端的 Python 环境 $PY，先运行 install_host.sh"
[ -f "$BACKEND/.env" ] || die "缺少配置文件 $BACKEND/.env，先运行 install_host.sh"
[ -f "$ROOT/docker/.env" ] || die "缺少配置文件 $ROOT/docker/.env，先运行 install_host.sh"
docker info >/dev/null 2>&1 || die "Docker 没有运行。请先启动 Docker Desktop，等它就绪后再运行本脚本"
docker compose version >/dev/null 2>&1 || die "缺少 docker compose 插件"
command -v curl >/dev/null 2>&1 || die "缺少命令 curl"
mkdir -p "$RUN_DIR"

log "启动数据库容器"
"${COMPOSE[@]}" up -d pg >/dev/null
healthy=0
for _ in $(seq 1 60); do
  if [ "$(docker inspect --format '{{.State.Health.Status}}' "$PG_CONTAINER" 2>/dev/null)" = healthy ]; then
    healthy=1
    break
  fi
  sleep 2
done
[ "$healthy" = 1 ] || die "数据库容器没有就绪。查看日志：${COMPOSE[*]} logs --tail 50 pg"

log "建库并升级表结构（可以重复执行）"
# 数据库第一次初始化时有一个短暂的阶段：容器里的健康检查已经通过，但还不能正常连接。所以多试几次（与 deploy.sh 相同）
bootstrapped=0
for _ in $(seq 1 10); do
  if (cd "$BACKEND" && "$PY" scripts/bootstrap_db.py); then bootstrapped=1 ; break ; fi
  sleep 3
done
[ "$bootstrapped" = 1 ] || die "建库没有成功。查看日志：${COMPOSE[*]} logs --tail 50 pg"

# 后端配置里的监听端口。健康检查从本机发起，地址固定用 127.0.0.1
API_PORT="$(env_get "$BACKEND/.env" SIM2REAL_API_PORT)"
API_PORT="${API_PORT:-8421}"
URL="http://127.0.0.1:$API_PORT"

log "启动后端"
if "$PY" "$HELPER" status --pid "$PID_FILE" >/dev/null 2>&1; then
  echo "后端已经在运行"
else
  # 端口上有别的程序在监听时，后端会启动失败，日志里只有一句绑定失败，所以在这里先说明
  if (echo > "/dev/tcp/127.0.0.1/$API_PORT") 2>/dev/null; then
    die "端口 $API_PORT 已经被其他程序占用"
  fi
  # 中文日志不乱码（兼容性清单 C19）；输出不经缓冲，写进日志文件马上能看到
  PYTHONIOENCODING=utf-8 PYTHONUNBUFFERED=1 \
    "$PY" "$HELPER" start --cwd "$BACKEND" --out "$RUN_DIR/backend.out.log" \
    --err "$RUN_DIR/backend.log" --pid "$PID_FILE" -- "$PY" -m app.main >/dev/null
  code=000
  for _ in $(seq 1 45); do
    code="$(http_code "$URL/api/system/health")"
    [ "$code" = 200 ] && break
    # 后端进程自己退出了就不用再等
    "$PY" "$HELPER" status --pid "$PID_FILE" >/dev/null 2>&1 || break
    sleep 2
  done
  if [ "$code" != 200 ]; then
    echo "后端日志的末尾：" >&2
    tail -20 "$RUN_DIR/backend.log" >&2
    die "后端没有通过健康检查（HTTP $code）。完整日志：$RUN_DIR/backend.log"
  fi
fi

front="$(http_code "$URL/")"
if [ "$front" != 200 ]; then
  die "后端正常，但前端页面没有取到（HTTP $front）。查看 code/platform/frontend/dist 是否完整"
fi

printf '\n平台已启动\n'
echo "  后端健康检查：正常"
echo "  前端页面：正常"
echo "  打开：$URL"
echo "  日志：$RUN_DIR/backend.log"
echo "  停止：bash scripts/migrate/stop_host.sh"
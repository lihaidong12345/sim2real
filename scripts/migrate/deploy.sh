#!/usr/bin/env bash
# 部署平台迁移包（在目标机上运行）。可以重复执行：换一个迁移包再运行一次就是升级。
#
# 前提：已安装 Docker Engine 和 compose 插件（docker compose version 能执行）。不需要联网。
#
# 用法（在解开的迁移包目录里）：
#   bash deploy.sh [--target 目录] [--restore-data] [--skip-verify] [--yes]
#     --target 目录   安装位置，默认 /opt/sim2real
#     --restore-data  用包里的数据文件替换目标数据库里的数据（打包时加了 --with-data 才有）
#     --skip-verify   跳过文件校验（包很大时校验要几分钟）
#     --yes           不再询问
#
# 两份配置文件（docker/.env、code/platform/backend/.env）不在迁移包里，首次部署时在这里生成，
# 口令随机产生；已经存在则保持不变。要让局域网访问，或填写 AI 功能的 API Key，部署后自行修改。
set -euo pipefail

KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TARGET=/opt/sim2real
RESTORE_DATA=0
VERIFY=1
ASSUME_YES=0

while [ $# -gt 0 ]; do
  case "$1" in
    --target) TARGET="$2" ; shift ;;
    --restore-data) RESTORE_DATA=1 ;;
    --skip-verify) VERIFY=0 ;;
    --yes) ASSUME_YES=1 ;;
    -h|--help) sed -n '2,15p' "${BASH_SOURCE[0]}" | sed 's/^\(#!.*\)\{0,1\}# \{0,1\}//' ; exit 0 ;;
    *) echo "未知参数：$1（用 --help 查看用法）" >&2 ; exit 2 ;;
  esac
  shift
done

log() { printf '\n==> %s\n' "$*"; }
die() { printf '\n部署失败：%s\n' "$*" >&2 ; exit 1 ; }
ask() {
  [ "$ASSUME_YES" = 1 ] && return 0
  local reply
  printf '%s [y/N] ' "$*"
  read -r reply
  [ "$reply" = y ] || [ "$reply" = Y ]
}
random_password() {
  if command -v openssl >/dev/null 2>&1; then openssl rand -hex 24
  else head -c 24 /dev/urandom | od -An -tx1 | tr -d ' \n' ; fi
}
# env_get 文件 变量名：读取 KEY=VALUE 这一行里的 VALUE
env_get() { grep -E "^$2=" "$1" | head -1 | cut -d= -f2- | tr -d '\r'; }
# render 模板 输出：把模板里的占位符换成 ADMIN_USER、ADMIN_PASSWORD、ADMIN_DB、APP_PASSWORD 的值
render() {
  ADMIN_USER="$ADMIN_USER" ADMIN_PASSWORD="$ADMIN_PASSWORD" ADMIN_DB="$ADMIN_DB" APP_PASSWORD="$APP_PASSWORD" \
  awk '
    function subst(text, placeholder, value,    parts, n, i, out) {
      n = split(text, parts, placeholder)
      out = parts[1]
      for (i = 2; i <= n; i++) out = out value parts[i]
      return out
    }
    {
      sub(/\r$/, "")
      line = subst($0, "__ADMIN_USER__", ENVIRON["ADMIN_USER"])
      line = subst(line, "__ADMIN_PASSWORD__", ENVIRON["ADMIN_PASSWORD"])
      line = subst(line, "__ADMIN_DB__", ENVIRON["ADMIN_DB"])
      line = subst(line, "__APP_PASSWORD__", ENVIRON["APP_PASSWORD"])
      print line
    }' "$1" > "$2"
}
# http_code 地址：在后端容器里发一次请求，返回状态码（连不上返回 0）
http_code() {
  "${COMPOSE[@]}" exec -T backend python -c '
import sys, urllib.error, urllib.request
try:
    print(urllib.request.urlopen(sys.argv[1], timeout=5).status)
except urllib.error.HTTPError as exc:
    print(exc.code)
except OSError:
    print(0)' "$1" 2>/dev/null || echo 0
}

# ---------- 预检 ----------
[ -f "$KIT/images.tar" ] && [ -f "$KIT/manifest.txt" ] || die "请在解开的迁移包目录里运行这个脚本"
for tool in docker sha256sum tar awk; do
  command -v "$tool" >/dev/null 2>&1 || die "缺少命令 $tool"
done
docker info >/dev/null 2>&1 || die "Docker 没有运行，或当前用户没有权限"
docker compose version >/dev/null 2>&1 || die "没有 docker compose 插件"

parent="$(dirname "$TARGET")"
need_kb=$(( $(du -sk "$KIT" | cut -f1) * 3 / 2 ))
avail_kb="$(df -Pk "$parent" 2>/dev/null | awk 'NR == 2 { print $4 }')"
if [ -n "$avail_kb" ] && [ "$avail_kb" -lt "$need_kb" ]; then
  die "磁盘空间不够：需要约 $(( need_kb / 1048576 )) GB，$parent 下只有 $(( avail_kb / 1048576 )) GB"
fi

# 这三个端口若已被占用，只能是被本套服务自己占着（上一次部署留下的）
ours="$(docker ps --filter label=com.docker.compose.project=sim2real-platform --format '{{.Ports}}' | tr '\n' ' ')"
for port in 8090 8422 5434; do
  if (echo > "/dev/tcp/127.0.0.1/$port") 2>/dev/null && ! printf '%s' "$ours" | grep -q -E ":$port->"; then
    die "端口 $port 已被其他程序占用"
  fi
done

if [ "$VERIFY" = 1 ]; then
  log "校验迁移包里的文件（包越大耗时越长，可用 --skip-verify 跳过）"
  (cd "$KIT" && sha256sum --quiet -c checksums.sha256) || die "文件校验不通过：迁移包在拷贝中损坏，请重新拷贝"
fi

# ---------- 镜像 ----------
log "载入镜像"
docker load -i "$KIT/images.tar"
while read -r line; do
  case "$line" in
    image=*)
      # 清单里一行是：image=名称 镜像编号
      set -- $line
      actual="$(docker image inspect --format '{{.Id}}' "${1#image=}")"
      [ "$actual" = "$2" ] || die "镜像 ${1#image=} 载入后与迁移包记录的不一致"
      ;;
  esac
done < "$KIT/manifest.txt"

# ---------- 文件 ----------
log "安装文件到 $TARGET"
mkdir -p "$TARGET"
# data/ 是给下面恢复数据用的，不安装到目标目录
(cd "$KIT/payload" && tar -cf - --exclude=./data .) | tar -C "$TARGET" -xf -

log "准备配置文件（首次部署时生成，口令随机产生；已存在的保持不变）"
DOCKER_ENV="$TARGET/docker/.env"
BACKEND_ENV="$TARGET/code/platform/backend/.env"
# 管理员账号两份配置必须一致：哪一份已经存在，就以它为准
ADMIN_USER=demo
ADMIN_DB=postgres
ADMIN_PASSWORD=""
for file in "$DOCKER_ENV" "$BACKEND_ENV"; do
  if [ -f "$file" ]; then
    ADMIN_USER="$(env_get "$file" SIM2REAL_PG_ADMIN_USER)"
    ADMIN_PASSWORD="$(env_get "$file" SIM2REAL_PG_ADMIN_PASSWORD)"
    ADMIN_DB="$(env_get "$file" SIM2REAL_PG_ADMIN_DB)"
    break
  fi
done
[ -n "$ADMIN_USER" ] || ADMIN_USER=demo
[ -n "$ADMIN_DB" ] || ADMIN_DB=postgres
[ -n "$ADMIN_PASSWORD" ] || ADMIN_PASSWORD="$(random_password)"
APP_PASSWORD="$(random_password)"

umask 077
mkdir -p "$(dirname "$DOCKER_ENV")" "$(dirname "$BACKEND_ENV")"
[ -f "$DOCKER_ENV" ] || { render "$KIT/config/docker.env.template" "$DOCKER_ENV" ; echo "已生成 $DOCKER_ENV" ; }
[ -f "$BACKEND_ENV" ] || { render "$KIT/config/backend.env.template" "$BACKEND_ENV" ; echo "已生成 $BACKEND_ENV" ; }
umask 022

# ---------- 启动与建库 ----------
COMPOSE=(docker compose -f "$TARGET/docker/compose.platform.yml")
log "启动服务"
# 生产机不联网：镜像必须已经在上一一步载入，不允许 compose 去拉取
PULL_FLAG=()
if docker compose up --help 2>&1 | grep -q -- '--pull'; then PULL_FLAG=(--pull never); fi
"${COMPOSE[@]}" up -d ${PULL_FLAG[@]+"${PULL_FLAG[@]}"}

log "建库（可以重复执行）"
bootstrapped=0
for _ in 1 2 3 4 5 6 7 8 9 10; do
  if "${COMPOSE[@]}" exec -T backend python scripts/bootstrap_db.py; then bootstrapped=1 ; break ; fi
  sleep 3
done
[ "$bootstrapped" = 1 ] || die "建库没有成功。查看日志：${COMPOSE[*]} logs --tail 50 backend pg"

if [ "$RESTORE_DATA" = 1 ]; then
  dump="$KIT/payload/data/sim2real.dump"
  [ -f "$dump" ] || die "迁移包里没有数据文件（打包时要加 --with-data）"
  ask "将用迁移包里的数据替换目标数据库 sim2real 里的现有数据，继续？" || die "已取消"
  log "恢复数据"
  "${COMPOSE[@]}" exec -T pg sh -c 'pg_restore -U "$POSTGRES_USER" -d sim2real --clean --if-exists --exit-on-error' < "$dump" \
    || die "数据恢复失败。导出文件必须来自用 bootstrap_db.py 建的库（角色名相同）"
fi

# ---------- 自检 ----------
log "自检"
health=0
for _ in $(seq 1 30); do
  health="$(http_code "http://127.0.0.1:8421/api/system/health")"
  [ "$health" = 200 ] && break
  sleep 2
done
docs="$(http_code "http://127.0.0.1:8421/docs")"
if "${COMPOSE[@]}" exec -T frontend wget -q -O /dev/null http://127.0.0.1/ 2>/dev/null; then front_page=正常; else front_page=失败; fi
if "${COMPOSE[@]}" exec -T frontend wget -q -O - http://127.0.0.1/api/system/health 2>/dev/null | grep -q '"pg":"ok"'; then front_api=正常; else front_api=失败; fi
ports="$("${COMPOSE[@]}" ps --format '{{.Name}} {{.Ports}}' | tr '\n' ';' | sed 's/;$//')"

printf '\n部署结果\n'
ok=1
[ "$health" = 200 ] && echo "  后端健康检查：正常" || { echo "  后端健康检查：失败（HTTP $health）" ; ok=0 ; }
[ "$docs" = 404 ] && echo "  接口文档：已关闭" || { echo "  接口文档：没有关闭（HTTP $docs）" ; ok=0 ; }
echo "  前端页面：$front_page"
echo "  前端到后端的接口转发：$front_api"
[ "$front_page" = 正常 ] && [ "$front_api" = 正常 ] || ok=0
echo "  端口：$ports"
echo
echo "安装位置：$TARGET"
echo "打开：http://localhost:8090（默认只能在这台机器上打开）"
echo "日志：${COMPOSE[*]} logs --tail 100 backend"
echo "停止：${COMPOSE[*]} down     启动：${COMPOSE[*]} up -d（down 不带 -v，数据保留）"
echo "配置：$DOCKER_ENV 与 $BACKEND_ENV"
[ "$ok" = 1 ] || die "自检没有全部通过，请先看后端日志"
echo "部署完成。"

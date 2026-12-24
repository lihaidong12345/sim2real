#!/usr/bin/env bash
# 生成平台迁移包（在开发机上运行）。
#
# 包里有：三个镜像、compose 文件、配置模板，以及 compose 要挂载的目录。
# 口令不进包：两份 .env 由目标机上的 deploy.sh 在首次部署时生成。
#
# 用法：
#   bash scripts/migrate/pack.sh [--with-assets] [--with-datasets] [--with-evidence] [--with-training]
#                                [--with-data] [--data-container 容器名] [--data-db 库名] [--out 输出目录]
#
# 默认只带平台本身。数据目录按需用参数带上，全部带上约 20 GB：
#   --with-assets    assets/            场景与航线（约 3.1 GB）
#   --with-datasets  datasets/          数据集（约 5.0 GB）
#   --with-evidence  .scratch/evidence  证据文件（约 9.4 GB）
#   --with-training  训练结果、训练数据和模型文件（约 2.3 GB）：
#                    code/platform/backend/app/runners/assets/m4_platform/runs、code/m4 下的 runs/rollouts/gateway_runs、
#                    code/yolo、weights/、yolo11s-seg.pt
#   --with-data      开发库的导出文件；目标机执行 deploy.sh --restore-data 时恢复到目标库
#   --out 目录       输出位置，默认 D:\download\sim2real\migrate；没有这个目录时用 dist/（不入 git）
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
IMAGES=(pgvector/pgvector:pg16 sim2real/platform-backend:0.1 sim2real/platform-frontend:0.1)
# compose 按仓库相对路径挂载的目录，迁移包里保持同样的结构
PATHS=(docker/compose.platform.yml code/m2a code/m2b code/platform/frontend/public)
# --with-training 带上的路径：训练结果（后端按仓库相对路径读取，compose 以只读方式挂载）、训练数据、模型文件
TRAINING_PATHS=(code/platform/backend/app/runners/assets/m4_platform/runs code/m4/runs code/m4/rollouts
                code/m4/gateway_runs code/yolo weights yolo11s-seg.pt code/platform/backend/yolo11s-seg.pt)
OUT_ROOT=""
DATA_CONTAINER=demo-postgres
DATA_DB=sim2real
WITH_DATA=0

while [ $# -gt 0 ]; do
  case "$1" in
    --with-assets) PATHS+=(assets) ;;
    --with-datasets) PATHS+=(datasets) ;;
    --with-evidence) PATHS+=(.scratch/evidence) ;;
    --with-training) PATHS+=("${TRAINING_PATHS[@]}") ;;
    --with-data) WITH_DATA=1 ;;
    --data-container) DATA_CONTAINER="$2" ; shift ;;
    --data-db) DATA_DB="$2" ; shift ;;
    --out) OUT_ROOT="$2" ; shift ;;
    -h|--help) sed -n '2,19p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ; exit 0 ;;
    *) echo "未知参数：$1（用 --help 查看用法）" >&2 ; exit 2 ;;
  esac
  shift
done
# 备份盘是本机约定的存放位置（环境搭建手册 §0.2）；换到别的机器上退回 dist/
if [ -z "$OUT_ROOT" ]; then
  if [ -d /d/download/sim2real/migrate ]; then OUT_ROOT=/d/download/sim2real/migrate; else OUT_ROOT="$ROOT/dist"; fi
fi

command -v docker >/dev/null 2>&1 || { echo "需要 docker 命令" >&2 ; exit 1 ; }
docker info >/dev/null 2>&1 || { echo "Docker 没有运行，或当前用户没有权限" >&2 ; exit 1 ; }
git -C "$ROOT" rev-parse --short HEAD >/dev/null 2>&1 || { echo "需要在 git 仓库里运行" >&2 ; exit 1 ; }
for image in "${IMAGES[@]}"; do
  docker image inspect "$image" >/dev/null 2>&1 || {
    echo "本机没有镜像 $image。先在仓库根目录执行：docker compose -f docker/compose.platform.yml build" >&2
    exit 1
  }
done
# 镜像用到的源码目录若有未提交的修改，镜像内容可能与下面记录的提交号对不上
if [ -n "$(git -C "$ROOT" status --porcelain -- code/platform/backend/app code/platform/backend/scripts \
      code/platform/backend/alembic code/platform/backend/requirements.txt code/platform/frontend docker)" ]; then
  echo "注意：镜像用到的源码目录里有未提交的修改，镜像内容可能与记录的提交号对不上。" >&2
fi
for path in "${PATHS[@]}"; do
  [ -e "$ROOT/$path" ] || { echo "仓库里没有 $path" >&2 ; exit 1 ; }
done

COMMIT="$(git -C "$ROOT" rev-parse --short HEAD)"
KIT="$OUT_ROOT/sim2real-migrate-$(date +%Y%m%d)-$COMMIT"
[ -e "$KIT" ] && { echo "已经存在：$KIT" >&2 ; exit 1 ; }
mkdir -p "$KIT/payload" "$KIT/config"

echo "==> 导出镜像"
docker save -o "$KIT/images.tar" "${IMAGES[@]}"

echo "==> 复制 compose 文件和挂载目录"
# Python 缓存不带：目标机上用不上，打包时还会随源码变化
tar -C "$ROOT" --exclude='__pycache__' --exclude='*.pyc' -cf - "${PATHS[@]}" | tar -C "$KIT/payload" -xf -

if [ "$WITH_DATA" = 1 ]; then
  echo "==> 导出开发库 $DATA_DB（来自容器 $DATA_CONTAINER）"
  mkdir -p "$KIT/payload/data"
  # 在数据库容器内部执行 pg_dump，走本地连接，不需要口令
  docker exec "$DATA_CONTAINER" sh -c 'pg_dump -U "$POSTGRES_USER" -d "$1" -Fc' sh "$DATA_DB" > "$KIT/payload/data/sim2real.dump"
fi

cp "$ROOT/scripts/migrate/deploy.sh" "$KIT/deploy.sh"
cp "$ROOT"/scripts/migrate/config/*.env.template "$KIT/config/"

# 迁移包会被拷到别的机器，这里确认没有把口令文件带进去
leaks="$(cd "$KIT" && find . -type f \( -name '.env' -o -name '*.pem' -o -name '*.key' -o -name 'id_rsa*' -o -name '*.ppk' \) | head -20)"
if [ -n "$leaks" ]; then
  echo "迁移包里出现了不该带的文件，已中止并删除这个包：" >&2
  echo "$leaks" >&2
  rm -rf "$KIT"
  exit 1
fi

{
  echo "kit_version=1"
  echo "created=$(date +%Y-%m-%dT%H:%M:%S%z)"
  echo "source_commit=$(git -C "$ROOT" rev-parse HEAD)"
  echo "source_branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD)"
  for image in "${IMAGES[@]}"; do
    echo "image=$image $(docker image inspect --format '{{.Id}}' "$image")"
  done
  for path in "${PATHS[@]}"; do echo "payload=$path" ; done
  [ "$WITH_DATA" = 1 ] && echo "payload=data/sim2real.dump"
} > "$KIT/manifest.txt"

echo "==> 计算校验值"
(cd "$KIT" && find . -type f ! -name checksums.sha256 -print0 | sort -z | xargs -0 -r sha256sum > checksums.sha256)

echo
echo "迁移包已生成：$KIT"
echo "  体积：$(du -sh "$KIT" | cut -f1)，文件数：$(find "$KIT" -type f | wc -l)"
echo "  带到目标机后，在那个目录里运行：bash deploy.sh"
[ "$WITH_DATA" = 0 ] && echo "  这个包不含开发库的数据；需要时加 --with-data 重新打包"
exit 0

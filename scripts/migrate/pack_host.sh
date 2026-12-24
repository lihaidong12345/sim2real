#!/usr/bin/env bash
# 生成宿主形态迁移包（在开发机上运行）。
#
# 发起任务、缺陷检测、遥操作这些功能要在宿主上运行，不在容器里。这个包带走目标机需要的
# 全部可以复制的内容。不能复制的东西由目标机上的安装脚本重建：两套 Python 环境，以及
# WSL 里的 ROS 2、PX4 和 ego-planner。
#
# 包里有五部分：
#   source/   仓库的 git 包，含全部分支和提交历史，目标机上用它克隆出源码
#   payload/  工作区里不入库的文件，保持仓库里的相对路径：场景、数据集、证据、训练数据、
#             机器狗模型、前端构建产物、Windows 下的 COLMAP 和 Blender 等
#   images/   数据库镜像
#   python/   两套 Python 环境的依赖清单，打包时从现有环境导出
#   install_host.sh  安装脚本，和 scripts/migrate/install_host.sh 是同一个文件，
#             在目标机的 Git Bash 里运行
# 两份 .env 不在包里，由目标机生成。
#
# 用法：
#   bash scripts/migrate/pack_host.sh [--out 输出目录] [--skip-images]
#
#   --out 目录     输出位置，默认 D:\download\sim2real\migrate；没有这个目录时用 dist/（不入 git）
#   --skip-images  不带数据库镜像
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PG_IMAGE=pgvector/pgvector:pg16
VENV_CODE="$ROOT/code/.venv/Scripts/python.exe"
VENV_BACKEND="$ROOT/code/platform/backend/.venv/Scripts/python.exe"
WITH_IMAGES=1
OUT_ROOT=""

while [ $# -gt 0 ]; do
  case "$1" in
    --out) OUT_ROOT="$2" ; shift ;;
    --skip-images) WITH_IMAGES=0 ;;
    -h|--help) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ; exit 0 ;;
    *) echo "未知参数：$1（用 --help 查看用法）" >&2 ; exit 2 ;;
  esac
  shift
done
# 备份盘是本机约定的存放位置（环境搭建手册 §0.2）；换到别的机器上退回 dist/
if [ -z "$OUT_ROOT" ]; then
  if [ -d /d/download/sim2real/migrate ]; then OUT_ROOT=/d/download/sim2real/migrate; else OUT_ROOT="$ROOT/dist"; fi
fi

git -C "$ROOT" rev-parse --short HEAD >/dev/null 2>&1 || { echo "需要在 git 仓库里运行" >&2 ; exit 1 ; }
command -v uv >/dev/null 2>&1 || { echo "需要 uv 命令：用它导出两套 Python 环境的依赖清单" >&2 ; exit 1 ; }
for venv in "$VENV_CODE" "$VENV_BACKEND"; do
  [ -f "$venv" ] || { echo "找不到 $venv，无法导出依赖清单" >&2 ; exit 1 ; }
done
if [ "$WITH_IMAGES" = 1 ]; then
  command -v docker >/dev/null 2>&1 || { echo "需要 docker 命令；目标机上已有数据库镜像时可以加 --skip-images" >&2 ; exit 1 ; }
  docker info >/dev/null 2>&1 || { echo "Docker 没有运行，或当前用户没有权限" >&2 ; exit 1 ; }
  docker image inspect "$PG_IMAGE" >/dev/null 2>&1 || { echo "本机没有镜像 $PG_IMAGE" >&2 ; exit 1 ; }
fi
if [ -n "$(git -C "$ROOT" status --porcelain -- code/platform/backend/app code/platform/backend/scripts \
      code/platform/backend/alembic code/platform/backend/requirements.txt code/platform/frontend scripts)" ]; then
  echo "注意：源码目录里有未提交的修改，迁移包里的源码不含这些修改。" >&2
fi
# 目标机上不装 Node，页面靠迁移包里的前端构建产物。源码或 public/ 里有比它新的文件，说明它是旧的
FRONTEND="$ROOT/code/platform/frontend"
[ -f "$FRONTEND/dist/index.html" ] || { echo "找不到前端构建产物 $FRONTEND/dist。先在 code/platform/frontend 里运行 npm run build" >&2 ; exit 1 ; }
stale="$(find "$FRONTEND/src" "$FRONTEND/public" -type f -newer "$FRONTEND/dist/index.html" -print -quit)"
if [ -n "$stale" ]; then
  echo "前端构建产物比源码旧：${stale#"$ROOT"/} 晚于 dist/index.html。" >&2
  echo "先在 code/platform/frontend 里运行 npm run build，再打包。" >&2
  exit 1
fi

COMMIT="$(git -C "$ROOT" rev-parse --short HEAD)"
KIT="$OUT_ROOT/sim2real-host-$(date +%Y%m%d)-$COMMIT"
[ -e "$KIT" ] && { echo "已经存在：$KIT" >&2 ; exit 1 ; }
mkdir -p "$KIT/source" "$KIT/payload" "$KIT/python"
# 中途失败时不留半成品
LIST=""
cleanup() {
  status=$?
  [ -n "$LIST" ] && rm -f "$LIST"
  if [ "$status" -ne 0 ] && [ -d "$KIT" ]; then rm -rf "$KIT"; fi
}
trap cleanup EXIT

echo "==> 打包源码（git 包，含全部分支和提交历史）"
git -C "$ROOT" bundle create "$KIT/source/sim2real.bundle" --all
git -C "$ROOT" bundle verify "$KIT/source/sim2real.bundle" >/dev/null
# README.md 没有入库，目标机上要用它，单独带上
cp "$ROOT/README.md" "$KIT/source/README.md"
# 安装脚本放在包的根目录，目标机上从这里运行
cp "$ROOT/scripts/migrate/install_host.sh" "$KIT/install_host.sh"

echo "==> 复制工作区里不入库的文件"
# 只带 git 之外的文件（被忽略的，以及未入库的）。不带的几类：两套 Python 环境、前端依赖、
# 缓存、打包输出、开发工具的目录、3DGS 生成流程（暂不迁移）、两份含口令的 .env
LIST="$(mktemp)"
git -C "$ROOT" ls-files --others --ignored --exclude-standard -z | tr '\0' '\n' \
  | grep -v -E '^(code/\.venv/|code/platform/backend/\.venv/|code/platform/frontend/node_modules/|tools/smoke/node_modules/|\.codegraph/|\.archify/|\.zcode/|dist/|runs/|tools/splats/|code/platform/backend/\.env$|docker/\.env$)|(^|/)(__pycache__|\.pytest_cache|\.ruff_cache)/|\.pyc$' \
  > "$LIST"
# 迁移包会被拷到别的机器：复制之前先确认清单里没有口令文件。cacert.pem 是软件自带的公开根证书，不是口令
# （grep 没有匹配到任何一行时返回非零，这里不算出错）
leaks="$( { grep -E '(^|/)\.env$|\.(pem|key|ppk)$|(^|/)id_rsa' "$LIST" || true; } | { grep -v 'cacert\.pem$' || true; } | head -20)"
if [ -n "$leaks" ]; then
  echo "清单里出现了不该带的文件，已中止：" >&2
  echo "$leaks" >&2
  exit 1
fi
tar -C "$ROOT" --verbatim-files-from -T "$LIST" -cf - | tar -C "$KIT/payload" -xf -
FILES=$(wc -l < "$LIST")

echo "==> 导出两套 Python 环境的依赖清单"
# uv 会先在清单里写一行环境说明，这里去掉，只留依赖
uv pip freeze --python "$VENV_CODE" | grep -v '^Using Python ' > "$KIT/python/code-venv-requirements.txt"
uv pip freeze --python "$VENV_BACKEND" | grep -v '^Using Python ' > "$KIT/python/backend-venv-requirements.txt"

if [ "$WITH_IMAGES" = 1 ]; then
  echo "==> 导出数据库镜像"
  mkdir -p "$KIT/images"
  docker save -o "$KIT/images/pg.tar" "$PG_IMAGE"
fi

# 迁移包会被拷到别的机器，这里确认没有把口令文件带进去
leaks="$(cd "$KIT" && find . -type f \( -name '.env' -o -name '*.key' -o -name 'id_rsa*' -o -name '*.ppk' -o \( -name '*.pem' ! -name 'cacert.pem' \) \) | head -20)"
if [ -n "$leaks" ]; then
  echo "迁移包里出现了不该带的文件，已中止并删除这个包：" >&2
  echo "$leaks" >&2
  rm -rf "$KIT"
  exit 1
fi

# 迁移包的体积写进清单，目标机上安装脚本用它估算需要的磁盘空间
KIT_KB="$(du -sk "$KIT" | cut -f1)"
{
  echo "kit_version=2"
  echo "created=$(date +%Y-%m-%dT%H:%M:%S%z)"
  echo "source_commit=$(git -C "$ROOT" rev-parse HEAD)"
  echo "source_branch=$(git -C "$ROOT" rev-parse --abbrev-ref HEAD)"
  echo "kit_kb=$KIT_KB"
  echo "payload_files=$FILES"
  echo "python_requirements=code-venv backend-venv"
  [ "$WITH_IMAGES" = 1 ] && echo "image=$PG_IMAGE $(docker image inspect --format '{{.Id}}' "$PG_IMAGE")"
} > "$KIT/manifest.txt"

echo "==> 计算校验值"
(cd "$KIT" && find . -type f ! -name checksums.sha256 -print0 | sort -z | xargs -0 -r sha256sum > checksums.sha256)

echo
echo "迁移包已生成：$KIT"
echo "  体积：约 $(( KIT_KB / 1048576 )) GB，文件数：$(find "$KIT" -type f | wc -l)（其中不入库的文件 $FILES 个）"
echo "  两套 Python 环境和 WSL 里的软件不在包里，由安装脚本在目标机上重建"
echo "  目标机上（Git Bash 里，在这个目录下）：bash install_host.sh"
exit 0

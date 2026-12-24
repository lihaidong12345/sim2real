#!/usr/bin/env bash
# 用宿主形态迁移包安装平台（在目标机的 Git Bash 里运行）。可以重复执行：中断后重新运行，
# 或者换一个迁移包再运行一次就是升级。
#
# 按《环境搭建手册》的顺序分七步进行：
#   restore   把源码和不入库的文件（场景、数据集、证据、前端构建产物、COLMAP 和 Blender 等）还原到安装目录
#   config    生成两份配置文件（docker/.env、code/platform/backend/.env），口令随机产生
#   wslconfig 按本机内存设置 WSL 可用的内存上限（%USERPROFILE%\.wslconfig）
#   database  载入数据库镜像
#   python    按迁移包里的依赖清单重建两套 Python 环境
#   wsl       在 Ubuntu-24.04 里安装 ROS 2、Gazebo、PX4、ego-planner 和链路的其余依赖
#   check     启动平台并自检
#
# 迁移包带着的文件直接复制；两套 Python 环境和 WSL 里的软件不能复制，在目标机上重建，所以需要联网。
#
# 用法（在迁移包目录里）：
#   bash install_host.sh [--target 目录] [--from 步骤] [--skip 步骤[,步骤]] [--skip-verify] [--yes]
#     --target 目录     安装位置，默认 C:\sim2real（路径里不能有空格和中文）
#     --from 步骤      从这一步开始，前面的跳过（中断后接着做）
#     --skip 步骤      不做这些步骤。只装平台和机器狗功能、暂不要无人机链路时用 --skip wsl，
#                      以后再用 --from wsl 补上
#     --skip-verify    跳过迁移包的文件校验（包很大时校验要几分钟）
#     --yes            不再询问
#
# 需要事先装好的软件（要管理员权限或图形界面，这里不代劳）：
#   Git for Windows（提供 Git Bash）、Docker Desktop、uv。
#   WSL2 的 Ubuntu-24.04 没装时这里会尝试安装；需要管理员权限，第一次启用 WSL 后要重启一次电脑。
set -euo pipefail

SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
KIT="$SELF_DIR"
TARGET='C:\sim2real'
FROM=restore
VERIFY=1
ASSUME_YES=0
ALL_STEPS="restore config wslconfig database python wsl check"
STEPS="$ALL_STEPS"
SKIPPED=""
DISTRO=Ubuntu-24.04
WSL_USER=dev
PG_IMAGE=pgvector/pgvector:pg16
PG_CONTAINER=sim2real-postgres
PG_PORT=5434
TORCH_INDEX=https://download.pytorch.org/whl/cu126

log() { printf '\n==> %s\n' "$*"; }
die() { printf '\n安装失败：%s\n' "$*" >&2 ; exit 1 ; }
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
env_get() { sed -n "s/^$2=//p" "$1" | head -1 | tr -d '\r'; }
# manifest_get 键：读取迁移包清单里的一行
manifest_get() { sed -n "s/^$1=//p" "$KIT/manifest.txt" | head -1 | tr -d '\r'; }
# drop_step 步骤：从要执行的步骤里去掉一步
drop_step() {
  local step kept=""
  for step in $STEPS; do [ "$step" = "$1" ] || kept="$kept $step" ; done
  STEPS="${kept# }"
}
# to_wsl_path 目录：C:\x 或 /c/x → /mnt/c/x
to_wsl_path() {
  local mixed
  mixed="$(cygpath -m "$1")"
  case "$mixed" in
    [A-Za-z]:/*) printf '/mnt/%s%s' "${mixed:0:1}" "${mixed:2}" | tr 'A-Z' 'a-z' ;;
    *) die "安装位置得在盘符路径下，WSL 才能访问：$1" ;;
  esac
}
# port_in_use 端口：有程序在监听这个端口时返回 0
port_in_use() { (echo > "/dev/tcp/127.0.0.1/$1") 2>/dev/null ; }
# render 模板 输出：把模板里的占位符换成账号和口令。口令是十六进制串，不含 sed 的特殊字符
render() {
  sed -e "s|__ADMIN_USER__|$ADMIN_USER|" -e "s|__ADMIN_PASSWORD__|$ADMIN_PASSWORD|" \
      -e "s|__ADMIN_DB__|$ADMIN_DB|" -e "s|__APP_PASSWORD__|$APP_PASSWORD|" "$1" > "$2"
}
# wsl：调用 wsl.exe。关掉 Git Bash 的路径改写，否则 /mnt/c/... 这样的参数会被改写成 Windows 路径
wsl() { MSYS_NO_PATHCONV=1 wsl.exe "$@" ; }
# wsl_list：已安装的发行版名称，每行一个（wsl.exe 的输出是 UTF-16，去掉其中的空字节）
wsl_list() { wsl -l -q 2>/dev/null | tr -d '\0\r' | grep -v '^$' || true ; }
# wsl_version：发行版的 WSL 版本号（1 或 2），没有这个发行版时为空
wsl_version() {
  wsl -l -v 2>/dev/null | tr -d '\0\r' | sed 's/^[*]//' \
    | awk -v d="$DISTRO" '$1 == d { print $NF }' | head -1
}
# run_linux 脚本名：在 WSL 里以 root 运行仓库里的 scripts/linux/ 脚本
run_linux() {
  # 环境变量不会自己传进 wsl.exe：仓库在 WSL 里的路径和两个开关写在命令里带进去
  wsl -d "$DISTRO" -u root -- bash -c \
    "export SIM2REAL_ROOT='$TARGET_WSL' GIT_PROXY='${GIT_PROXY:-direct}' ROS2_MIRROR='${ROS2_MIRROR:-tuna}'; bash '$TARGET_WSL/scripts/linux/$1'" \
    || die "WSL 里的 $1 没有运行成功。排除原因后用 --from wsl 继续，这几个脚本都可以重复运行"
}

while [ $# -gt 0 ]; do
  case "$1" in
    --kit) KIT="$2" ; shift ;;
    --target) TARGET="$2" ; shift ;;
    --from) FROM="$2" ; shift ;;
    --skip)
      for s in $(echo "$2" | tr ',' ' '); do
        case " $STEPS " in *" $s "*) drop_step "$s" ;; *) die "未知步骤 $s，可选：$STEPS" ;; esac
      done
      SKIPPED="$SKIPPED $2" ; shift ;;
    --skip-verify) VERIFY=0 ;;
    --yes) ASSUME_YES=1 ;;
    -h|--help) sed -n '2,27p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ; exit 0 ;;
    *) echo "未知参数：$1（用 --help 查看用法）" >&2 ; exit 2 ;;
  esac
  shift
done

# ---------- 预检 ----------
[ -f "$KIT/manifest.txt" ] && [ -f "$KIT/source/sim2real.bundle" ] || die "请在迁移包目录里运行这个脚本，或者用 --kit 指定迁移包目录"
[ "$(uname -o 2>/dev/null)" = Msys ] || die "这个脚本在 Windows 的 Git Bash 里运行"
for step in $STEPS; do
  case " $ALL_STEPS " in *" $step "*) ;; *) die "未知步骤 $step，可选：$ALL_STEPS" ;; esac
done
case " $STEPS " in *" $FROM "*) ;; *) die "步骤 $FROM 不在要执行的步骤里（可用：$STEPS）" ;; esac
for tool in git tar sha256sum awk cygpath; do
  command -v "$tool" >/dev/null 2>&1 || die "缺少命令 $tool。请安装 Git for Windows，在 Git Bash 里运行这个脚本"
done
TARGET="$(cygpath -u "$TARGET")"
case "$TARGET" in
  *[![:ascii:]]*|*' '*) die "安装位置的路径里不能有空格和中文：$(cygpath -w "$TARGET")" ;;
esac
COMMIT="$(manifest_get source_commit)"
BRANCH="$(manifest_get source_branch)"
[ -n "$COMMIT" ] && [ -n "$BRANCH" ] || die "迁移包里的 manifest.txt 不完整"
[ -f "$KIT/source/README.md" ] || die "迁移包里缺少 source/README.md"

if [ -e "$TARGET" ] && [ ! -d "$TARGET/.git" ]; then
  if [ ! -d "$TARGET" ] || [ -n "$(ls -A "$TARGET" 2>/dev/null)" ]; then
    die "$(cygpath -w "$TARGET") 已经存在，而且不是一个仓库。换一个位置，或者先把里面的东西清走"
  fi
fi
if [ -d "$TARGET/.git" ] && [ ! -f "$TARGET/docker/compose.platform.yml" ]; then
  die "$(cygpath -w "$TARGET") 是别的仓库，不能安装到这里"
fi
parent="$(dirname "$TARGET")"
[ -d "$parent" ] || die "找不到目录 $(cygpath -w "$parent")"
# 迁移包的内容要复制一份，两套 Python 环境另占 10 GB 左右
kit_kb="$(manifest_get kit_kb)"
[ -n "$kit_kb" ] || kit_kb="$(du -sk "$KIT" | cut -f1)"
need_kb=$(( kit_kb + 14 * 1048576 ))
avail_kb="$(df -Pk "$parent" 2>/dev/null | awk 'NR == 2 { print $4 }')"
if [ -n "$avail_kb" ] && [ "$avail_kb" -lt "$need_kb" ]; then
  die "磁盘空间不够：$(cygpath -w "$parent") 下需要约 $(( need_kb / 1048576 )) GB，现在只有 $(( avail_kb / 1048576 )) GB。可以用 --target 换到空间够的盘"
fi

log "将要执行的步骤"
listed=0
for step in $STEPS; do
  [ "$step" = "$FROM" ] && listed=1
  [ "$listed" = 1 ] && echo "  $step"
done
if [ -n "${SKIPPED// /}" ]; then echo "  （跳过：$SKIPPED ）" ; fi
echo "安装位置：$(cygpath -w "$TARGET")"
echo "源码版本：$BRANCH（迁移包打包时的提交 ${COMMIT:0:8}）"
echo "两套 Python 环境和 WSL 里的软件要联网下载，第一次安装大约需要两到三个小时。"

if [ "$VERIFY" = 1 ]; then
  log "校验迁移包里的文件（包越大耗时越长，可用 --skip-verify 跳过）"
  (cd "$KIT" && sha256sum --quiet -c checksums.sha256) || die "文件校验不通过：迁移包在拷贝中损坏，请重新拷贝"
fi
ask "开始安装？" || die "已取消"

# ---------- restore ----------
step_restore() {
  log "还原源码到 $(cygpath -w "$TARGET")"
  if [ -d "$TARGET/.git" ]; then
    # 已经装过：更新到迁移包里的提交。目标机上有未提交的修改时分叉的提交时停在这里，不动它们
    dirty="$(git -C "$TARGET" status --porcelain --untracked-files=no | head -10)"
    if [ -n "$dirty" ]; then
      echo "目标机的仓库里有未提交的修改：" >&2
      echo "$dirty" >&2
      die "升级要更新工作区里的文件。请先提交或撤销这些修改，再重新运行"
    fi
    if [ -f "$TARGET/scripts/migrate/stop_host.sh" ]; then
      bash "$TARGET/scripts/migrate/stop_host.sh" || true
    fi
    git -C "$TARGET" fetch --quiet "$KIT/source/sim2real.bundle" "$BRANCH"
    [ "$(git -C "$TARGET" rev-parse --abbrev-ref HEAD)" = "$BRANCH" ] \
      || git -C "$TARGET" checkout --quiet "$BRANCH" || die "目标机上的仓库不在 $BRANCH 分支上，请先切回这个分支"
    git -C "$TARGET" merge --ff-only --quiet FETCH_HEAD \
      || die "目标机上的提交与迁移包里的分叉了。请先处理目标机上的提交，再重新运行"
    if [ "$(git -C "$TARGET" rev-parse HEAD)" != "$COMMIT" ]; then
      echo "注意：目标机的提交（$(git -C "$TARGET" rev-parse --short HEAD)）不是迁移包里的提交（${COMMIT:0:8}）。源码保持不动，不入库的文件按迁移包里的覆盖。"
    fi
  else
    mkdir -p "$TARGET"
    # 行尾设置与开发机一致（普通文本文件检出为 CRLF，.sh 和 .py 按 .gitattributes 保持 LF）；路径很长时也放行
    git clone --quiet -c core.autocrlf=true -c core.longpaths=true --branch "$BRANCH" "$KIT/source/sim2real.bundle" "$TARGET"
  fi
  # README.md 没有入库，迁移包里单独带着
  [ -f "$TARGET/README.md" ] || cp "$KIT/source/README.md" "$TARGET/README.md"
  echo "源码：分支 $BRANCH，提交 $(git -C "$TARGET" rev-parse --short HEAD)"

  log "放回不入库的文件"
  (cd "$KIT/payload" && tar -cf - .) | tar -C "$TARGET" -xf -
  echo "放回 $(find "$KIT/payload" -type f | wc -l) 个文件"
}

# ---------- config ----------
step_config() {
  log "准备配置文件（第一次生成，口令随机产生；已有的保持不变）"
  local docker_env="$TARGET/docker/.env" backend_env="$TARGET/code/platform/backend/.env"
  # 管理员账号在两份配置里必须一致：哪一份已经存在，就以它为准
  ADMIN_USER=demo
  ADMIN_DB=postgres
  ADMIN_PASSWORD=""
  APP_PASSWORD=""
  local file
  for file in "$docker_env" "$backend_env"; do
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
  [ -f "$backend_env" ] && APP_PASSWORD="$(env_get "$backend_env" SIM2REAL_PG_PASSWORD)"
  [ -n "$APP_PASSWORD" ] || APP_PASSWORD="$(random_password)"

  local template_dir="$TARGET/scripts/migrate/config"
  [ -f "$template_dir/docker.env.template" ] && [ -f "$template_dir/backend.env.template" ] \
    || die "找不到配置模板 $template_dir"
  [ -f "$docker_env" ] || { render "$template_dir/docker.env.template" "$docker_env" ; echo "已生成 $(cygpath -w "$docker_env")" ; }
  [ -f "$backend_env" ] || { render "$template_dir/backend.env.template" "$backend_env" ; echo "已生成 $(cygpath -w "$backend_env")" ; }
  echo "AI 对话和视觉分析是可选功能：要用的话，在 $(cygpath -w "$backend_env") 里填写 SIM2REAL_GLM_API_KEY"
}

# ---------- wslconfig ----------
step_wslconfig() {
  local wslconfig total mem build
  wslconfig="$(cygpath -u "$USERPROFILE")/.wslconfig"
  if [ -f "$wslconfig" ]; then
    echo "已有 $wslconfig，保持不变。WSL 可用的内存以这个文件里的设置为准"
    return 0
  fi
  # 上限取本机内存的一半：ROS 2、Gazebo、PX4 和 Docker Desktop 的虚拟机共用这个上限，另一半留给 Windows
  total="$(powershell.exe -NoProfile -Command '[math]::Round((Get-CimInstance Win32_ComputerSystem).TotalPhysicalMemory / 1GB)' 2>/dev/null | tr -d '\r\n ')"
  case "$total" in ''|*[!0-9]*) die "取不到本机内存的大小。请手动创建 $wslconfig（参考《环境搭建手册》§4.1），再用 --from database 继续" ;; esac
  mem=$(( total / 2 ))
  [ "$mem" -ge 4 ] || mem=4
  printf '[wsl2]\r\n# 无人机链路（SITL 联调）需要镜像网络\r\nnetworkingMode=mirrored\r\n# WSL 可用的内存上限\r\nmemory=%sGB\r\n' "$mem" > "$wslconfig"
  echo "已生成 $wslconfig：WSL 最多使用 ${mem} GB 内存（本机共 ${total} GB）"
  # 这个文件在 WSL 虚拟机启动时读取，所以要重启一次 WSL
  wsl --shutdown >/dev/null 2>&1 || true
  build="$(cmd.exe /c ver 2>/dev/null | tr -d '\r' | grep -o -E '[0-9]+\.[0-9]+\.[0-9]+\.[0-9]+' | head -1 | cut -d. -f3)"
  if [ -n "$build" ] && [ "$((10#$build))" -lt 22621 ]; then
    echo "注意：镜像网络需要 Windows 11 22H2 或更新的版本。这台机器上 WSL 会退回普通网络，无人机链路的表现可能与开发机不同"
  fi
}

# ---------- database ----------
step_database() {
  local want have waited=0
  command -v docker >/dev/null 2>&1 || die "没有安装 Docker Desktop。安装并启动它，再用 --from database 继续"
  # 上一步重启过 WSL 时，Docker Desktop 要几十秒才恢复
  until docker info >/dev/null 2>&1; do
    [ "$waited" -lt 60 ] || die "Docker 没有运行。请启动 Docker Desktop，等它就绪后用 --from database 继续"
    sleep 2
    waited=$(( waited + 2 ))
  done
  docker compose version >/dev/null 2>&1 || die "缺少 docker compose 插件"
  log "载入数据库镜像"
  if [ -f "$KIT/images/pg.tar" ]; then docker load -i "$KIT/images/pg.tar"; fi
  # 清单里这一行是：image=名称 镜像编号
  want="$(manifest_get image | awk '{ print $2 }')"
  have="$(docker image inspect --format '{{.Id}}' "$PG_IMAGE" 2>/dev/null || true)"
  [ -n "$have" ] || die "本机没有数据库镜像 $PG_IMAGE，迁移包里也没有带。打包时不要加 --skip-images"
  if [ -n "$want" ] && [ "$want" != "$have" ]; then
    die "载入的数据库镜像与迁移包里记录的不一致，请重新拷贝迁移包"
  fi
  if port_in_use "$PG_PORT" \
     && ! docker ps --filter "name=^/${PG_CONTAINER}$" --format '{{.Ports}}' | grep -q ":$PG_PORT->"; then
    die "端口 $PG_PORT 已经被其他程序占用"
  fi
}

# ---------- python ----------
step_python() {
  local name dir venv py reqs torch_reqs rest_reqs uv_cache
  command -v uv >/dev/null 2>&1 || die "没有安装 uv。安装后重新打开 Git Bash，再用 --from python 继续：winget install astral-sh.uv"
  echo "uv $(uv --version | cut -d' ' -f2)"
  # torch 的 CUDA 版本只在 PyTorch 自己的索引里，其余依赖走 PyPI 镜像。两个索引不混用：uv 只在第一个
  # 有这个包的索引里找版本，混用的话普通包会被卡在 PyTorch 的索引上。两个地址可以用环境变量更换
  local pypi_index="${UV_DEFAULT_INDEX:-https://pypi.tuna.tsinghua.edu.cn/simple}"
  local torch_index="${UV_INDEX:-$TORCH_INDEX}"
  # uv 的缓存缺省在系统盘，装完这两套环境约 9 GB。改放到安装目录里，和环境在同一块盘上：uv 装包用硬链接，
  # 缓存不另占空间，装完就删；中途失败时留着，用 --from python 接着装不用重新下载。runs/ 不入 git。
  # 环境变量 UV_CACHE_DIR 指定了缓存位置时不改它，装完也不删
  if [ -n "${UV_CACHE_DIR:-}" ]; then
    uv_cache="$UV_CACHE_DIR"
  else
    uv_cache="$TARGET/runs/uv-cache"
    echo "下载缓存：$(cygpath -w "$uv_cache")（装完自动删除；中途失败时留着，接着装不用重新下载）"
  fi
  for pair in "code:$TARGET/code" "backend:$TARGET/code/platform/backend"; do
    name="${pair%%:*}"
    dir="${pair#*:}"
    venv="$dir/.venv"
    py="$venv/Scripts/python.exe"
    reqs="$KIT/python/$name-venv-requirements.txt"
    log "重建 $name 的 Python 环境（$(cygpath -w "$venv")）"
    # 没有 Python 3.11 时 uv 会下载一份，需要能访问 GitHub
    [ -f "$py" ] || (cd "$dir" && uv venv --cache-dir "$uv_cache" --python 3.11 .venv) \
      || die "创建 Python 3.11 环境没有成功。下载 Python 需要访问 GitHub，连不上时按 uv 的文档设置 UV_PYTHON_INSTALL_MIRROR，再重试"
    torch_reqs="$(mktemp)"
    rest_reqs="$(mktemp)"
    # （grep 没有选中任何一行时返回非零，这里不算出错）
    grep -i -E '^(torch|torchvision)==' "$reqs" > "$torch_reqs" || true
    grep -v -i -E '^(torch|torchvision)==' "$reqs" > "$rest_reqs" || true
    if [ -s "$torch_reqs" ]; then
      # 只装 torch 和 torchvision 本身，不带依赖：PyTorch 的索引对一部分依赖（如 pillow）只给出 PyPI 官方
      # 文件服务器的链接，这个地址不一定连得上。这些依赖在下面的清单里都有，随后从镜像装齐
      uv pip install --python "$py" --cache-dir "$uv_cache" --no-deps --default-index "$torch_index" -r "$torch_reqs" \
        || die "$name 环境里的 torch 没有装上（来源 $torch_index）。网络恢复后用 --from python 继续"
    fi
    uv pip install --python "$py" --cache-dir "$uv_cache" --default-index "$pypi_index" -r "$rest_reqs" \
      || die "$name 的依赖没有装齐（来源 $pypi_index）。网络恢复后用 --from python 继续"
    rm -f "$torch_reqs" "$rest_reqs"
  done
  log "检查两个环境里的关键模块"
  "$TARGET/code/.venv/Scripts/python.exe" -c \
    "import gymnasium, mujoco, onnxruntime, open3d, stable_baselines3, torch; print('code 环境：torch', torch.__version__, '| CUDA 可用：', torch.cuda.is_available())"
  "$TARGET/code/platform/backend/.venv/Scripts/python.exe" -c \
    "import coacd, cv2, fastapi, psutil, py7zr, pyulog, torch, torchvision, trimesh, ultralytics, uvicorn; print('backend 环境：torch', torch.__version__, '| CUDA 可用：', torch.cuda.is_available())"
  # 只删这一步自己建的缓存。删不掉多半是杀毒软件还在读里面的文件，不影响使用，不当作安装失败
  if [ -z "${UV_CACHE_DIR:-}" ] && [ -d "$uv_cache" ] && ! rm -rf "$uv_cache" 2>/dev/null; then
    echo "注意：下载缓存 $(cygpath -w "$uv_cache") 没有删掉，可以稍后手动删除"
  fi
}

# ---------- wsl ----------
step_wsl() {
  local fresh
  TARGET_WSL="$(to_wsl_path "$TARGET")"
  log "准备 WSL 里的 $DISTRO"
  command -v wsl.exe >/dev/null 2>&1 || die "这台机器上没有 WSL（需要 Windows 10 2004 或更新的 64 位版本）"
  if ! wsl_list | grep -qx "$DISTRO"; then
    echo "安装发行版 $DISTRO"
    wsl --install -d "$DISTRO" --no-launch </dev/null || true
    wsl_list | grep -qx "$DISTRO" \
      || die "没有装上 $DISTRO。请在管理员 PowerShell 里执行：wsl --install -d $DISTRO --no-launch，重启电脑后用 --from wsl 继续"
  fi
  [ "$(wsl_version)" = 2 ] || die "$DISTRO 不是 WSL2。执行 wsl --set-version $DISTRO 2，完成后用 --from wsl 继续"
  # 第一次启用 WSL 之后要重启电脑才能使用
  wsl -d "$DISTRO" -u root -- echo ok 2>/dev/null \
    || die "WSL 还不能使用。刚启用 WSL 的机器需要先重启电脑，重启后用 --from wsl 继续"

  # 010 在新装的发行版里建立 dev 用户并写 /etc/wsl.conf，发行版重启之后这些设置才生效
  fresh=1
  wsl -d "$DISTRO" -u root -- id "$WSL_USER" >/dev/null 2>&1 && fresh=0
  log "系统基础（010）"
  run_linux 010-wsl-setup.sh
  [ "$fresh" = 0 ] || wsl --terminate "$DISTRO" >/dev/null 2>&1 || true
  log "ROS 2 Jazzy 和 Gazebo（020，约 20 分钟）"
  run_linux 020-ros2-jazzy.sh
  log "PX4 SITL（030，克隆和编译约 40 分钟）"
  run_linux 030-px4.sh
  log "链路的其余依赖：CycloneDDS、mavsdk、px4_msgs、ego-planner、平台 overlay（040，约 15 分钟）"
  run_linux 040-chain-deps.sh
}

# ---------- check ----------
step_check() {
  local ok=0 wsl_out
  log "启动平台"
  bash "$TARGET/scripts/migrate/start_host.sh" || die "平台没有启动成功，原因见上面的输出"
  log "自检"
  # check_item 名称 命令...：命令执行成功记为正常
  check_item() {
    local name="$1"
    shift
    if "$@" >/dev/null 2>&1; then printf '  %-40s 正常\n' "$name"
    else printf '  %-40s 失败\n' "$name" ; ok=1 ; fi
  }
  check_item "源码与迁移包里的提交一致" git -C "$TARGET" merge-base --is-ancestor "$COMMIT" HEAD
  check_item "前端构建产物" test -f "$TARGET/code/platform/frontend/dist/index.html"
  check_item "COLMAP" test -f "$TARGET/tools/bin/colmap.exe"
  check_item "Blender" bash -c 'ls "$1"/tools/bin/blender-*/blender.exe >/dev/null 2>&1' _ "$TARGET"
  check_item "巡检和建图的策略包" test -f "$TARGET/code/platform/backend/app/runners/assets/m4_platform/runs/m4_vel_b2_v1/policy.npz"
  check_item "缺陷检测的权重" bash -c 'ls -d "$1"/code/yolo/runs/*/weights/best.pt >/dev/null 2>&1' _ "$TARGET"
  if [[ " $SKIPPED " == *" wsl "* ]]; then
    echo "  WSL 里的软件                        没有检查（跳过了 wsl 步骤）"
  else
    # WSL 里的各项。仓库在 WSL 里的路径作为第一个参数传进去；这里只查看文件和版本，不启动仿真
    wsl_out="$(wsl -d "$DISTRO" -u "$WSL_USER" -- bash -s -- "$(to_wsl_path "$TARGET")" 2>/dev/null <<'EOF' | tr -d '\r'
set +u
source /opt/ros/jazzy/setup.bash 2>/dev/null
source "$HOME/sim2real/ros2_ws/install/setup.bash" 2>/dev/null
source "$HOME/sim2real/platform_ws/install/setup.bash" 2>/dev/null
wrap="$1/code/platform/backend/scripts/alpha_wrap_cli"
report() { if [ -n "$2" ]; then echo "$1=0"; else echo "$1=1"; fi ; }
report wsl_user "$(id -un)"
report gazebo "$(gz sim --version 2>/dev/null | head -1)"
report px4 "$([ -x "$HOME/sim2real/third_party/PX4-Autopilot/build/px4_sitl_default/bin/px4" ] && echo yes)"
report cyclonedds "$(ros2 pkg prefix rmw_cyclonedds_cpp 2>/dev/null)"
report px4_msgs "$(ros2 pkg prefix px4_msgs 2>/dev/null)"
report overlay "$(ros2 pkg prefix ego_planner 2>/dev/null | grep platform_ws)"
report mavsdk "$(python3 -c 'import mavsdk' 2>/dev/null && echo yes)"
report alpha_wrap "$([ -x "$wrap" ] && [ "$(ldd "$wrap" 2>/dev/null | grep -c 'not found')" = 0 ] && echo yes)"
EOF
  )"
    # wsl_check 名称 键：WSL 里对应的一项是否正常
    wsl_check() {
      case "$wsl_out" in
        *"$2=0"*) printf '  %-40s 正常\n' "$1" ;;
        *) printf '  %-40s 失败\n' "$1" ; ok=1 ;;
      esac
    }
    wsl_check "WSL 发行版里的 $WSL_USER 用户" wsl_user
    wsl_check "Gazebo" gazebo
    wsl_check "PX4 SITL 构建产物" px4
    wsl_check "CycloneDDS 通信中间件" cyclonedds
    wsl_check "px4_msgs 消息包" px4_msgs
    wsl_check "ego-planner 平台 overlay" overlay
    wsl_check "mavsdk" mavsdk
    wsl_check "CGAL alpha wrap 工具" alpha_wrap
  fi

  echo
  if [ "$ok" = 0 ]; then
    echo "安装完成，平台正在运行。打开：http://127.0.0.1:8421"
  else
    echo "自检没有全部通过。标为失败的项按《环境搭建手册》对应的小节处理后，用 --from check 重新自检。"
  fi
  echo "日志：$(cygpath -w "$TARGET/runs/host/backend.log")"
  echo "停止：bash scripts/migrate/stop_host.sh     启动：bash scripts/migrate/start_host.sh"
  echo "下面这些功能会启动仿真或训练，需要按《环境搭建手册》§9 的验收清单手动验证："
  echo "  MAVSDK 连接、M4 训练链、M4F 故障注入、场景 3D 预览、从页面发起任务、缺陷检测"
  echo "  机器狗遥操作、巡检和 3D 建图"
  [ "$ok" = 0 ] || exit 1
}

# 从 FROM 这一步开始执行，前面的跳过
started=0
for step in $STEPS; do
  [ "$step" = "$FROM" ] && started=1
  [ "$started" = 1 ] && "step_$step"
done

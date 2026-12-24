#!/usr/bin/env bash
# 036-batch-fix-submodules.sh — 按 pinned SHA 批量修复浅克隆子模块
# 用法：bash 036-batch-fix-submodules.sh（在 PX4-Autopilot 内，普通用户）
set -uo pipefail
cd "${1:-$HOME/sim2real/third_party/PX4-Autopilot}"

# 与 030-px4.sh 同一个开关：GIT_PROXY=ghfast 时 git 命令多带一个 -c，把 github.com 的地址改写成
# ghfast.top 的中转地址。只挂在当次命令上，不写任何 git 配置文件。留空等同 direct，其他取值报错。
# 直连不通：GIT_PROXY=ghfast bash 036-batch-fix-submodules.sh
case "${GIT_PROXY:-direct}" in
  direct|ghfast) ;;
  *) echo "FATAL: GIT_PROXY 只认 ghfast 或 direct，当前是 '${GIT_PROXY}'"; exit 1 ;;
esac
PROXY_OPT=""
if [ "${GIT_PROXY:-direct}" = "ghfast" ]; then
  PROXY_OPT="-c url.https://ghfast.top/https://github.com/.insteadOf=https://github.com/"
fi

PATHS=$(git submodule status --recursive 2>/dev/null | awk '$1 ~ /^\+/ {print $2}')
for p in $PATHS; do
  sha=$(git ls-tree HEAD "$p" | awk '{print $3}')
  echo "== $p @ $sha"
  if [ -z "$sha" ]; then echo "   skip（无 pinned sha）"; continue; fi
  (
    cd "$p" || exit 1
    GIT_CONFIG_GLOBAL=/dev/null git $PROXY_OPT fetch origin "$sha" 2>/dev/null \
      || git $PROXY_OPT fetch origin "$sha" 2>/dev/null \
      || GIT_CONFIG_GLOBAL=/dev/null git $PROXY_OPT fetch --unshallow origin 2>/dev/null \
      || git $PROXY_OPT fetch --unshallow origin 2>/dev/null
    git checkout -q "$sha"
  ) && echo "   ok" || echo "   FAIL"
done

echo "== 复检 =="
git submodule status --recursive | grep -E '^\+|^-' || echo "ALL_MATCHED"

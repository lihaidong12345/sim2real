#!/usr/bin/env bash
# 035-fix-px4-submodules.sh — PX4 子模块自愈（浅克隆缺失 pinned commit / 半克隆损坏）
# 背景：主仓 --depth 1 浅克隆使子模块同样浅，pinned commit 缺失时报
#   "Fetched in submodule path 'X', but it did not contain <sha>"
# 半克隆损坏时报 "Unable to find current revision in submodule path 'X'"
# 本脚本循环：修复失败项（按 SHA 补拉）→ 重跑 submodule update，直到全部就绪
# 用法：bash 035-fix-px4-submodules.sh（在 PX4-Autopilot 内，普通用户）
#       直连不通：GIT_PROXY=ghfast bash 035-fix-px4-submodules.sh
set -uo pipefail
cd "${1:-$HOME/sim2real/third_party/PX4-Autopilot}"
# 与 030-px4.sh 同一个开关：GIT_PROXY=ghfast 时 git 命令多带一个 -c，把 github.com 的地址改写成
# ghfast.top 的中转地址。只挂在当次命令上，不写任何 git 配置文件。留空等同 direct，其他取值报错。
case "${GIT_PROXY:-direct}" in
  direct|ghfast) ;;
  *) echo "FATAL: GIT_PROXY 只认 ghfast 或 direct，当前是 '${GIT_PROXY}'"; exit 1 ;;
esac
PROXY_OPT=""
if [ "${GIT_PROXY:-direct}" = "ghfast" ]; then
  PROXY_OPT="-c url.https://ghfast.top/https://github.com/.insteadOf=https://github.com/"
fi

for ROUND in 1 2 3 4 5 6 7 8; do
  echo "===== round $ROUND ====="
  if timeout 850 git $PROXY_OPT submodule update --init --recursive > /tmp/submod-$ROUND.log 2>&1; then
    echo "ALL_SUBMODULES_OK"; exit 0
  fi
  # 失败类型1：缺 pinned commit → 按补拉（先屏蔽个人 git 配置直连，再带上个人配置重试；
  # GIT_PROXY=ghfast 时两种都走代理）
  grep -E "did not contain [0-9a-f]{40}" /tmp/submod-$ROUND.log | while IFS= read -r line; do
    path=$(echo "$line" | sed -E "s/.*submodule path '([^']+)'.*/\1/")
    sha=$(echo "$line" | grep -oE "[0-9a-f]{40}")
    if [ -n "$path" ] && [ -n "$sha" ]; then
      echo ">> 修复缺提交：$path @ $sha"
      (cd "$path" 2>/dev/null || exit 0
       GIT_CONFIG_GLOBAL=/dev/null git $PROXY_OPT fetch origin "$sha" 2>/dev/null \
         || git $PROXY_OPT fetch origin "$sha" 2>/dev/null \
         || GIT_CONFIG_GLOBAL=/dev/null git $PROXY_OPT fetch --unshallow origin 2>/dev/null \
         || git $PROXY_OPT fetch --unshallow origin 2>/dev/null
       git checkout -q "$sha" && echo "   ok: $path")
    fi
  done
  # 失败类型2：半克隆损坏 → 删除重来
  grep -E "Unable to find current revision in submodule path '([^']+)'" /tmp/submod-$ROUND.log | while IFS= read -r line; do
    path=$(echo "$line" | sed -E "s/.*submodule path '([^']+)'.*/\1/")
    if [ -n "$path" ] && [ -d "$path" ]; then
      echo ">> 删除损坏半克隆：$path"; rm -rf "$path"
    fi
  done
done
echo "SUBMODULE_FIX_INCOMPLETE——请检查网络后重跑"; exit 1

#!/usr/bin/env bash
# 开源公开仓库快照导出。
#
# 用法（仓库任意位置运行均可）:
#   bash scripts/release/export_public.sh [提交] [目标目录]
#     提交   默认 HEAD。导出「已提交」内容——在途未提交的修改不会进入快照。
#     目标   默认 dist/sim2real-public（dist/ 不入 git）。目录必须不存在，防误覆盖。
#
# 发布范围（与 README、LICENSE 配套）:
#   code/  tools/  scripts/  docker/  datasets/（仅跟踪的说明文档）
#   规划/  六份手册（环境搭建/平台操作/场景素材/Docker迁移/Real2Sim拍摄/网关SDK字段）
#   根目录 README.md LICENSE .gitignore .gitattributes ruff.toml .githooks/
# 明确不带: docs/ 资料/ .scratch/ assets/ 规划/ 其余内部文档，以及一切未跟踪或
# 被忽略的文件（git archive 只导出已跟踪内容，Replica 派生网格已解除跟踪）。
set -euo pipefail
cd "$(dirname "$0")/../.."

REF="${1:-HEAD}"
DEST="${2:-dist/sim2real-public}"

PLAN_DOCS=(
  "规划/环境搭建手册.md"
  "规划/平台操作手册.md"
  "规划/场景素材准备指南.md"
  "规划/Docker迁移手册.md"
  "规划/Real2Sim拍摄指南.md"
  "规划/机器狗网关SDK字段对照.md"
)
ROOT_FILES=(README.md LICENSE .gitignore .gitattributes ruff.toml .githooks)

if [ -e "$DEST" ]; then
  echo "目标目录已存在：$DEST（先删除它，或换一个目标目录）" >&2
  exit 1
fi
if ! git rev-parse --verify "$REF" >/dev/null 2>&1; then
  echo "提交不存在：$REF" >&2
  exit 1
fi

mkdir -p "$DEST"
pathspecs=(code tools scripts docker datasets "${PLAN_DOCS[@]}" "${ROOT_FILES[@]}")
git archive "$REF" -- "${pathspecs[@]}" | tar -x -C "$DEST"

# ---- 自检:不该出现在公开快照里的东西，一律视为失败并清掉目标目录 ----
fail=0
for p in \
  "code/m3/assets/replica_office_0/meshes" \
  "code/sim_scene/models/replica_office_0/meshes" \
  "code/m3/assets/replica_office_0/process_report.json" \
  "docs" "资料" ".scratch" "assets" "CONTEXT.md" "测试问题"; do
  if [ -e "$DEST/$p" ]; then
    echo "[自检失败] 不该出现在快照里: $p" >&2
    fail=1
  fi
done

# 泄漏自检用 python 实现:本机的 grep 是带 --ignore-files 的 ugrep 包装,行为随上下文漂移
PY=python
command -v "$PY" >/dev/null 2>&1 || PY=py
if ! command -v "$PY" >/dev/null 2>&1; then
  echo "自检需要 python(导出只在开发机运行)" >&2
  exit 1
fi
"$PY" - "$DEST" <<'AUDIT' || fail=1
import re, sys
from pathlib import Path
dest = Path(sys.argv[1])
# 字面量分段拼装:脚本自己也会随 scripts/ 进快照,注释里也不能写完整形态
# 第二个模式是裸 POSIX 形态,同时盖住带 C:/ 与 /mnt/c/ 前缀的两种写法
pats = ['C:\\Users\\Ad' 'min', '/Users/Ad' 'min', 'DESKTOP-4LS6II' 'E']
rx = re.compile('|'.join(re.escape(p) for p in pats), re.IGNORECASE)
bad = []
for p in dest.rglob('*'):
    if p.is_file() and p.stat().st_size <= 2_000_000:
        try:
            t = p.read_text(encoding='utf-8', errors='ignore')
        except OSError:
            continue
        if rx.search(t):
            bad.append(str(p))
if bad:
    print('[自检失败] 快照里有本机路径/机器名:', file=sys.stderr)
    print('\n'.join(bad), file=sys.stderr)
    sys.exit(1)
AUDIT

bad_env=$(find "$DEST" -name '.env*' -not -name '.env.example' -not -name '*.template' -not -name '*.env.template' 2>/dev/null | head -5)
if [ -n "$bad_env" ]; then
  echo "[自检失败] 快照里有非模板 .env 文件:" >&2
  echo "$bad_env" >&2
  fail=1
fi

plan_count=$(find "$DEST/规划" -name '*.md' -maxdepth 1 2>/dev/null | wc -l)
if [ "$plan_count" != "6" ]; then
  echo "[自检失败] 规划/ 应有 6 份手册，实际 $plan_count 份" >&2
  fail=1
fi

if [ "$fail" != 0 ]; then
  rm -rf "$DEST"
  echo "自检未通过，已删除不干净的快照: $DEST" >&2
  exit 1
fi

files=$(find "$DEST" -type f | wc -l)
size=$(du -sh "$DEST" | cut -f1)
echo "导出完成：$DEST（$files 个文件，$size）"
echo ""
echo "后续步骤:"
echo "  1. cd \"$DEST\" && git init -b main && git add -A && git commit -m \"初始开源快照\""
echo "  2. 在 GitHub 建公开仓库后: git remote add origin <url> && git push -u origin main"
echo "  3. 以后更新发布: 删除本目录重新导出，再同步到公开仓库（或改用增量维护）。"

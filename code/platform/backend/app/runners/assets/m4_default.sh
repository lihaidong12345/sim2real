#!/usr/bin/env bash
# M4 一键闭环：冒烟 → 训练 → 通过率对比评估 → Mock 网关闭环演示 → 证据归档
# scripts/win/run_m4.ps1（v1，Windows 原生）的 Linux 宿主版：步骤、参数、产物目录逐一对应。
# 放在平台自持目录下，v1 的 scripts/ 目录保持零改动；被调用的 v1 脚本（code/m4/）原样复用。
# 渲染后端由运行环境决定：无显示器的服务器上先 export MUJOCO_GL=egl。
# 用法: bash m4_default.sh [-SkipTrain] [-Steps 4000000] [-Workers 8] [-EvidenceName m4_dog_v1]
set -u
export PYTHONIOENCODING=utf-8
export M4_GATEWAY_PORT=8420

SKIP_TRAIN=0
STEPS=4000000
WORKERS=8
EVIDENCE=m4_dog_v1
while [ $# -gt 0 ]; do
  case "$1" in
    -SkipTrain)    SKIP_TRAIN=1; shift ;;
    -Steps)        STEPS="$2"; shift 2 ;;
    -Workers)      WORKERS="$2"; shift 2 ;;
    -EvidenceName) EVIDENCE="$2"; shift 2 ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

# assets/m4_default.sh → 上溯六级 = 仓库根
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../../.." && pwd)"
PY="$ROOT/code/.venv/bin/python"
M4="$ROOT/code/m4"
EV="$ROOT/.scratch/evidence/$EVIDENCE"
if [ ! -f "$PY" ]; then
  echo "venv python 不存在: $PY" >&2
  exit 1
fi
mkdir -p "$EV/smoke" "$EV/train" "$EV/eval" "$EV/gateway"
cd "$M4" || exit 1
START_S=$SECONDS

step() { printf '\n========== [%s] %s ==========\n' "$1" "$(date +%H:%M:%S)"; }

# ---- 1. 冒烟 ----
step "1/5 B2 资产冒烟"
if ! "$PY" smoke_b2.py; then
  echo "冒烟失败" >&2
  exit 1
fi
cp -f smoke_b2_curve.png smoke_b2_snapshot.png "$EV/smoke/" || { echo "归档冒烟产物失败" >&2; exit 1; }

# ---- 2. 训练（可跳过复用）----
step "2/5 PPO 训练"
if [ "$SKIP_TRAIN" = 1 ] && [ -f "$M4/runs/m4_ppo_v1/model.zip" ]; then
  echo "跳过训练，复用 runs/m4_ppo_v1"
else
  "$PY" train_ppo.py --steps "$STEPS" --workers "$WORKERS" --out runs/m4_ppo_v1 2>&1 | tee "$EV/train/train_log.txt"
  if [ "${PIPESTATUS[0]}" -ne 0 ]; then
    echo "训练失败" >&2
    exit 1
  fi
fi
# PowerShell 版点名拷贝的四个文件缺一个即中止；monitor_*.csv 是通配，没有匹配时静默
for name in progress.csv train_meta.json policy.npz policy_manifest.json; do
  cp -f "runs/m4_ppo_v1/$name" "$EV/train/" || { echo "归档训练产物失败: $name" >&2; exit 1; }
done
for f in runs/m4_ppo_v1/monitor_*.csv; do
  [ -f "$f" ] && cp -f "$f" "$EV/train/"
done

# ---- 3. 通过率对比评估 ----
step "3/5 训练前后通过率对比"
if ! "$PY" eval_passrate.py --model runs/m4_ppo_v1 --out "$EV/eval"; then
  echo "评估失败" >&2
  exit 1
fi

# ---- 4. Mock 网关闭环演示 ----
step "4/5 Mock 网关闭环（策略下发→模拟执行→数据回流）"
"$PY" gateway.py 8420 > "$EV/gateway/gateway_stdout.log" 2> "$EV/gateway/gateway_stderr.log" &
GW_PID=$!
trap 'kill "$GW_PID" 2>/dev/null; wait "$GW_PID" 2>/dev/null' EXIT  # 无论演示成败都收掉网关
sleep 8
demo_rc=0
"$PY" gateway_demo.py --policy runs/m4_ppo_v1/policy.npz --name m4_ppo_v1 \
  --feature mixed --cmd-vx 0.6 --duration 20 --rt 2 --out "$EV/gateway" || demo_rc=$?
if [ "$demo_rc" -ne 0 ]; then
  echo "警告：网关演示未达成 success（rc=$demo_rc），证据保留继续" >&2
fi

# ---- 5. 汇总 ----
step "5/5 归档完成"
elapsed=$((SECONDS - START_S))
echo "证据目录: $EV"
echo "总耗时: $((elapsed / 60)).$(((elapsed % 60) * 10) / 60) min"
find "$EV" -type f -printf '%s\t%P\n' | sort -t "$(printf '\t')" -k2 | awk -F '\t' '{printf "%10.1f  %s\n", $1 / 1024, $2}'
mode=训练
[ "$SKIP_TRAIN" = 1 ] && mode=训练/复用
echo
echo "M4 闭环完成（$mode / 评估 / 网关演示证据见 $EV）"

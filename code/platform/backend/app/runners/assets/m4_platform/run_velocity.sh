#!/usr/bin/env bash
# M4 velocity 训练闭环（票据 22）：训练 → 指令扫描评估 → 自持网关副本三维指令闭环 → 证据归档
# 本文件是 run_velocity.ps1 的 Linux 宿主版：步骤、参数名、产物目录与 PowerShell 版逐一对应。
# 执行形态同样是 uvicorn → bash（本脚本）→ python，中间留一层包装，与 Windows 上经 PowerShell
# 的层级相同。渲染后端由运行环境决定：无显示器的服务器上先 export MUJOCO_GL=egl。
# 用法: bash run_velocity.sh -Robot b2 -Steps 2000000 [-Workers 8] [-SkipTrain] [-EvidenceName m4_vel_b2] [-Seed 0] [-CfgB64 <base64>]
set -u
export PYTHONIOENCODING=utf-8

ROBOT=b2
STEPS=2000000
WORKERS=8
SKIP_TRAIN=0
EVIDENCE=m4_vel_b2
SEED=0
CFG_B64=""
while [ $# -gt 0 ]; do
  case "$1" in
    -Robot)        ROBOT="$2"; shift 2 ;;
    -Steps)        STEPS="$2"; shift 2 ;;
    -Workers)      WORKERS="$2"; shift 2 ;;
    -EvidenceName) EVIDENCE="$2"; shift 2 ;;
    -Seed)         SEED="$2"; shift 2 ;;
    -CfgB64)       CFG_B64="$2"; shift 2 ;;
    -SkipTrain)    SKIP_TRAIN=1; shift ;;
    *) echo "未知参数: $1" >&2; exit 2 ;;
  esac
done

# 从包目录向上找仓库根（含 code/.venv）
PKG="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$PKG"
while [ "$ROOT" != "/" ] && [ ! -f "$ROOT/code/.venv/bin/python" ]; do
  ROOT="$(dirname "$ROOT")"
done
PY="$ROOT/code/.venv/bin/python"
if [ ! -f "$PY" ]; then
  echo "未找到仓库根（code/.venv 缺失）或 venv python 不存在: $PY" >&2
  exit 1
fi

RUN_DIR="$PKG/runs/m4_vel_${ROBOT}_v1"
EV="$ROOT/.scratch/evidence/$EVIDENCE"
mkdir -p "$EV/train" "$EV/eval" "$EV/gateway"
START_S=$SECONDS

step() { printf '\n========== [%s] %s ==========\n' "$1" "$(date +%H:%M:%S)"; }

# ---- 1. 训练 ----
step "1/3 PPO 训练（velocity 指令化 · seed=$SEED）"
if [ "$SKIP_TRAIN" = 1 ] && [ -f "$RUN_DIR/policy.npz" ]; then
  echo "跳过训练，复用 $RUN_DIR"
else
  # 票 111：CfgB64（base64 JSON，无空格无引号）→ train_velocity.py --cfg-b64（feature_probs/reward/dr/learning_rate）
  train_args=(--robot "$ROBOT" --steps "$STEPS" --workers "$WORKERS" --seed "$SEED" --out "$RUN_DIR")
  if [ -n "$CFG_B64" ]; then
    train_args+=(--cfg-b64 "$CFG_B64")
  fi
  "$PY" "$PKG/train_velocity.py" "${train_args[@]}" 2>&1 | tee "$EV/train/train_log.txt"
  if [ "${PIPESTATUS[0]}" -ne 0 ]; then
    echo "训练失败" >&2
    exit 1
  fi
  for name in progress.csv train_meta.json policy.npz policy_manifest.json; do
    [ -f "$RUN_DIR/$name" ] && cp -f "$RUN_DIR/$name" "$EV/train/"
  done
fi
for f in "$RUN_DIR"/monitor_*.csv; do
  [ -f "$f" ] && cp -f "$f" "$EV/train/"
done

# ---- 2. 指令扫描评估 ----
step "2/3 指令扫描评估（27 格网格 + 低摩擦档 + 窄梁）"
if ! "$PY" "$PKG/eval_command_sweep.py" --robot "$ROBOT" --policy "$RUN_DIR/policy.npz" --out "$EV/eval"; then
  echo "评估失败" >&2
  exit 1
fi

# ---- 3. Mock 网关闭环（自持副本，三维指令下发验证）----
step "3/3 Mock 网关闭环（自持副本 · 三维指令）"
"$PY" "$PKG/gateway_velocity.py" 8420 --robot "$ROBOT" \
  > "$EV/gateway/gateway_stdout.log" 2> "$EV/gateway/gateway_stderr.log" &
GW_PID=$!
trap 'kill "$GW_PID" 2>/dev/null; wait "$GW_PID" 2>/dev/null' EXIT  # 无论演示成败都收掉网关
sleep 8
demo_rc=0
"$PY" "$PKG/gateway_client_demo.py" --policy "$RUN_DIR/policy.npz" --name "m4_vel_${ROBOT}_v1" \
  --feature flat --cmd-vx 0.6 --cmd-vy 0.15 --cmd-wyaw -0.3 --duration 12 --rt 2 --port 8420 \
  --out "$EV/gateway" || demo_rc=$?
if [ "$demo_rc" -ne 0 ]; then
  echo "警告：网关演示未达成 success（rc=$demo_rc），证据保留继续" >&2
fi

# ---- 汇总 ----
elapsed=$((SECONDS - START_S))
echo
echo "M4 velocity 闭环完成（robot=$ROBOT steps=$STEPS / $((elapsed / 60)).$(((elapsed % 60) * 10) / 60)) min），证据见 $EV"

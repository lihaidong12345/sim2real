#!/usr/bin/env bash
# M2a I1: powerline_inspection world headless load verification (WSL 内运行)
# 用法: wsl -d Ubuntu-24.04 -u dev -- bash <repo-wsl>/scripts/linux/check_m2a_world.sh
# 注意: 从 Windows Git Bash 调用需加 MSYS_NO_PATHCONV=1 前缀
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export GZ_SIM_RESOURCE_PATH=$ROOT/code/sim_scene/models
W=$ROOT/code/sim_scene/worlds/powerline_inspection.sdf
LOG=$ROOT/.scratch/evidence/m2a_world_load.log
POSE=$ROOT/.scratch/evidence/m2a_world_pose.txt

gz sim -s -r -v 3 "$W" > "$LOG" 2>&1 &
GPID=$!
sleep 15

# 订阅一次位姿广播（-t 语法；静态世界启动后不再周期发布，须赶首包）
timeout 25 gz topic -e -t /world/powerline_inspection/pose/info -n 1 > "$POSE" 2>&1

kill $GPID 2>/dev/null
sleep 1

echo "=== entity counts in pose/info ==="
echo "towers(5 expected):  $(grep -c 'name: \"tower_' "$POSE")"
echo "cables(16 expected): $(grep -c 'name: \"c_s' "$POSE")"
echo "ground:              $(grep -c 'name: \"ground\"' "$POSE")"
echo "corridor_strip:      $(grep -c 'name: \"corridor_strip\"' "$POSE")"
echo "=== server errors/warnings ==="
grep -E "\[Err|\[Warn" "$LOG" | head -5
echo "(无输出 = 无错误)"
echo "=== evidence files ==="
ls -la "$LOG" "$POSE"

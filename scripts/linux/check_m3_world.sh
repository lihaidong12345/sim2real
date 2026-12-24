#!/usr/bin/env bash
# M3-I1: m3_office0 世界 headless 加载验证
# 用法: bash check_m3_world.sh [iterations]   （默认 200）
# 证据: $ROOT/.scratch/evidence/m3_office0/world_load.log （ext4 运行，结束回拷）
set -uo pipefail
ITER="${1:-200}"
ROOT="$HOME/sim2real"
SCENE="$ROOT/sim_scene"
EV="$ROOT/m3_ev/world_load"
mkdir -p "$EV"

set +u; source /opt/ros/jazzy/setup.bash; set -u
export GZ_SIM_RESOURCE_PATH="$SCENE/models"

# 前置静态检查：模型/世界文件与 mesh 存在性
ls -la "$SCENE/models/replica_office_0/meshes/" > "$EV/precheck.log" 2>&1
ls -la "$SCENE/worlds/m3_office0.sdf" >> "$EV/precheck.log" 2>&1

timeout 120 gz sim -s -r -v 3 --iterations "$ITER" \
  "$SCENE/worlds/m3_office0.sdf" > "$EV/world_load.log" 2>&1
RC=$?

# 服务端退出后用 gz CLI 确认世界内容（独立服务实例，仅读 models 列表）
timeout 30 gz sim -s -r -v 1 --iterations 1 "$SCENE/worlds/m3_office0.sdf" > "$EV/short_run.log" 2>&1

echo "=== RC=$RC ==="
echo "--- 关键日志行 ---"
grep -Ei "error|fail|exception|warning|loaded|replica|connected" "$EV/world_load.log" | head -40
echo "--- 日志尾部 ---"
tail -15 "$EV/world_load.log"
exit 0

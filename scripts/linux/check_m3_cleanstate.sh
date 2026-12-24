#!/usr/bin/env bash
# rootfs 状态清理 + M3 世界（带 pose）复测：验证「双实例并发损坏共享参数」假设
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$HOME/sim2real/sim_scene
EVW=$HOME/sim2real/m3_ev/ab_cleanstate
BUILD=$PX4/build/px4_sitl_default
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

# ===== 清理 px4 运行期共享状态（rootfs 内运行时产物，可再生）=====
echo "--- 清理前 ---"
ls -la "$BUILD/rootfs/" | grep -E "parameters|dataman|eeprom" || true
BK=$HOME/sim2real/m3_ev/rootfs_backup_$(date +%H%M%S)
mkdir -p "$BK"
mv "$BUILD/rootfs/parameters.bson" "$BK/" 2>/dev/null
mv "$BUILD/rootfs/parameters_backup.bson" "$BK/" 2>/dev/null
mv "$BUILD/rootfs/dataman" "$BK/" 2>/dev/null
mv "$BUILD/rootfs/eeprom" "$BK/" 2>/dev/null
echo "--- 已移到 $BK ---"

set +u
source /opt/ros/jazzy/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=m3_office0 PX4_GZ_WORLDS=$SCENE/worlds
export PX4_GZ_MODEL_POSE="0.1,-1.105,1.0"
export GZ_IP=127.0.0.1 HEADLESS=1
export LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
GZPID=$!
sleep 12
cd "$BUILD"
sleep 50 | timeout 50 ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 40

kill_all

U=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
echo "ULG=$U"
python3 "$ROOT/code/m3/analyze_ulg_spawn.py" "$U" 2>&1 | head -14

#!/usr/bin/env bash
# C14 VMA 定位：相机泄漏的内存在哪个映射。B 场景（gz+px4+相机，无 ROS）。
# t+20s 与 t+50s 各采一次 /proc/RUBY/smaps 的 top10 匿名 VMA，对比增量。
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
M2B=$ROOT/code/m2b
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
SCENE=$HOME/sim2real/sim_scene
BUILD=$PX4/build/px4_sitl_default
EVW=$HOME/sim2real/m2b_bisect
RUN=$EVW/vma_$(date +%H%M%S)
mkdir -p "$RUN"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null; sleep 1
set +u
source /opt/ros/jazzy/setup.bash; source "$PX4_WS/setup.bash"; source "$EGO_WS/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500_depth PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1 LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$RUN/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
timeout 150 ./bin/px4 > "$RUN/px4.log" 2>&1 < /dev/null &
sleep 8

snap() {
  RP=$(pgrep -x ruby | head -1)
  [ -n "$RP" ] || return 1
  awk '/^[0-9a-f]+-[0-9a-f]+/{addr=$1} /^Rss:/{if ($2 > 4096) print addr, $2}' "/proc/$RP/smaps" | sort -k2 -rn | head -12
}
echo "=== T+20s top anon VMAs (addr Rss_kb) ==="; snap > "$RUN/vma_t20.txt"; cat "$RUN/vma_t20.txt"
sleep 30
echo "=== T+50s top anon VMAs ==="; snap > "$RUN/vma_t50.txt"; cat "$RUN/vma_t50.txt"
RP=$(pgrep -x ruby | head -1)
grep VmRSS "/proc/$RP/status" 2>/dev/null
pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null
echo "VMA_PROBE_DONE $RUN"

#!/usr/bin/env bash
# 一体化：起 gz+px4+trivial 泄漏环境 → sudo strace 直方图 → 收尾
# 用法: bash strace_leak.sh [秒数=120]
set -u
DUR=${1:-120}
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
M2B=$ROOT/code/m2b
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
SCENE=$HOME/sim2real/sim_scene
BUILD=$PX4/build/px4_sitl_default
EVW=$HOME/sim2real/m2b_bisect
RUN=$EVW/strace_$(date +%H%M%S)
mkdir -p "$RUN"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null; sleep 1

set +u
source /opt/ros/jazzy/setup.bash
source "$PX4_WS/setup.bash"
source "$EGO_WS/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500_depth PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1 PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1

gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$RUN/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
timeout $((DUR + 120)) ./bin/px4 > "$RUN/px4.log" 2>&1 < /dev/null &
sleep 3
python3 "$M2B/trivial_ros.py" > "$RUN/trivial.log" 2>&1 &
sleep 20

RP=$(pgrep -x ruby | head -1)
echo "ruby=$RP"
[ -n "$RP" ] || { echo NO-RUBY; exit 1; }
OUTF=$HOME/sim2real/m2b_bisect/strace_summary.txt
sudo strace -c -f -p "$RP" -o "$OUTF" 2>"$RUN/strace_err.txt" &
SPID=$!
sleep 12
sudo kill -INT "$SPID" 2>/dev/null
sleep 3
echo "=== rss now ==="
grep VmRSS "/proc/$RP/status" 2>/dev/null || echo "(ruby gone)"
echo "=== strace stderr tail ==="
tail -3 "$RUN/strace_err.txt"
echo "=== summary ==="
head -28 "$OUTF" 2>/dev/null || echo "(no output)"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null
pkill -9 -f trivial_ros.p[y] 2>/dev/null
echo "STRACE_LEAK_DONE evidence=$RUN"

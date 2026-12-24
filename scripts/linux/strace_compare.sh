#!/usr/bin/env bash
# C14 strace 对照：leak(verbose connect/sendto) vs pure(直方图)
# 用法: bash strace_compare.sh <leak_verbose|pure_hist>
set -u
MODE=${1:?leak_verbose|pure_hist}
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
M2B=$ROOT/code/m2b
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PX4_WS=$HOME/sim2real/ros2_ws/install
SCENE=$HOME/sim2real/sim_scene
BUILD=$PX4/build/px4_sitl_default
EVW=$HOME/sim2real/m2b_bisect
RUN=$EVW/cmp_${MODE}_$(date +%H%M%S)
mkdir -p "$RUN"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null; pkill -9 -f trivial_ros.p[y] 2>/dev/null; sleep 1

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
timeout 240 ./bin/px4 > "$RUN/px4.log" 2>&1 < /dev/null &
sleep 3
[ "$MODE" = leak_verbose ] && python3 "$M2B/trivial_ros.py" > "$RUN/trivial.log" 2>&1 &
sleep 20

RP=$(pgrep -x ruby | head -1)
echo "ruby=$RP mode=$MODE"
[ -n "$RP" ] || { echo NO-RUBY; exit 1; }
grep VmRSS "/proc/$RP/status"

if [ "$MODE" = leak_verbose ]; then
  sudo strace -f -tt -e trace=socket,connect,bind,sendto,recvfrom -s 48 -p "$RP" -o "$RUN/net_trace.txt" 2>/dev/null &
  SPID=$!
  sleep 8
  sudo kill -INT "$SPID" 2>/dev/null
  sleep 2
  echo "=== connect/socket 汇总 ==="
  grep -c 'connect(' "$RUN/net_trace.txt" || true
  grep 'connect(' "$RUN/net_trace.txt" | grep -v EINPROGRESS | grep -v ' = 0' | head -8
  echo "=== connect 成功的 ==="
  grep 'connect(' "$RUN/net_trace.txt" | grep -E '= (0|EINPROGRESS)' | head -5
  echo "=== socket 域分布 ==="
  grep 'socket(' "$RUN/net_trace.txt" | awk '{print $4, $5}' | sort | uniq -c | sort -rn | head -5
  echo "=== sendto 目标分布 ==="
  grep 'sendto(' "$RUN/net_trace.txt" | awk -F'sendto\\(' '{print $2}' | awk -F', ' '{print $1, $2}' | sort | uniq -c | sort -rn | head -6
  echo "=== recvfrom 样本 ==="
  grep 'recvfrom(' "$RUN/net_trace.txt" | head -3
else
  sudo strace -c -f -p "$RP" -o "$RUN/strace_summary.txt" 2>/dev/null &
  SPID=$!
  sleep 12
  sudo kill -INT "$SPID" 2>/dev/null
  sleep 2
  echo "=== pure 直方图 ==="
  head -24 "$RUN/strace_summary.txt"
  grep VmRSS "/proc/$RP/status"
fi

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 rub[y] 2>/dev/null
pkill -9 -f trivial_ros.p[y] 2>/dev/null
echo "CMP_DONE $RUN"

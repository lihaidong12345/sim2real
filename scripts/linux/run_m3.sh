#!/usr/bin/env bash
# M3: mesh→Gazebo 一键闭环（WSL 内运行）
# 链路: gz(m3_office0 = Replica office_0 网格场景) + PX4(gz_x500 空中出生) + MAVSDK mission 环飞 → trace/metrics 留痕
# 场景: datasets/replica/office_0 → code/m3/process_mesh.py → sim_scene/models/replica_office_0
# 纪律（沿 M2b）: 运行期全走 ext4，结束回拷 /mnt/c；机型/出生位姿在 px4 启动前定死；
#          stdin 常开管道防 pxh 刷屏；kill_all 防自匹配
# 用法: bash run_m3.sh [总时长s，默认 180]
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"  # 仓库根（脚本位置上溯两级；SIM2REAL_ROOT 可覆盖）
PX4=$HOME/sim2real/third_party/PX4-Autopilot
M3=$ROOT/code/m3
SCENE=$HOME/sim2real/sim_scene
EV=$ROOT/.scratch/evidence/${M3_EV_NAME:-m3_ring}
EVW=$HOME/sim2real/m3_ev/run_$(date +%H%M%S)
BUILD=$PX4/build/px4_sitl_default
DUR=${1:-180}
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f fly_ring_offboar[d] 2>/dev/null
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

# ===== 环境 =====
set +u
source /opt/ros/jazzy/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=m3_office0 PX4_GZ_WORLDS=$SCENE/worlds
# 空中出生：环心上方 1.0m（碰撞地板箱顶 z=0.2，避免地面家具占位；home=出生点 世界 z=1.0）
export PX4_GZ_MODEL_POSE="0.1,-1.105,1.0"
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1

# ===== 仿真 + 飞控 =====
gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
sleep $((DUR + 120)) | timeout $((DUR + 120)) ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 8

# ===== 任务执行（OFFBOARD 位置环飞：室内场景不走 GPS mission，见票据 13）=====
TRACE_LIVE=$HOME/sim2real/m3_trace_live.csv
timeout $((DUR + 30)) python3 "$M3/fly_ring_offboard.py" \
  --trace "$TRACE_LIVE" > "$EVW/mission.log" 2>&1
MISSION_RC=$?
echo "mission rc=$MISSION_RC"
tail -5 "$EVW/mission.log"

kill_all
[ -f "$TRACE_LIVE" ] && cp "$TRACE_LIVE" "$EVW/trace.csv"
ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [ -n "$ULOG" ]; then cp "$ULOG" "$EVW/m3.ulg"; echo "[ok] ulog -> m3.ulg"; fi

# ===== 证据回拷 =====
mkdir -p "$EV"
cp -f "$EVW"/* "$EV"/ 2>/dev/null
echo "RUN_M3_DONE — 证据: $EV"

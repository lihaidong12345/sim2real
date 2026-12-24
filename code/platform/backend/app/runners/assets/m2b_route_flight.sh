#!/usr/bin/env bash
# 票42 平台自持链路：M2b 航线执行（编辑航线=实飞），v1 run_m2b.sh 平行版（M3 m3_scene_flight.sh 同模式）。
# 基线: scripts/linux/run_m2b.sh（v1 一字不改，仍可手工直跑）；本脚本与 v1 的差异仅三处：
#   1) 航点参数改由平台 m2b_make_route_params.py 生成（航线包络自适应 grid_map 窗口
#      + 包络校验 + odom 门到达半径 2.0m，产出 wp_params.yaml + env_params.yaml）——
#      修 v1 地图窗口钉死 y∈[-20,20] 导致编辑航线 y 超窗后 replan 全拒（60,580 次失败/
#      229s）200s 悬停僵死（.scratch/evidence/m2b_loop/ 实锤）；
#   2) source 平台 overlay（~/sim2real/platform_ws，FSM 到达判定 odom 门补丁，
#      构建见同目录 build_m2b_overlay.sh）——修 v1 FSM 用轨迹位置判定到达导致的
#      跳点抄近道（test_hx 直奔 waypoint5，未过编辑航点 WP1）；缺失即硬失败；
#   3) ego_planner 增挂 --params-file env_params.yaml。
# 链路/架构纪律与 v1 完全一致（ext4 运行期目录、证据结束拷回、勿调 gz CLI、
# 机型先于 px4 选定、桥接拆双进程 UDP 交接、wall time 不桥 /clock）。
#
# 用法: M2B_NO_DEPTH=1 bash m2b_route_flight.sh [waypoints] [运行时长s]
#       票43 场景模式: M2B_SCENE=<场景名> M2B_SCENE_SRC=<WSL 资产路径> M2B_SPAWN=x,y,z
#       （spawn 由 runner 按 flight_plan 安全选址计算：选址 (x,y)+落地 z=0.2；场景模式
#       强制 Plan B 合成点云——m2b_scene_cloud.py 从场景网格采样并平移到 planner 帧）
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../../.." && pwd)}"  # 仓库根（脚本位置上溯六级；SIM2REAL_ROOT 可覆盖）
PLATFORM_ASSETS=$ROOT/code/platform/backend/app/runners/assets
PX4=$HOME/sim2real/third_party/PX4-Autopilot
EGO_WS=$HOME/sim2real/third_party/ego-planner-swarm/install
PLATFORM_WS=$HOME/sim2real/platform_ws
PX4_WS=$HOME/sim2real/ros2_ws/install
M2B=$ROOT/code/m2b
EV=$ROOT/.scratch/evidence/${M2B_EV_NAME:-m2b_loop}  # 最终证据（NTFS，结束后拷入；用例间勿混写覆盖）
EVW=$HOME/sim2real/m2b_ev/run_$(date +%H%M%S)  # 运行期工作目录（ext4，按次隔离防混写）
BUILD=$PX4/build/px4_sitl_default
DUR=${2:-240}
mkdir -p "$EVW"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f MicroXRCEAgen[t] 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -9 -f mavsdk_io.p[y] 2>/dev/null
  pkill -9 -f ros_udp_bridge.p[y] 2>/dev/null
  pkill -9 -f parameter_bridg[e] 2>/dev/null
  pkill -9 -f obstacle_pu[b] 2>/dev/null
  pkill -9 -f ego_planner_nod[e] 2>/dev/null
  pkill -9 -f m2b_traj_serve[r] 2>/dev/null
  pkill -9 -f c33_ev_injec[t] 2>/dev/null
  rm -f /tmp/px4-sock-* $BUILD/parameters.bson $BUILD/rootfs/parameters.bson $BUILD/rootfs/parameters_backup.bson  # 票39:残留socket+参数持久化跨飞污染,每飞出厂态
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

WP=${1:?用法: m2b_route_flight.sh <waypoints> [运行时长s]}
python3 "$PLATFORM_ASSETS/m2b_make_route_params.py" "$WP" "$EVW" || exit 1

# ===== 票66-A 单程交棒提前收尾（仅接力段；适配器产 route_meta.json=loop_mode:false）=====
# 循环语义任务无 route_meta.json → 本段逻辑整体旁路，行为与票42 逐字节一致。
# 侦测=trace 位置连续 3 次（i%4 节奏 ≈6s）落在末航点到达半径内（FSM odom 门同口径）
# → ROUTE_DONE 提前 break 收尾交棒，避免末点悬停被停滞看门狗误判 failed。
ONEWAY_META=""
[ -f "$EVW/route_meta.json" ] && ONEWAY_META="$EVW/route_meta.json"
DONE_HITS=0

# ===== 场景（票43：M2B_SCENE=平台重建场景 → 部署+网格点云；缺省=走廊 v1 世界不变）=====
PSCENES=$HOME/sim2real/platform_scenes
if [ -n "${M2B_SCENE:-}" ]; then
  SCENE_SRC=${M2B_SCENE_SRC:?M2B_SCENE_SRC required with M2B_SCENE}
  M2B_SPAWN=${M2B_SPAWN:?M2B_SPAWN required with M2B_SCENE（runner 按 flight_plan 出生计算）}
  SCENE=$PSCENES/$M2B_SCENE
  rm -rf "$SCENE"
  mkdir -p "$PSCENES" "$SCENE/models" "$SCENE/worlds"
  # gz 的 <uri><scene></uri> 按「资源路径目录/同名模型目录」解析（同 m3_scene_flight.sh）
  cp -r "$SCENE_SRC/model" "$SCENE/models/$M2B_SCENE" || { echo "scene model deploy failed"; exit 2; }
  cp -r "$SCENE_SRC/worlds/." "$SCENE/worlds/" || { echo "scene world deploy failed"; exit 2; }
  WORLD=$SCENE/worlds/$M2B_SCENE.sdf
  [ -f "$WORLD" ] || { echo "world missing: $WORLD"; exit 2; }
  echo "[scene] deployed $M2B_SCENE ($(du -sh "$SCENE" | cut -f1)) spawn=($M2B_SPAWN)"
  # 场景模式强制 Plan B（合成点云）：规避深度相机对 150k 面重建网格的软件渲染风险（C1/C14 同族）
  M2B_NO_DEPTH=1
  python3 "$PLATFORM_ASSETS/m2b_scene_cloud.py" \
    "$SCENE/models/$M2B_SCENE/meshes/visual.obj" "$EVW/obstacles.csv" "$M2B_SPAWN" "$1" || exit 4
else
  SCENE=$HOME/sim2real/sim_scene
  WORLD=$SCENE/worlds/powerline_inspection.sdf
fi

# ===== 环境（沿用 M2a 启动机制：自启 gz 世界 + PX4 直启挂接）=====
set +u
source /opt/ros/jazzy/setup.bash
source "$PX4_WS/setup.bash"
source "$EGO_WS/setup.bash"
# 平台 overlay（FSM odom 门补丁）——缺失即硬失败，防止静默回退到跳点行为
if [ ! -f "$PLATFORM_WS/install/setup.bash" ]; then
  echo "[!] 平台 overlay 缺失: $PLATFORM_WS/install/setup.bash"
  echo "[!] 请先执行: bash $PLATFORM_ASSETS/m2b_overlay/build_m2b_overlay.sh"
  kill_all
  exit 5
fi
source "$PLATFORM_WS/install/setup.bash"
set -u
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$M2B/cyclonedds_localhost.xml
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
# C14 根因（2026-09-06 2×2 矩阵实测）：机型选择必须在 px4 启动前完成
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  export PX4_SIM_MODEL=gz_x500
else
  export PX4_SIM_MODEL=gz_x500_depth
fi
export PX4_GZ_WORLD=${M2B_SCENE:-powerline_inspection} PX4_GZ_WORLDS=$SCENE/worlds
# 票43 场景模式：出生=flight_plan 安全选址（落地 0.2m），planner 帧原点=上电位置；
# 走廊模式不设（gz 默认原点出生，行为不变）
if [ -n "${M2B_SCENE:-}" ]; then export PX4_GZ_MODEL_POSE="$M2B_SPAWN"; fi
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
# WSLg GPU(d3d12) 渲染深度相机疑似触发 VM 硬崩（C1 同族）→ gz 走软件渲染
export LIBGL_ALWAYS_SOFTWARE=1

# ===== 仿真 =====
gz sim -s -r -v 2 "$WORLD" > "$EVW/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
# C33/票39:EV 模式预播种参数模板——EKF2_HGT_REF 等 reboot_required 参数须随 bson 上电生效
if [ "${M2B_EV_MODE:-0}" = "1" ] && [ -n "${M2B_SCENE:-}" ]; then
  cp "$PLATFORM_ASSETS/px4_params_ev_indoor.bson" "$BUILD/parameters.bson" && cp "$PLATFORM_ASSETS/px4_params_ev_indoor.bson" "$BUILD/rootfs/parameters.bson" || { echo "ev param seed failed"; exit 2; }
fi
sleep $((DUR + 120)) | timeout $((DUR + 120)) ./bin/px4 > "$EVW/px4.log" 2>&1 &
sleep 3

# ===== C33/票39 EV 链路（M2B_EV_MODE=1,runner 按 ring_kind=indoor 下发）=====
# gz GT 位姿→MAVLink ODOMETRY→EKF2 EV 融合 + 关 GPS 钉扎。
# 注入器纯 python(gz-transport+pymavlink),无需 ROS/DDS——本环境无 MicroXRCEAgent(票39 实锤)。
EV_MODE=${M2B_EV_MODE:-0}
if [ "$EV_MODE" = "1" ]; then
  if [ -z "${M2B_SCENE:-}" ]; then
    echo "[!] EV 模式仅场景模式可用（走廊链路行为不变），自动关闭"
    EV_MODE=0
  else
    echo "[ev] EV 视觉定位链路启用（仿真等效完美 VIO,票39）" | tee "$EVW/positioning.txt"
    # C33/票39:PX4_PARAM_* 环境变量经 rcS 上电生效(HGT_REF=3 EV 高度基准等,详见 m3_scene_flight.sh)
    export PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_EV_CTRL=15
    export PX4_PARAM_EKF2_BARO_CTRL=0 PX4_PARAM_EKF2_HGT_REF=3
    python3 "$PLATFORM_ASSETS/c33_ev_inject.py" --world "$M2B_SCENE" \
      > "$EVW/ev_inject.log" 2>&1 &
    python3 "$PLATFORM_ASSETS/c33_param_pin.py" --set EKF2_GPS_CTRL=0 --set EKF2_EV_CTRL=15 --set EKF2_BARO_CTRL=0 --set EKF2_HGT_REF=3 --setf IMU_ACCEL_CUTOFF=10.0  \
      > "$EVW/param_pin.log" 2>&1 || echo "[!] EKF2 参数钉扎失败(见 param_pin.log)"
  fi
fi
[ "$EV_MODE" != "1" ] && echo "GPS" > "$EVW/positioning.txt"

# Plan B（M2B_NO_DEPTH=1）：无相机机型 + 合成障碍点云全局先验，不桥 /clock（wall time）
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  # 票43 场景模式点云已在部署段生成（m2b_scene_cloud.py）；走廊 Plan B 仍用 v1 解析合成
  if [ -z "${M2B_SCENE:-}" ]; then
    python3 "$M2B/make_obstacle_cloud.py" "$EVW/obstacles.csv" || exit 4
  fi
else
  ros2 run ros_gz_bridge parameter_bridge \
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
    "/depth_camera@sensor_msgs/msg/Image[gz.msgs.Image" \
    --ros-args -r "/depth_camera:=/m2b/depth" > "$EVW/bridge.log" 2>&1 &
fi
sleep 3

# ===== ROS 链路 =====
cd "$M2B"
TRACE_LIVE=$HOME/sim2real/m2b_trace_live.csv
python3 mavsdk_io.py > "$EVW/odom.log" 2>&1 &
PYTHONUNBUFFERED=1 python3 ros_udp_bridge.py --trace "$TRACE_LIVE" > "$EVW/rosbridge.log" 2>&1 &

READY=0
for i in $(seq 1 60); do
  if ros2 topic list --no-daemon 2>/dev/null | grep -q m2b/odom; then READY=1; break; fi
  sleep 2
done
[ "$READY" = "1" ] || { echo "[!] 120s 内未见 /m2b/odom"; kill_all; exit 3; }
echo "[i] /m2b/odom 就绪"

# 日期制（2026-10-04，t62 kannonzaki 实飞实勘）：点云必须先于规划器首计划完成
# grid_map 融合——原顺序 planner→traj_server→obstacle_pub，首计划（触发≈planner 启动
# +1.3s）可能跑赢首帧云标记：空图上 initControlPoints 查无障碍段=不插 A* 绕行 →
# 直线轨迹直穿地形带（run_005304 ulg+云对质：飞过的路径 51 格在图内是占用）。
# 先起 obstacle_pub + 2s 头手（≥3 次 1Hz 全量标记，构造首发在 odom 就绪后必被融合），
# planner 启动自身还有 ~1.5s init + 1.3s 触发延迟，首计划时地图必满。
if [ "${M2B_NO_DEPTH:-0}" = "1" ]; then
  python3 obstacle_pub.py "$EVW/obstacles.csv" --rate 1.0 > "$EVW/obspub.log" 2>&1 &
  sleep 2
fi

ros2 run ego_planner ego_planner_node --ros-args \
  -r __node:=m2b_ego_planner \
  -r odom_world:=/m2b/odom -r grid_map/odom:=/m2b/odom \
  -r grid_map/depth:=/m2b/depth -r grid_map/cloud:=/m2b/cloud \
  -r /vins_estimator/extrinsic:=/m2b/extrinsic \
  -r planning/bspline:=/m2b/bspline \
  --params-file "${M2B_PARAMS:-$M2B/ego_planner_params.yaml}" \
  --params-file "$EVW/env_params.yaml" \
  --params-file "$EVW/wp_params.yaml" > "$EVW/planner.log" 2>&1 &
  # 日期制（2026-10-04，t62 kannonzaki 实飞 ulg 实勘）：场景模式 time_forward 1.0→0.25。
  # time_forward=1.0 表示指令点取轨迹上 1s 之后的位置——场景模式首段局部轨迹短
  # （弦被地形带挡住后 A* 绕行弧 ~10m ≈1.5s），1s 前瞻≈整条轨迹：traj_server 开评即
  # 甩到轨迹末端（ulg 实证：设定值从悬停点瞬移 7m 到墙带后方并静止保持），PX4 直线
  # 扑设定值穿障碍带撞山（失控角速度 597°/s 看门狗断流）。0.25s 前瞻=指令点沿轨迹
  # 连续推进，机体真沿绕行弧飞；走廊模式轨迹长（密化 50 点/段），1.0 原值零影响不动。
  TF=1.0
  [ -n "${M2B_SCENE:-}" ] && TF=0.25
  ros2 run ego_planner traj_server --ros-args \
  -r __node:=m2b_traj_server -r planning/bspline:=/m2b/bspline -r position_cmd:=/m2b/pos_cmd \
  -p traj_server/time_forward:=$TF > "$EVW/trajserver.log" 2>&1 &

# ===== 闭环运行 DURs(票60:轮询 trace 的 F,冻结标记——PX4 failsafe/撞机即提前收尾)=====
FAILSAFE_RC=0
( for i in $(seq 1 $((DUR / 5 + 20))); do
    free -m | awk 'NR==2{printf "%s avail=%sMB | ", strftime("%H:%M:%S"), $7}' \
      >> "$EVW/mem.log" 2>/dev/null
    ps -eo rss,comm --sort=-rss | head -3 | tr -s ' ' \
      >> "$EVW/mem.log" 2>/dev/null
    sleep 5
  done ) &
for i in $(seq 1 $((DUR * 2))); do
  if [ -f "$TRACE_LIVE" ] && grep -q '^F,' "$TRACE_LIVE" 2>/dev/null; then
    FAILSAFE_RC=42
    echo "FAILSAFE_ABORT: $(grep '^F,' "$TRACE_LIVE" | head -1 | cut -d, -f3-) — 断流落停,任务判失败(票60)"
    break
  fi
  # 票63 轨迹停滞看门狗：每 2s 查一次(约第 4 次迭代)，规划器连败悬停特征即提前收尾。
  # 证据拷回路径与 failsafe 完全一致；exit 43=停滞判异常(runner 端映射任务失败带原因)。
  if [ $((i % 4)) -eq 0 ]; then
    STAG_MSG=$(python3 "$PLATFORM_ASSETS/m2b_stag_check.py" "$TRACE_LIVE" "$DUR" 2>/dev/null)
    if [ -n "$STAG_MSG" ]; then
      FAILSAFE_RC=43
      echo "STAGNATION_ABORT: $STAG_MSG"
      break
    fi
    # 票66-A 单程交棒：末点到达连续 3 次(≈6s)提前收尾（正常收尾，exit 0）
    if [ -n "$ONEWAY_META" ]; then
      DONE_MSG=$(python3 "$PLATFORM_ASSETS/m2b_route_done_check.py" "$TRACE_LIVE" "$ONEWAY_META" 2>/dev/null)
      if [ -n "$DONE_MSG" ]; then
        DONE_HITS=$((DONE_HITS + 1))
        if [ "$DONE_HITS" -ge 3 ]; then
          echo "ROUTE_DONE: $DONE_MSG"
          break
        fi
      else
        DONE_HITS=0
      fi
    fi
  fi
  sleep 0.5
done
kill_all
[ -f "$TRACE_LIVE" ] && cp "$TRACE_LIVE" "$EVW/trace.csv"
ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [ -n "$ULOG" ]; then cp "$ULOG" "$EVW/m2b.ulg"; echo "[ok] ulog -> m2b.ulg"; fi

# ===== 证据回拷（此刻起才碰 /mnt/c）=====
mkdir -p "$EV"
cp -f "$EVW"/* "$EV"/ 2>/dev/null
echo "RUN_M2B_DONE — 证据: $EV"
exit "$FAILSAFE_RC"  # 票60:42=failsafe 中止(runner 端据此把任务判 failed 带原因)

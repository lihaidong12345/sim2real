#!/usr/bin/env bash
# 平台 M3 重建场景飞行（票据 21，基于 v1 run_m3.sh 骨架改造；v1 代码只读不动）
# 链路: assets/scenes/<scene>(scene_import 产物) → ext4 部署 → gz sim(<scene>.sdf, dartsim+CoACD 碰撞)
#       → PX4(gz_x500 空中出生=flight_plan spawn) → m3_fly_offboard.py(读 flight_plan.json) → 证据回拷
# env 下发: M3_SCENE=场景名 M3_SCENE_SRC=Windows 资产 WSL 路径 M3_FLIGHT_MODE=ring|wall_probe M3_EV_NAME=证据目录
#           M3_EV_MODE=1|0（C33/票39:室内场景→EV 视觉定位注入+关 GPS 融合,runner 按 ring_kind 计算）
# 用法: bash m3_scene_flight.sh [总时长s，默认 180]
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../../.." && pwd)}"  # 仓库根（脚本位置上溯六级；SIM2REAL_ROOT 可覆盖）
PLATFORM_ASSETS=$ROOT/code/platform/backend/app/runners/assets
SCENE_NAME=${M3_SCENE:?M3_SCENE required}
SCENE_SRC=${M3_SCENE_SRC:?M3_SCENE_SRC required}
FLIGHT_MODE=${M3_FLIGHT_MODE:-ring}
EV_MODE=${M3_EV_MODE:-0}
PX4=$HOME/sim2real/third_party/PX4-Autopilot
PSCENES=$HOME/sim2real/platform_scenes
SCENE=$PSCENES/$SCENE_NAME
EV=$ROOT/.scratch/evidence/${M3_EV_NAME:-m3_scene}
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
  pkill -9 -f m3_fly_offboar[d] 2>/dev/null
  pkill -9 -f c33_ev_injec[t] 2>/dev/null
  rm -f /tmp/px4-sock-*  # SIGKILL 后残留实例 socket 会让下次启动误判 already running(票39)
  rm -f $BUILD/parameters.bson $BUILD/rootfs/parameters.bson $BUILD/rootfs/parameters_backup.bson  # 参数自动保存会跨飞污染(票39:上一次实验的 EKF2 钉扎值被持久化),每飞强制出厂态+当次运行期钉扎
  pkill -9 rub[y] 2>/dev/null
  sleep 2
}
kill_all

# ===== 场景部署:Windows 资产 → ext4(运行期 ext4 纪律,同 v1 sim_scene) =====
# gz 的 <uri><scene></uri> 按「资源路径目录/同名模型目录」解析,故 model/ 重命名为 models/<scene>/
rm -rf "$SCENE"
mkdir -p "$PSCENES" "$SCENE/models" "$SCENE/worlds"
cp -r "$SCENE_SRC/model" "$SCENE/models/$SCENE_NAME" || { echo "scene model deploy failed"; exit 2; }
cp -r "$SCENE_SRC/worlds/." "$SCENE/worlds/" || { echo "scene world deploy failed"; exit 2; }
cp -f "$SCENE_SRC/flight_plan.json" "$SCENE/" || { echo "flight_plan deploy failed"; exit 2; }
cp -f "$SCENE_SRC/meta.json" "$SCENE/" 2>/dev/null || true
PLAN=$SCENE/flight_plan.json
[ -f "$PLAN" ] || { echo "flight_plan.json missing in $SCENE"; exit 2; }
[ -f "$SCENE/worlds/$SCENE_NAME.sdf" ] || { echo "world missing: $SCENE/worlds/$SCENE_NAME.sdf"; exit 2; }
echo "[scene] deployed $SCENE_NAME ($(du -sh "$SCENE" | cut -f1))"

# ===== 环境(同 v1:Jazzy + PX4 gz 桥;GZ_SIM_RESOURCE_PATH 指向模型父目录) =====
set +u
source /opt/ros/jazzy/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500
export PX4_GZ_WORLD=$SCENE_NAME PX4_GZ_WORLDS=$SCENE/worlds
# 出生位姿 = 落地出生点(indoor 档 scene_import 射线求得的落面上方 0.15m;票据 24 实锤:
# 空中出生自由落体后 boot 位置 ≠ 出生位姿,假原点让航点解算到地下);outdoor 档无此字段回退 spawn_enu
# C33 实锤修复:M3_GZ_SPAWN 操作员覆盖须同时作用于 gz 出生与 m3_fly 原点标定(此前只影响后者)
SPAWN=${M3_GZ_SPAWN:-$(python3 -c "
import json,sys
p = json.load(open(sys.argv[1]))
v = p.get('gazebo_spawn_enu') or p['spawn_enu']
print(','.join(str(x) for x in v))" "$PLAN")}
export PX4_GZ_MODEL_POSE="$SPAWN"
echo "[scene] spawn pose: $SPAWN"
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1

# ===== C33/票39 EV 链路（indoor 门控）:gz GT 位姿→MAVLink ODOMETRY→EKF2 EV 融合,关 GPS =====
# 注入器纯 python(gz-transport+pymavlink),无需 ROS/DDS——本环境无 MicroXRCEAgent(票39 实锤)
if [ "$EV_MODE" = "1" ]; then
  echo "[ev] EV 视觉定位链路启用（仿真等效完美 VIO,票39）"
  # C33/票39:PX4_PARAM_* 环境变量经 rcS 上电生效(reboot_required 参数正道, bson 运行期 set 不生效)。
  # HGT_REF=3(EV 高度基准):室内高度由 EV 独家锚定,baro 伪影/基准漂移不再拖飞高度状态
  export PX4_PARAM_EKF2_GPS_CTRL=0 PX4_PARAM_EKF2_EV_CTRL=15
  export PX4_PARAM_EKF2_BARO_CTRL=0 PX4_PARAM_EKF2_HGT_REF=3
fi

# ===== 仿真 + 飞控 + 任务(gz 桥执行器竞态实锤:PX4 armed 但 actuator 不通 → 机体趴地;
# v1 链路 2-attempts 同源治理。reached<半数 → 整环重跑,至多 3 轮) =====
TRACE_LIVE=$HOME/sim2real/m3_trace_live.csv
GZ_SPAWN_ARG=""
if [ -n "${M3_GZ_SPAWN:-}" ]; then GZ_SPAWN_ARG="--gz-spawn=$M3_GZ_SPAWN"; fi
EV_FLY_ARG=""
if [ "$EV_MODE" = "1" ]; then
  EV_FLY_ARG="--ev"
  echo "[ev] $SCENE_NAME 定位源: EV·视觉(仿真等效完美VIO,票39)" | tee "$EVW/positioning.txt"
else
  echo "GPS" > "$EVW/positioning.txt"
fi
MISSION_RC=1
for ATTEMPT in 1 2 3 4 5; do
  echo "=== cycle $ATTEMPT ==="
  gz sim -s -r -v 2 "$SCENE/worlds/$SCENE_NAME.sdf" > "$EVW/gz.log" 2>&1 &
  sleep 12
  if [ "$EV_MODE" = "1" ]; then
    # C33/票39:EKF2_HGT_REF 等 reboot_required 参数必须随 parameters.bson 上电生效——
    # kill_all 每飞清空参数文件后,预播种 EV 室内参数模板(GPS_CTRL=0/EV_CTRL=15/BARO_CTRL=0/
    # HGT_REF=3/IMU_ACCEL_CUTOFF=10/MPC 加速度限幅),EKF 带正确高度基准启动
    cp "$PLATFORM_ASSETS/px4_params_ev_indoor.bson" "$BUILD/parameters.bson"       && cp "$PLATFORM_ASSETS/px4_params_ev_indoor.bson" "$BUILD/rootfs/parameters.bson"       || { echo "ev param seed failed"; exit 2; }
    # EV 注入器先于 px4 启动（EKF 上电即有 EV 流）
    python3 "$PLATFORM_ASSETS/c33_ev_inject.py" --world "$SCENE_NAME" \
      > "$EVW/ev_inject.log" 2>&1 &
    sleep 2
  fi
  cd "$BUILD"
  sleep $((DUR + 120)) | timeout $((DUR + 120)) ./bin/px4 > "$EVW/px4.log" 2>&1 &
  sleep 8

  timeout $((DUR + 30)) python3 "$PLATFORM_ASSETS/m3_fly_offboard.py" \
    --plan "$PLAN" --trace "$TRACE_LIVE" --mode "$FLIGHT_MODE" $GZ_SPAWN_ARG $EV_FLY_ARG > "$EVW/mission.log" 2>&1
  MISSION_RC=$?
  echo "mission rc=$MISSION_RC"
  tail -4 "$EVW/mission.log"

  REACHED=$(grep -c "reached=True" "$EVW/mission.log" 2>/dev/null || echo 0)
  TOTAL=$(grep -cE "wp[0-9]+:" "$EVW/mission.log" 2>/dev/null || echo 0)
  if [ "$MISSION_RC" -eq 0 ] && [ "$TOTAL" -gt 0 ] && [ "$REACHED" -ge $((TOTAL / 2)) ]; then
    echo "[ok] cycle $ATTEMPT 达标 (reached $REACHED/$TOTAL)"
    break
  fi
  echo "[warn] cycle $ATTEMPT 未达标 (rc=$MISSION_RC reached $REACHED/$TOTAL),重试..."
  kill_all
  cd "$PLATFORM_ASSETS"
done

kill_all
[ -f "$TRACE_LIVE" ] && cp "$TRACE_LIVE" "$EVW/trace.csv"
ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
if [ -n "$ULOG" ]; then cp "$ULOG" "$EVW/m3.ulg"; echo "[ok] ulog -> m3.ulg"; fi

# ===== 真值指标(gz ground truth,C17 口径;失败不阻塞证据回拷) =====
if [ -n "$ULOG" ]; then
  python3 "$PLATFORM_ASSETS/m3_gt_metrics.py" "$EVW/m3.ulg" --plan "$PLAN" \
    --out "$EVW/metrics_gt.json" > "$EVW/gt_metrics.log" 2>&1 \
    && echo "[ok] metrics_gt.json" || echo "[warn] gt metrics failed (see gt_metrics.log)"
fi

# ===== 证据回拷 =====
mkdir -p "$EV"
cp -f "$EVW"/* "$EV"/ 2>/dev/null
echo "RUN_M3_SCENE_DONE — 证据: $EV"
# mission 失败 → 平台任务 failed(trace/日志仍已留痕)
exit $MISSION_RC

#!/usr/bin/env bash
# 平台 M4F 故障注入扩展一键闭环（票据 23，基于 v1 scripts/linux/run_m4f.sh 骨架；v1 代码只读不动）
# 用法: bash run_m4f_ext.sh <gps|motor|battery|mag|baro|rc_loss|battery_rtl|all>
#       all = 7 用例连跑（单用例失败不阻塞后续）
# 链路: gz headless(空世界) + px4 SITL + 飞行注入 + ulog/trace/markers 回收 + 指标(含 failsafe 断言)
# 参数纪律: 每轮启动全量钉扎参数(默认值)后按用例覆盖 + param save —— 防上一轮 save 污染下一轮
# 票43 场景模式: M4F_SCENE=<场景名> M4F_SCENE_SRC=<WSL 资产路径>（可选 M4F_EV_PREFIX，
#   默认 m4f_ext）——世界换 scene_import 场景 + 出生=flight_plan 安全选址(落地 0.2m) +
#   航线换 plan 环航×2 圈（--plan，速度/爬升按 plan 剖面缩放）；注入/failsafe 机制不变
set -u

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$SCRIPT_DIR/../../../../../../.." && pwd)   # assets/m4f_ext → 仓库根
M4F_PY=$SCRIPT_DIR
PX4=$HOME/sim2real/third_party/PX4-Autopilot
BUILD=$PX4/build/px4_sitl_default
CASES=${1:-all}
EV_BASE=$ROOT/.scratch/evidence
EV_PREFIX=${M4F_EV_PREFIX:-m4f_ext}
PSCENES=$HOME/sim2real/platform_scenes
FLY_TIMEOUT=${M4F_FLY_TIMEOUT:-400}   # 单次飞行外层 timeout（场景 plan 环航剖面更长）
PX4_TIMEOUT=$((FLY_TIMEOUT + 60))

ALL_CASES="gps motor battery mag baro rc_loss battery_rtl"
case "$CASES" in
  gps|motor|battery|mag|baro|rc_loss|battery_rtl) RUN_CASES="$CASES" ;;
  all) RUN_CASES="$ALL_CASES" ;;
  *) echo "[!] case 须为 $ALL_CASES|all，收到 $CASES"; exit 2 ;;
esac

# ===== 场景部署（一次性；空世界模式跳过）=====
PLAN_ARG=""
if [ -n "${M4F_SCENE:-}" ]; then
  SCENE_SRC=${M4F_SCENE_SRC:?M4F_SCENE_SRC required with M4F_SCENE}
  SCENE=$PSCENES/$M4F_SCENE
  rm -rf "$SCENE"
  mkdir -p "$PSCENES" "$SCENE/models" "$SCENE/worlds"
  cp -r "$SCENE_SRC/model" "$SCENE/models/$M4F_SCENE" || { echo "scene model deploy failed"; exit 2; }
  cp -r "$SCENE_SRC/worlds/." "$SCENE/worlds/" || { echo "scene world deploy failed"; exit 2; }
  cp -f "$SCENE_SRC/flight_plan.json" "$SCENE/" || { echo "flight_plan deploy failed"; exit 2; }
  SCENE_WORLD=$SCENE/worlds/$M4F_SCENE.sdf
  [ -f "$SCENE_WORLD" ] || { echo "world missing: $SCENE_WORLD"; exit 2; }
  M4F_SPAWN=$(python3 -c "
import json,sys
p = json.load(open(sys.argv[1]))
s = p['spawn_enu']
print(f'{s[0]} {s[1]} 0.2')" "$SCENE/flight_plan.json") || exit 2
  PLAN_ARG="--plan $SCENE/flight_plan.json"
  echo "[scene] deployed $M4F_SCENE ($(du -sh "$SCENE" | cut -f1)) spawn=($M4F_SPAWN)"
fi

kill_sim() {
  pkill -9 -f fly_fault_case_ex[t] 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  # 等进程真正退净（残留 server 会占世界/端口，下一轮 GPS 永不锁定）
  for w in 1 2 3 4 5 6 7 8 9 10; do
    { pgrep -x px4 >/dev/null || pgrep -f 'gz si[m]' >/dev/null; } 2>/dev/null || break
    sleep 1
  done
  sleep 1
}

preset_params() {
  # $1 = FIFO。全量钉扎(默认值) → 用例覆盖 → save。执行在 px4 shell(经 FIFO)。
  local F=$1 C=$2
  echo "param set EKF2_GPS_CTRL 7" > "$F"      # v1 同款：治 GPS 融合出厂默认污染
  echo "param set SYS_FAILURE_EN 1" > "$F"     # failure 命令总开关（官方要求）
  echo "param set COM_RC_IN_MODE 1" > "$F"     # MAVLink manual control（MAVSDK 流）；set-default 不覆盖 eeprom 污染，必须显式钉
  echo "param set EKF2_MAG_TYPE 0" > "$F"
  echo "param set EKF2_BARO_CTRL 1" > "$F"
  echo "param set COM_RC_LOSS_T 0.5" > "$F"
  echo "param set NAV_RCL_ACT 2" > "$F"
  echo "param set COM_RCL_EXCEPT 0" > "$F"
  echo "param set COM_LOW_BAT_ACT 0" > "$F"
  echo "param set COM_FAIL_ACT_T 0" > "$F"
  sleep 0.3
  case "$C" in
    mag)         echo "param set EKF2_MAG_TYPE 5" > "$F" ;;        # mag 融合全程禁用(启动预置)
    rc_loss)     echo "param set COM_RC_LOSS_T 2.0" > "$F" ;;      # 停流 2s → RCL failsafe(NAV_RCL_ACT=2=RTL)
    battery_rtl) echo "param set COM_LOW_BAT_ACT 3" > "$F" ;;      # critical→RTL, emergency→Land
  esac
  sleep 0.3
  echo "param save" > "$F"
  sleep 3
}

start_sim() {
  local EV=$1 FIFO=$2 C=$3
  kill_sim
  # 票43 场景模式：世界/模型路径/出生位姿换 scene_import 场景；空世界模式行为不变
  if [ -n "${M4F_SCENE:-}" ]; then
    export GZ_SIM_RESOURCE_PATH=$SCENE/models GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    export PX4_GZ_MODEL_POSE="$M4F_SPAWN"
    local WORLD=$SCENE_WORLD
  else
    export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    local WORLD=$PX4/Tools/simulation/gz/worlds/default.sdf
  fi
  . "$BUILD/rootfs/gz_env.sh"
  # 显式世界文件（不传 gz 不会加载物理世界 → 无传感器数据，EKF 永不锁定）
  export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1
  gz sim -s -r -v 2 "$WORLD" > "$EV/gz.log" 2>&1 &
  sleep 12
  cd "$BUILD"
  # stdbuf 行缓冲：px4.log 实时可见（否则块缓冲在 kill -9 时全丢，日志 0 字节无法排障）
  timeout $PX4_TIMEOUT stdbuf -oL -eL ./bin/px4 < "$FIFO" > "$EV/px4.log" 2>&1 &
  sleep 25
  preset_params "$FIFO" "$C"
  # 启动自检：px4 日志尺寸 + gz navsat 话题存在性（GPS 数据源是否就绪）
  echo "[selfcheck] px4.log=$(wc -c < "$EV/px4.log")B navsat_topics=$(gz topic -l 2>/dev/null | grep -c navsat) px4_alive=$(pgrep -xc px4)" | tee -a "$EV/selfcheck.log"
  # px4 偶发静默不启动（banner 都没有），快速失败换一次启动
  if ! grep -aq "px4 starting" "$EV/px4.log" 2>/dev/null; then
    echo "[!] px4 no banner, restart"
    pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; sleep 2
    gz sim -s -r -v 2 "$WORLD" >> "$EV/gz.log" 2>&1 &
    sleep 12
    timeout $PX4_TIMEOUT stdbuf -oL -eL ./bin/px4 < "$FIFO" >> "$EV/px4.log" 2>&1 &
    sleep 25
    preset_params "$FIFO" "$C"
    grep -aq "px4 starting" "$EV/px4.log" 2>/dev/null || { echo "[!] px4 still no banner"; return 1; }
  fi
  if ! grep -aq "Startup script" "$EV/px4.log" 2>/dev/null; then
    echo "[!] px4 boot incomplete (no Startup script line)"
  fi
}

run_case() {
  local C=$1
  local TAG="${EV_PREFIX}_$C"
  local EV=$EV_BASE/$TAG
  mkdir -p "$EV"
  echo "########## M4F-EXT case: $C -> $EV ##########"

  mkdir -p "$HOME/sim2real/m4f_ev"
  FIFO="$HOME/sim2real/m4f_ev/px4_in.fifo"
  rm -f "$FIFO"; mkfifo "$FIFO" || { echo "[!] mkfifo failed"; return 1; }
  exec 9<>"$FIFO"

  # 健康锁定偶发失败（EKF/mavsdk 竞态），每个 attempt 完整重启 sim 栈
  local RC=2
  local EXTRA_ARGS=""
  case "$C" in
    rc_loss|battery_rtl) EXTRA_ARGS="--stop-on-failsafe" ;;  # failsafe 接管后停发 setpoint，不与 RTL 抢控
  esac
  for att in 1 2; do
    start_sim "$EV" "$FIFO" "$C"
    timeout $FLY_TIMEOUT stdbuf -oL -eL python3 "$M4F_PY/fly_fault_case_ext.py" --case "$C" \
      --trace "$EV/trace.csv" --markers "$EV/markers.json" --inject-t 18 \
      --fifo "$FIFO" $PLAN_ARG $EXTRA_ARGS 2>&1 | tee "$EV/run.log"
    RC=${PIPESTATUS[0]}
    if [ "$RC" = "0" ] || [ "$RC" = "1" ]; then break; fi
    echo "[!] flight rc=$RC attempt $att, restarting sim"
  done

  kill_sim
  exec 9>&- 2>/dev/null || true
  local ULOG
  ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
  if [ -n "$ULOG" ]; then cp "$ULOG" "$EV/$TAG.ulg"; echo "[ok] ulog -> $TAG.ulg"; fi

  # 指标（WSL 侧 pyulog，含 STATUSTEXT 双钟对齐与 failsafe 断言）+ px4.log 注入回执
  python3 "$M4F_PY/fault_metrics_ext.py" --case "$C" \
    --ulg "$EV/$TAG.ulg" --trace "$EV/trace.csv" --markers "$EV/markers.json" \
    --px4log "$EV/px4.log" --out "$EV/metrics.json" 2>&1 | tail -40

  echo "[case $C done rc=$RC]"
  return "$RC"
}

OK=0
TOTAL=0
for C in $RUN_CASES; do
  TOTAL=$((TOTAL+1))
  if run_case "$C"; then OK=$((OK+1)); else echo "[!] case $C failed"; fi
done
echo "########## M4F-EXT done: $OK/$TOTAL case(s) ok ##########"

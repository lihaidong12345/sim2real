#!/usr/bin/env bash
# M4F 一键闭环：run_m4f.sh <gps|motor|all> — gz headless(空世界) + px4 SITL + 飞行注入 + ulog/trace 回收 + 指标
# 用法: MSYS_NO_PATHCONV=1 wsl -d Ubuntu-24.04 -u dev -- bash /mnt/c/<仓库路径>/scripts/linux/run_m4f.sh gps
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"  # 仓库根（脚本位置上溯两级；SIM2REAL_ROOT 可覆盖）
PX4=$HOME/sim2real/third_party/PX4-Autopilot
M4F=$ROOT/code/m4f
BUILD=$PX4/build/px4_sitl_default
CASES=${1:-all}
EV_BASE=$ROOT/.scratch/evidence

kill_sim() {
  pkill -9 -f fly_fault_cas[e] 2>/dev/null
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

start_sim() {
  local EV=$1 FIFO=$2
  kill_sim
  export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
  . "$BUILD/rootfs/gz_env.sh"
  # 显式空世界（不传世界文件 gz 不会加载物理世界 → 无传感器数据，EKF 永不锁定）
  export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1
  gz sim -s -r -v 2 "$PX4/Tools/simulation/gz/worlds/default.sdf" > "$EV/gz.log" 2>&1 &
  sleep 12
  cd "$BUILD"
  # stdbuf 行缓冲：px4.log 实时可见（否则块缓冲在 kill -9 时全丢，日志 0 字节无法排障）
  timeout 420 stdbuf -oL -eL ./bin/px4 < "$FIFO" > "$EV/px4.log" 2>&1 &
  sleep 25
  # 治本：本构建 EKF2_GPS_CTRL 出厂默认可能是 0（GPS 融合关）→ 每次启动显式开 GPS 融合并存盘
  echo "param set EKF2_GPS_CTRL 7" > "$FIFO"
  echo "param save" > "$FIFO"
  sleep 3
  # 启动自检：px4 日志尺寸 + gz navsat 话题存在性（GPS 数据源是否就绪）
  echo "[selfcheck] px4.log=$(wc -c < "$EV/px4.log")B navsat_topics=$(gz topic -l 2>/dev/null | grep -c navsat) px4_alive=$(pgrep -xc px4)" | tee -a "$EV/selfcheck.log"
  # px4 偶发静默不启动（banner 都没有），快速失败换一次启动
  if ! grep -aq "px4 starting" "$EV/px4.log" 2>/dev/null; then
    echo "[!] px4 no banner, restart"
    pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; sleep 2
    gz sim -s -r -v 2 "$PX4/Tools/simulation/gz/worlds/default.sdf" >> "$EV/gz.log" 2>&1 &
    sleep 12
    timeout 420 stdbuf -oL -eL ./bin/px4 < "$FIFO" >> "$EV/px4.log" 2>&1 &
    sleep 25
    grep -aq "px4 starting" "$EV/px4.log" 2>/dev/null || { echo "[!] px4 still no banner"; return 1; }
  fi
  if ! grep -aq "Startup script" "$EV/px4.log" 2>/dev/null; then
    echo "[!] px4 boot incomplete (no Startup script line)"
  fi
}

run_case() {
  local C=$1
  local TAG="m4f_$C"
  local EV=$EV_BASE/$TAG
  mkdir -p "$EV"
  echo "########## M4F case: $C -> $EV ##########"

  mkdir -p "$HOME/sim2real/m4f_ev"
  FIFO="$HOME/sim2real/m4f_ev/px4_in.fifo"
  rm -f "$FIFO"; mkfifo "$FIFO" || { echo "[!] mkfifo failed"; return 1; }
  exec 9<>"$FIFO"

  # 健康锁定偶发失败（EKF/mavsdk 竞态），每个 attempt 完整重启 sim 栈
  for att in 1 2; do
    start_sim "$EV" "$FIFO"
    timeout 400 stdbuf -oL -eL python3 "$M4F/fly_fault_case.py" --case "$C" \
      --trace "$EV/trace.csv" --markers "$EV/markers.json" --inject-t 18 \
      --fifo "$FIFO" 2>&1 | tee "$EV/run.log"
    RC=${PIPESTATUS[0]}
    if [ "$RC" = "0" ] || [ "$RC" = "1" ]; then break; fi
    echo "[!] flight rc=$RC attempt $att, restarting sim"
  done

  kill_sim
  exec 9>&- 2>/dev/null || true
  local ULOG
  ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
  if [ -n "$ULOG" ]; then cp "$ULOG" "$EV/$TAG.ulg"; echo "[ok] ulog -> $TAG.ulg"; fi

  # 指标（WSL 侧 pyulog）+ px4.log 注入回执
  python3 "$M4F/fault_metrics.py" --case "$C" \
    --ulg "$EV/$TAG.ulg" --trace "$EV/trace.csv" --markers "$EV/markers.json" \
    --px4log "$EV/px4.log" --out "$EV/metrics.json" 2>&1 | tail -30

  echo "[case $C done rc=$RC]"
  return "$RC"
}

OK=0
if [ "$CASES" = "gps" ] || [ "$CASES" = "all" ]; then run_case gps && OK=$((OK+1)) || echo "[!] gps case failed"; fi
if [ "$CASES" = "battery" ] || [ "$CASES" = "all" ]; then run_case battery && OK=$((OK+1)) || echo "[!] battery case failed"; fi
if [ "$CASES" = "motor" ] || [ "$CASES" = "all" ]; then run_case motor && OK=$((OK+1)) || echo "[!] motor case failed"; fi
echo "########## M4F done: $OK case(s) ok ##########"

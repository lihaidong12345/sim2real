#!/usr/bin/env bash
# M2a I6: 一键全自动闭环（WSL 内运行，单命令跑通 N 轮「优化→下发→执行→回流→指标→参数修正」）
# 用法: MSYS_NO_PATHCONV=1 wsl -d Ubuntu-24.04 -u dev -- bash /mnt/c/<仓库路径>/scripts/linux/run_m2a.sh [轮数，默认3]
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"  # 仓库根（脚本位置上溯两级；SIM2REAL_ROOT 可覆盖）
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$ROOT/code/sim_scene
M2A=$ROOT/code/m2a
EV=$ROOT/.scratch/evidence/m2a_loop
BUILD=$PX4/build/px4_sitl_default
N=${1:-3}
mkdir -p "$EV"

kill_sim() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  sleep 2
}

kill_sim
printf '{"hold_s": 2.0, "inspect_speed": 5.0, "fly_visits": false}\n' > "$EV/params.json"
printf '{"history":[],"best_time":null,"no_improve":0}\n' > "$EV/history.json"

for i in $(seq 1 "$N"); do
  TAG=iter$i
  echo "########## 迭代 $i / $N ##########"
  python3 "$M2A/optimize.py" --params "$EV/params.json" \
    --targets "$SCENE/waypoints/targets_v0.csv" \
    --out "$EV/$TAG.waypoints" --report "$EV/${TAG}_opt.json" || exit 1

  ok=0
  for att in 1 2; do
    kill_sim
    export GZ_SIM_RESOURCE_PATH=$SCENE/models
    export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    . "$BUILD/rootfs/gz_env.sh"
    export PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
    export GZ_IP=127.0.0.1 HEADLESS=1 GZ_VERBOSE=1

    gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EV/${TAG}_gz.log" 2>&1 &
    GZPID=$!
    sleep 12
    cd "$BUILD"
    timeout 420 ./bin/px4 > "$EV/${TAG}_px4.log" 2>&1 < /dev/null &
    PXPID=$!
    sleep 25
    if ! kill -0 $PXPID 2>/dev/null; then echo "[!] px4 died at boot, retry env"; kill_sim; continue; fi

    timeout 600 python3 "$M2A/run_mission.py" "$EV/$TAG.waypoints" \
      --trace "$EV/${TAG}_trace.csv" 2>&1 | tee "$EV/${TAG}_run.log"
    RC=${PIPESTATUS[0]}

    kill_sim
    ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
    if [ -n "$ULOG" ]; then cp "$ULOG" "$EV/$TAG.ulg"; echo "[ok] ulog -> $TAG.ulg"; fi

    if [ "$RC" = "0" ]; then ok=1; break; fi
    echo "[!] 迭代 $i 尝试 $att 失败 RC=$RC，重试"
  done
  if [ $ok != 1 ]; then echo "[!!] 迭代 $i 两次尝试均失败，中止闭环"; kill_sim; exit 2; fi

  python3 "$M2A/metrics.py" "$EV/${TAG}_trace.csv" \
    --targets "$SCENE/waypoints/targets_v0.csv" --out "$EV/${TAG}_metrics.json" | tail -4 || exit 1
  # 轨迹退化哨兵（记录协程曾被打断）：mission_s<30 时改用 ulog 作指标源
  TS=$(python3 -c "import json;print(json.load(open('$EV/${TAG}_metrics.json'))['time']['mission_s'])")
  if python3 -c "exit(0 if float('$TS') < 30 else 1)"; then
    echo "[!] trace 退化（${TS}s），改用 ulog 指标"
    python3 "$M2A/metrics.py" "$EV/$TAG.ulg" \
      --targets "$SCENE/waypoints/targets_v0.csv" --out "$EV/${TAG}_metrics.json" | tail -4
  fi
  python3 "$M2A/correct.py" --metrics "$EV/${TAG}_metrics.json" \
    --params "$EV/params.json" --history "$EV/history.json" --next "$EV/params_next.json"
  CODE=$?
  cp "$EV/params_next.json" "$EV/params.json"
  if [ $CODE = 2 ]; then echo "[i] 连续无改进，提前收敛"; break; fi
done

echo "########## 闭环总结 ##########"
python3 - "$EV/history.json" <<'PYEOF'
import json, sys
h = json.load(open(sys.argv[1], encoding='utf-8'))
print(f"{'轮':<4}{'cov@5m':>8}{'cov@3m':>8}{'耗时 s':>10}  决策")
for i, r in enumerate(h['history'], 1):
    print(f"{i:<4}{r['cov5']:>6}/15{r['cov3']:>6}/15{r['time_s']:>11.1f}  {r['decision']}")
bt = h.get('best_time')
if bt:
    print(f"最优: {bt:.1f}s（基线 254.8s → 提升 {(1-bt/254.8)*100:.0f}%）")
PYEOF
kill_sim
echo "LOOP DONE — 证据目录: $EV"

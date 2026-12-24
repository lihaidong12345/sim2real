#!/usr/bin/env bash
# 票43 平台 M2a 场景泛化（v1 run_m2a.sh 平行版，v1 一字不改；M3 m3_scene_flight.sh 同模式）。
# 场景模式闭环 = flight_plan 环航点策略档位搜索（baseline 标称 / fast 直通 / slow 慢巡），
# 每轮「候选航线 → v1 run_mission.py 实飞 → v1 metrics.py 世界系覆盖 → 修正器择次档」，
# 字典序择优（覆盖@5m 优先、耗时次之），全档试毕提前收敛。
# 链路: assets/scenes/<scene>(scene_import 产物) → ext4 部署 → gz sim(<scene>.sdf, CoACD 碰撞)
#       → PX4(gz_x500 落地出生) → MAVSDK mission(LLA, ORIGIN=world spherical) → 证据回拷
# env 下发: M2A_SCENE=场景名 M2A_SCENE_SRC=Windows 资产 WSL 路径 M2A_EV_NAME=证据目录
# 用法: bash m2a_scene_flight.sh [轮数 1-5，默认 1] [单轮 mission 超时s，默认 300]
set -u

ROOT="${SIM2REAL_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../../../.." && pwd)}"  # 仓库根（脚本位置上溯六级；SIM2REAL_ROOT 可覆盖）
PLATFORM_ASSETS=$ROOT/code/platform/backend/app/runners/assets
M2A=$ROOT/code/m2a
SCENE_NAME=${M2A_SCENE:?M2A_SCENE required}
SCENE_SRC=${M2A_SCENE_SRC:?M2A_SCENE_SRC required}
PX4=$HOME/sim2real/third_party/PX4-Autopilot
PSCENES=$HOME/sim2real/platform_scenes
SCENE=$PSCENES/$SCENE_NAME
EV=$ROOT/.scratch/evidence/${M2A_EV_NAME:-m2a_scene}  # NTFS（trace 直写，runner 遥测桥尾随同源）
EVW=$HOME/sim2real/m2a_ev/run_$(date +%H%M%S)         # 运行期工作目录（ext4）
BUILD=$PX4/build/px4_sitl_default
N=${1:-1}
MISSION_TIMEOUT=${2:-300}
mkdir -p "$EVW" "$EV"

kill_all() {
  pkill -TERM -f 'bin/px4' 2>/dev/null
  for w in 1 2 3 4 5; do pgrep -x px4 >/dev/null 2>&1 || break; sleep 1; done
  pkill -9 -f 'bin/px4' 2>/dev/null
  pkill -9 -f 'gz si[m]' 2>/dev/null
  pkill -9 -f mavsdk_serve[r] 2>/dev/null
  sleep 2
}
kill_all

# ===== 场景部署（同 m3_scene_flight.sh：model 重命名为 models/<scene> 供 gz uri 解析）=====
rm -rf "$SCENE"
mkdir -p "$PSCENES" "$SCENE/models" "$SCENE/worlds"
cp -r "$SCENE_SRC/model" "$SCENE/models/$SCENE_NAME" || { echo "scene model deploy failed"; exit 2; }
cp -r "$SCENE_SRC/worlds/." "$SCENE/worlds/" || { echo "scene world deploy failed"; exit 2; }
cp -f "$SCENE_SRC/flight_plan.json" "$SCENE/" || { echo "flight_plan deploy failed"; exit 2; }
WORLD=$SCENE/worlds/$SCENE_NAME.sdf
[ -f "$WORLD" ] || { echo "world missing: $WORLD"; exit 2; }
PLAN=$SCENE/flight_plan.json
echo "[scene] deployed $SCENE_NAME ($(du -sh "$SCENE" | cut -f1))"

# ===== 出生 = flight_plan 安全选址 (x,y) + 落地 z=0.2（与 M2b 场景口径一致）=====
# MAVSDK mission 用 LLA 绝对坐标，与出生位姿无关；落地出生只为 boot 确定与实拍观感
SPAWN=$(python3 -c "
import json,sys
p = json.load(open(sys.argv[1]))
s = p['spawn_enu']
print(f'{s[0]} {s[1]} 0.2')" "$PLAN")
echo "[scene] spawn pose: $SPAWN"

set +u
source /opt/ros/jazzy/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=$SCENE_NAME PX4_GZ_WORLDS=$SCENE/worlds
export PX4_GZ_MODEL_POSE="$SPAWN"
export GZ_IP=127.0.0.1 HEADLESS=1
export PYTHONUNBUFFERED=1
export LIBGL_ALWAYS_SOFTWARE=1

# ===== 覆盖目标（世界系，与 metrics.py ORIGIN 常量同帧；全程只生成一次）=====
python3 "$PLATFORM_ASSETS/m2a_scene_optimize.py" targets --plan "$PLAN" \
  --out "$EVW/targets.csv" || exit 3

POLICY=baseline
RC=1
for i in $(seq 1 "$N"); do
  TAG=iter$i
  echo "########## M2a 场景迭代 $i / $N（policy=$POLICY）##########"
  python3 "$PLATFORM_ASSETS/m2a_scene_optimize.py" candidate --plan "$PLAN" --world "$WORLD" \
    --policy "$POLICY" --out "$EVW/$TAG.waypoints" || exit 3

  ok=0
  for att in 1 2; do
    kill_all
    gz sim -s -r -v 2 "$WORLD" > "$EVW/${TAG}_gz.log" 2>&1 &
    sleep 12
    cd "$BUILD"
    timeout $((MISSION_TIMEOUT + 180)) ./bin/px4 > "$EVW/${TAG}_px4.log" 2>&1 < /dev/null &
    PXPID=$!
    sleep 25
    if ! kill -0 $PXPID 2>/dev/null; then echo "[!] px4 died at boot, retry"; kill_all; continue; fi

    timeout "$MISSION_TIMEOUT" python3 "$M2A/run_mission.py" "$EVW/$TAG.waypoints" \
      --trace "$EV/${TAG}_trace.csv" 2>&1 | tee "$EVW/${TAG}_run.log"
    RC=${PIPESTATUS[0]}

    kill_all
    ULOG=$(ls -t "$BUILD"/rootfs/log/*/*.ulg 2>/dev/null | head -1)
    if [ -n "$ULOG" ]; then cp "$ULOG" "$EV/$TAG.ulg"; echo "[ok] ulog -> $TAG.ulg"; fi
    if [ "$RC" = "0" ]; then ok=1; break; fi
    echo "[!] 迭代 $i 尝试 $att 失败 RC=$RC，重试"
  done
  if [ $ok != 1 ]; then echo "[!!] 迭代 $i 两次尝试均失败，中止闭环"; exit 2; fi

  python3 "$M2A/metrics.py" "$EV/${TAG}_trace.csv" --targets "$EVW/targets.csv" \
    --out "$EVW/${TAG}_metrics.json" | tail -4 || exit 3
  # policy 写入指标（correct 按档记账）
  python3 -c "
import json
p='$EVW/${TAG}_metrics.json'
m=json.load(open(p,encoding='utf-8')); m['policy']='$POLICY'
json.dump(m,open(p,'w',encoding='utf-8'),ensure_ascii=False,indent=2)"
  cp -f "$EVW/${TAG}_metrics.json" "$EV/" 2>/dev/null || true
  cp -f "$EVW/$TAG.waypoints" "$EV/" 2>/dev/null || true

  python3 "$PLATFORM_ASSETS/m2a_scene_optimize.py" correct \
    --metrics "$EVW/${TAG}_metrics.json" --history "$EVW/history.json" \
    --next "$EVW/params_next.json"
  CODE=$?
  cp -f "$EVW/history.json" "$EV/" 2>/dev/null || true
  if [ $CODE = 2 ]; then echo "[i] 全档试毕，提前收敛"; break; fi
  POLICY=$(python3 -c "import json;print(json.load(open('$EVW/params_next.json'))['policy'])")
done

cp -f "$EVW/targets.csv" "$EV/" 2>/dev/null || true
echo "M2A_SCENE_DONE — 证据: $EV"
exit 0

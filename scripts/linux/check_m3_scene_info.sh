#!/usr/bin/env bash
# M3-I1: 场景模型加载正面确认——scene/info 中统计 replica_office_0 的几何
set -uo pipefail
ROOT="$HOME/sim2real"
SCENE="$ROOT/sim_scene"
EV="$ROOT/m3_ev/world_load"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export GZ_SIM_RESOURCE_PATH="$SCENE/models"

gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EV/confirm_server.log" 2>&1 &
GZPID=$!
sleep 25

for i in 1 2 3; do
  timeout 25 gz service -s /world/m3_office0/scene/info \
    --reqtype gz.msgs.Scene --reptype gz.msgs.Scene --timeout 5000 --req '' > "$EV/scene_info.txt" 2>&1
  sz=$(wc -c < "$EV/scene_info.txt")
  echo "try $i: scene_info bytes=$sz"
  [ "$sz" -gt 1000 ] && break
  sleep 5
done
echo "=== 服务清单（world 相关）==="
timeout 15 gz service -l 2>/dev/null | grep -E "m3_office0|typespec" | head -8

kill $GZPID 2>/dev/null
pkill -f "gz sim.*m3_office0" 2>/dev/null
sleep 2
pkill -9 -f "ruby.*gz" 2>/dev/null
echo done

#!/usr/bin/env bash
# M3: 世界加载统计确认（model_count）+ 干净收尾（按 PID，防 pkill 自匹配）
set -uo pipefail
ROOT="$HOME/sim2real"
SCENE="$ROOT/sim_scene"
EV="$ROOT/m3_ev/world_load"
set +u; source /opt/ros/jazzy/setup.bash; set -u
export GZ_SIM_RESOURCE_PATH="$SCENE/models"

gz sim -s -r -v 2 "$SCENE/worlds/m3_office0.sdf" > "$EV/confirm_server.log" 2>&1 &
GZPID=$!
sleep 20

timeout 15 gz topic -e -t /world/m3_office0/stats -n 1 > "$EV/stats.txt" 2>&1
echo "--- stats 关键字段 ---"
grep -E "model_count|real_time_factor" "$EV/stats.txt" | head -4

kill $GZPID 2>/dev/null
sleep 2
kill -9 $GZPID 2>/dev/null
# ruby 服务端是 gz sim 的子进程，按进程组兜底（负 PID = 进程组，避开自匹配）
kill -9 -- -$GZPID 2>/dev/null
echo done

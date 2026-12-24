#!/usr/bin/env bash
# M4F 地面探针：起 sim+px4（不起飞），验证 shell 通道与 failure 命令回显
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
BUILD=$PX4/build/px4_sitl_default
EV=$ROOT/.scratch/evidence/m4f_probe
mkdir -p "$EV"

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 -f mavsdk_serve[r] 2>/dev/null; sleep 2
export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1
gz sim -s -r -v 2 "$PX4/Tools/simulation/gz/worlds/default.sdf" > "$EV/gz.log" 2>&1 &
sleep 12
cd "$BUILD"
sleep infinity | timeout 180 ./bin/px4 > "$EV/px4.log" 2>&1 &
sleep 25

python3 "$ROOT/code/m4f/probe_shell.py" 2>&1 | tee "$EV/probe.log"

sleep 2
pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 -f mavsdk_serve[r] 2>/dev/null
echo "[probe session done]"

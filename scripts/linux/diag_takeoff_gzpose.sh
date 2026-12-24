#!/usr/bin/env bash
# M2a 起飞失败定位：实飞 + Gazebo 真值位姿同步观测（单次调用内完成，无 /tmp）
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
PX4=$HOME/sim2real/third_party/PX4-Autopilot
SCENE=$ROOT/code/sim_scene
M2A=$ROOT/code/m2a
EV=$ROOT/.scratch/evidence
BUILD=$PX4/build/px4_sitl_default
TAG=diag1

pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null; pkill -9 -f mavsdk_serve[r] 2>/dev/null; sleep 1

export GZ_SIM_RESOURCE_PATH=$SCENE/models
export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 PX4_GZ_WORLD=powerline_inspection PX4_GZ_WORLDS=$SCENE/worlds
export GZ_IP=127.0.0.1 HEADLESS=1

gz sim -s -r -v 2 "$SCENE/worlds/powerline_inspection.sdf" > "$EV/m2a_${TAG}_gz.log" 2>&1 &
GZPID=$!
sleep 12

echo "=== [1] 世界话题数（px4 之前）: $(timeout 10 gz topic -l 2>/dev/null | wc -l)"
timeout 10 gz topic -l 2>/dev/null | grep -c 'world/powerline' || true

cd "$BUILD"
timeout 420 ./bin/px4 > "$EV/m2a_${TAG}_px4.log" 2>&1 < /dev/null &
PXPID=$!
sleep 32

echo "=== [2] px4 后话题数: $(timeout 10 gz topic -l 2>/dev/null | wc -l)"
echo "=== [3] x500 话题: $(timeout 10 gz topic -l 2>/dev/null | grep -c 'x500')"
timeout 10 gz topic -l 2>/dev/null | grep 'x500' | head -8

# 后台持续抓 gz 真值位姿（60s，每 0.25s 一条）
timeout 60 gz topic -e -t /world/powerline_inspection/pose/info > "$EV/m2a_${TAG}_gzpose.txt" 2>&1 &
POSEPID=$!

# 起飞触发（不飞全任务，只验证爬升）
timeout 100 python3 - <<'PYEOF' 2>&1 | tee "$EV/m2a_${TAG}_takeoff.log"
import asyncio, time
from mavsdk import System

async def main():
    drone = System()
    await drone.connect(system_address="udp://:14540")
    async for st in drone.core.connection_state():
        if st.is_connected:
            break
    print("CONNECTED", flush=True)
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    print("HEALTH OK", flush=True)
    await asyncio.sleep(3)
    await drone.action.set_takeoff_altitude(27.0)
    await drone.action.arm()
    print("ARMED, taking off ...", flush=True)
    await drone.action.takeoff()
    t0 = time.monotonic()
    last = None
    while time.monotonic() - t0 < 35:
        async for p in drone.telemetry.position():
            last = p
            print(f"t={time.monotonic()-t0:5.1f}s rel_alt={p.relative_altitude_m:6.2f}", flush=True)
            break
        await asyncio.sleep(2)
    print("takeoff probe done", flush=True)

asyncio.run(main())
PYEOF

kill $POSEPID 2>/dev/null
kill $PXPID $GZPID 2>/dev/null; sleep 2
pkill -9 -f 'bin/px4' 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null

echo "=== [4] gz 真值里 x500_0 的位姿轨迹（z 随时间） ==="
python3 - "$EV/m2a_${TAG}_gzpose.txt" <<'PYEOF'
import re, sys
txt = open(sys.argv[1], encoding='utf-8', errors='replace').read()
blocks = txt.split('pose {')
zz = []
for b in blocks:
    m = re.search(r'name: "x500_0"', b)
    if not m:
        continue
    pz = re.search(r'position \{[^}]*z: ([-0-9.]+)', b, re.S)
    if pz:
        zz.append(float(pz.group(1)))
print(f'x500_0 pose 样本: {len(zz)}')
if zz:
    print('z 值域: %.3f .. %.3f（爬升则显著>0）' % (min(zz), max(zz)))
    for i in range(0, len(zz), max(1, len(zz)//10)):
        print('  z=%.3f' % zz[i])
PYEOF
echo "diag done"

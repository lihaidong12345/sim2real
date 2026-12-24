#!/usr/bin/env bash
# rc_loss 诊断：px4 起来后 MAVSDK 发 manual control 流，pxh listener 看 manual_control_input / setpoint 是否在链路上
set -u
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
PX4=$HOME/sim2real/third_party/PX4-Autopilot
BUILD=$PX4/build/px4_sitl_default
EV=/tmp/m4f_diag
mkdir -p $EV
FIFO=$EV/px4_in.fifo
rm -f $FIFO; mkfifo $FIFO
exec 9<>$FIFO

pkill -9 -f mavsdk_serve[r] 2>/dev/null; pkill -9 -f 'bin/px4' 2>/dev/null; sleep 2; pkill -9 -f 'gz si[m]' 2>/dev/null; sleep 3
export GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
. "$BUILD/rootfs/gz_env.sh"
export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1 HEADLESS=1
gz sim -s -r -v 2 "$PX4/Tools/simulation/gz/worlds/default.sdf" > $EV/gz.log 2>&1 &
sleep 10
cd "$BUILD"
./bin/px4 < "$FIFO" > $EV/px4.log 2>&1 &
sleep 20
echo "param set COM_RC_IN_MODE 1" > $FIFO
echo "param set COM_RC_LOSS_T 2.0" > $FIFO
sleep 1

# MAVSDK：连接后发 10s manual control 流
cat > $EV/mc_send.py <<'EOF'
import asyncio, time
from mavsdk import System

async def main():
    drone = System()
    await drone.connect(system_address="udp://:14540")
    async for st in drone.core.connection_state():
        if st.is_connected:
            break
    print("connected, streaming 10s", flush=True)
    t0 = time.monotonic()
    n = 0
    while time.monotonic() - t0 < 10:
        try:
            await drone.manual_control.set_manual_control_input(x=0.0, y=0.0, z=0.5, r=0.0)
            n += 1
        except Exception as e:
            print("send err:", e, flush=True)
        await asyncio.sleep(0.1)
    print(f"sent {n} msgs", flush=True)

asyncio.run(main())
EOF

python3 $EV/mc_send.py > $EV/mc_send.log 2>&1 &
SEND_PID=$!
sleep 5
echo "listener manual_control_input 1" > $FIFO
sleep 2
echo "listener manual_control_setpoint 1" > $FIFO
sleep 2
wait $SEND_PID
kill -9 $(pgrep -x px4) 2>/dev/null; pkill -9 -f 'gz si[m]' 2>/dev/null
echo "=== mc_send.log ==="; cat $EV/mc_send.log
echo "=== listener manual_control_input ==="; grep -A 12 "manual_control_input" $EV/px4.log | head -20
echo "=== listener manual_control_setpoint ==="; grep -A 12 "listener manual_control_setpoint" $EV/px4.log | head -20
echo "=== params ==="; grep -E "COM_RC_IN_MODE|COM_RC_LOSS_T" $EV/px4.log | grep "\*" | tail -3

#!/usr/bin/env python3
"""M3 出生冒烟探针：连 PX4 SITL，采样 NED z 轨迹，回答两个问题——
1) PX4_GZ_MODEL_POSE 空中出生是否生效（起始 z_ned ≈ -spawn_z）
2) 下落着地停在多高（z_home = 着地面世界高度 → 回填环飞 rel 高度）
用法: python3 probe_m3_hold.py [采样秒数, 默认 25]
"""
import asyncio
import sys
import time

from mavsdk import System


async def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
    drone = System()
    print("connecting udp://:14540 ...", flush=True)
    await drone.connect(system_address="udp://:14540")
    got = None

    async def _c():
        nonlocal got
        async for st in drone.core.connection_state():
            if st.is_connected:
                got = True
                return
    await asyncio.wait_for(_c(), 30)
    print("CONNECTED", flush=True)

    samples = []

    async def _collect():
        t0 = time.monotonic()
        async for pv in drone.telemetry.position_velocity_ned():
            t = time.monotonic() - t0
            z = pv.position.north_m, pv.position.east_m, pv.position.down_m
            samples.append((t, z))
            if len(samples) % 20 == 1:
                print(f"t={t:5.1f}s ned=({z[0]:+.2f},{z[1]:+.2f},{z[2]:+.2f})", flush=True)
            if t > dur:
                return

    try:
        # 总时限兜底：遥测流一条不来（如 EKF 无数据）时 async-for 永远不 yield
        await asyncio.wait_for(_collect(), dur + 20)
    except asyncio.TimeoutError:
        print(f"[warn] {dur+20:.0f}s 内遥测流不足（samples={len(samples)}）——检查 EKF/传感器", flush=True)

    if samples:
        zs = [s[1][2] for s in samples]
        tail = [s[1][2] for s in samples if s[0] > dur - 5]
        settle = sum(tail) / len(tail) if tail else zs[-1]
        print(f"SAMPLES={len(samples)} z_start={zs[0]:+.2f} z_min={min(zs):+.2f} "
              f"z_max={max(zs):+.2f} z_settle(末5s均值)={settle:+.2f}", flush=True)
        print(f"SPAWN_OK={zs[0] < -0.3} 着地面世界高度≈{-settle:.2f}m", flush=True)


asyncio.run(main())

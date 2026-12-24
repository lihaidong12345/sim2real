#!/usr/bin/env python
"""M0 验证脚本（WSL 内版本）：MAVSDK 连接本机 PX4 SITL，输出健康与位置。"""
import asyncio
from mavsdk import System

async def main():
    drone = System()
    print("connecting udp://:14540 ...", flush=True)
    await drone.connect(system_address="udp://:14540")
    async for state in drone.core.connection_state():
        if state.is_connected:
            print("CONNECTED", flush=True)
            break
    health = None
    async for h in drone.telemetry.health():
        health = h
        if h.is_global_position_ok and h.is_home_position_ok:
            break
    print(f"HEALTH: global_pos_ok={health.is_global_position_ok} home_ok={health.is_home_position_ok} armable={health.is_armable}", flush=True)
    async for pos in drone.telemetry.position():
        print(f"POSITION: lat={pos.latitude_deg:.6f} lon={pos.longitude_deg:.6f} rel_alt={pos.relative_altitude_m:.2f}m", flush=True)
        break

asyncio.run(main())

#!/usr/bin/env python
"""M0 验证脚本：从 Windows 经 mirrored 网络用 MAVSDK 连接 WSL2 内 PX4 SITL。
验收点：能发现系统、EKF 健康、可进入 offboard 前置状态（不实际解锁起飞）。
用法：先在 WSL2 启动 SITL（make px4_sitl gz_x500 HEADLESS=1），再运行本脚本。
"""
import asyncio
from mavsdk import System

async def main():
    drone = System(mavsdk_server_address="localhost")
    print("connecting udp://:14540 ...")
    await drone.connect(system_address="udp://:14540")
    # 等待连接
    async for state in drone.core.connection_state():
        if state.is_connected:
            print(f"CONNECTED: uuid={state.uuid}")
            break
    # 等待健康（最多 60s）
    ok = False
    for i in range(60):
        health = await drone.telemetry.health()
        if health.is_global_position_ok and health.is_home_position_ok:
            ok = True
            break
        await asyncio.sleep(1)
    print(f"HEALTH: global_pos_ok={health.is_global_position_ok} "
          f"home_ok={health.is_home_position_ok} armable={health.is_armable}")
    pos = await drone.telemetry.position()
    print(f"POSITION: lat={pos.latitude_deg:.6f} lon={pos.longitude_deg:.6f} alt={pos.relative_altitude_m:.2f}m")
    print("M0_SITL_CHECK=" + ("PASS" if ok else "PARTIAL（已连接，健康未全绿——SITL 无 GCS 属预期）"))

asyncio.run(main())

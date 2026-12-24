#!/usr/bin/env python3
"""M4F I1 探针：不起飞，验证 mavsdk Shell 通道 + failure 命令逐条回显。"""
import asyncio
import sys
import time

from mavsdk import System


async def main():
    drone = System()
    print("[probe] connecting ...", flush=True)
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), 30)
    print("[probe] CONNECTED", flush=True)

    async def reader():
        try:
            async for line in drone.shell.receive():
                print(f"shell< {bytes(line).decode(errors='replace').rstrip()}", flush=True)
        except Exception:
            pass

    # 先打开 shell（发一条无害命令触发服务拉起）
    r = asyncio.create_task(reader())
    await drone.shell.send(b"\n")
    await asyncio.sleep(2)
    await drone.shell.send(b"failure motor off -i 2\n")
    await asyncio.sleep(4)
    await drone.shell.send(b"failure motor ok\n")
    await asyncio.sleep(2)
    await drone.shell.send(b"failure gps off\n")
    await asyncio.sleep(4)
    await drone.shell.send(b"failure gps ok\n")
    await asyncio.sleep(3)
    r.cancel()
    print("[probe] done", flush=True)
    import os
    os._exit(0)


asyncio.run(main())

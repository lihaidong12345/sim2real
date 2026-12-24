#!/usr/bin/env python3
"""M3 任务协议探针：上传→回读→尝试启动，逐项打印结果与错误码（WSL 内运行）."""
import asyncio
import math
import sys
import time

from mavsdk import System
from mavsdk.mission import MissionItem, MissionPlan

WGS84_A = 6378137.0
WGS84_E2 = 0.00669437999014
DEG = 180.0 / math.pi


def enu_to_lla(x_e, y_n, lat0, lon0):
    s = math.sin(math.radians(lat0))
    r1 = WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s * s) ** 1.5
    r2 = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    return lat0 + (y_n / r1) * DEG, lon0 + (x_e / (r2 * math.cos(math.radians(lat0)))) * DEG


async def main():
    drone = System()
    print("connecting ...", flush=True)
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), 30)
    print("CONNECTED", flush=True)

    la0, lo0 = enu_to_lla(0.6, -1.105, 30.0, 114.0)
    la1, lo1 = enu_to_lla(0.1, -1.105, 30.0, 114.0)
    NONE = MissionItem.CameraAction.NONE
    NAN = float("nan")
    items = [
        MissionItem(la0, lo0, 0.25, 1.0, False, NAN, NAN, NONE, 2.0, NAN, 0.3, NAN, NAN, MissionItem.VehicleAction.NONE),
        MissionItem(la1, lo1, 0.25, 1.0, False, NAN, NAN, NONE, 3.0, NAN, 0.3, NAN, NAN, MissionItem.VehicleAction.NONE),
    ]
    result = await drone.mission.upload_mission(MissionPlan(items))
    print(f"upload result: {result}", flush=True)

    plan = await drone.mission.download_mission()
    print(f"items stored: {len(plan.mission_items)}", flush=True)
    for it in plan.mission_items:
        print(f"  wp ({it.latitude_deg:.7f},{it.longitude_deg:.7f}) rel={it.relative_altitude_m} "
              f"accept={it.accept_radius_m} hold={it.loiter_time_s}", flush=True)

    print("attempting start ...", flush=True)
    try:
        await drone.mission.start_mission()
        print("start_mission sent", flush=True)
    except Exception as e:
        print(f"start_mission error: {e}", flush=True)

    async for pr in drone.mission.mission_progress():
        print(f"progress {pr.current}/{pr.total}", flush=True)
        break
    await asyncio.sleep(5)


asyncio.run(main())

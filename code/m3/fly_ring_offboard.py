#!/usr/bin/env python3
"""M3-I2: OFFBOARD 环飞——室内真实场景的航点飞行（票据 13）.

流程: connect → health → offboard 流式设定点(保持当前) → arm → 爬升到环飞高度
      → 8 点环 + 回环心（每点悬停）→ 下降 → land → 落地确认
坐标系: PX4 local NED（原点=home=空中出生点 世界 z=1.0）。
      x_ned = y_scene(北), y_ned = x_scene(东), z_ned = 1.0 - z_world
轨迹全程写 trace CSV（t_s, phase, x_ned, y_ned, z_ned, seq）。
用法: python3 fly_ring_offboard.py --trace <out.csv>
"""
import argparse
import asyncio
import csv
import math
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw
from mavsdk.telemetry import LandedState

# 环飞设计（process_mesh.py 自由空间分析 + 碰撞地板箱顶 z=0.2）
HOME_WORLD_Z = 1.0          # 空中出生点（PX4 local 原点）
RING_Z_NED = -0.25          # 世界 z=1.25（飞行带 0.47..1.67 中上部）
RING_CENTER = (0.1, -1.105)  # 场景坐标 (x_east, y_north)
RING_R = 0.5
RING_POINTS = [(RING_CENTER[0] + RING_R * i, RING_CENTER[1] + RING_R * j)
               for i, j in ((1, 0), (0.707, -0.707), (0, -1), (-0.707, -0.707),
                            (-1, 0), (-0.707, 0.707), (0, 1), (0.707, 0.707))]
HOLD_S = 1.5
SPEED_MPS = 1.0


def scene_to_ned(x_east: float, y_north: float, z_world: float):
    return y_north, x_east, HOME_WORLD_Z - z_world


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", default="m3_trace.csv")
    args = ap.parse_args()

    drone = System()
    log("connecting udp://:14540 ...")
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), 30)
    log("CONNECTED")

    async def _h():
        async for h in drone.telemetry.health():
            if h.is_global_position_ok and h.is_home_position_ok:
                return
    await asyncio.wait_for(_h(), 60)
    log("health ok")
    await asyncio.sleep(3)

    trace_f = open(args.trace, "w", newline="", encoding="utf-8")
    trace = csv.writer(trace_f)
    trace.writerow(["t_s", "phase", "x_ned", "y_ned", "z_ned", "seq"])

    # 室内速度限制：OFFBOARD 位置指令默认巡航 ~12m/s，0.5m 间距环会变成暴力跳飞（票据 13 run2 实测）
    for name, val in (("MPC_XY_VEL_MAX", 1.0), ("MPC_XY_CRUISE", 1.0),
                      ("MPC_Z_VEL_MAX_UP", 0.8), ("MPC_Z_VEL_MAX_DN", 0.7)):
        await drone.param.set_param_float(name, val)
    log("indoor speed limits set (xy 1.0 / up 0.8 / dn 0.7 m/s)")

    async def log_positions():
        t0 = time.monotonic()
        async for pv in drone.telemetry.position_velocity_ned():
            p = pv.position
            trace.writerow([round(time.monotonic() - t0, 2), phase_box[0],
                            round(p.north_m, 3), round(p.east_m, 3), round(p.down_m, 3), seq_box[0]])
            trace_f.flush()

    phase_box = ["idle"]
    seq_box = [0]
    logger = asyncio.create_task(log_positions())

    # 当前位置（着地面，世界 z≈0.2 → z_ned≈+0.8）
    cur = None
    async for pv in drone.telemetry.position_velocity_ned():
        cur = pv.position
        break
    log(f"current ned=({cur.north_m:+.2f},{cur.east_m:+.2f},{cur.down_m:+.2f})")

    # OFFBOARD 启动三件套：先流式设定点（保持原位）→ start → arm
    phase_box[0] = "offboard_start"
    await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, cur.down_m, 0.0))
    try:
        await drone.offboard.start()
    except OffboardError as e:
        log(f"offboard start rejected: {e._result.result}")
        await drone.offboard.stop()
        raise SystemExit(2)
    await drone.action.arm()
    log("armed in offboard")
    await asyncio.sleep(1)

    async def goto(x_e, y_n, z_w, hold_s, seq, phase):
        """到位门控：流式下发设定点(5Hz)，距目标 <0.25m 才算到位，再悬停 hold_s."""
        phase_box[0] = phase
        seq_box[0] = seq
        xn, yn, zn = scene_to_ned(x_e, y_n, z_w)
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, 0.0))
            cur = None
            async for pv in drone.telemetry.position_velocity_ned():
                cur = pv.position
                break
            if cur is not None and math.hypot(cur.north_m - xn, cur.east_m - yn) < 0.25 \
                    and abs(cur.down_m - zn) < 0.3:
                break
            await asyncio.sleep(0.2)
        t_end = time.monotonic() + hold_s
        while time.monotonic() < t_end:
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, 0.0))
            await asyncio.sleep(0.2)
        log(f"wp{seq}: target scene=({x_e:.2f},{y_n:.2f},{z_w:.2f})")

    # 爬升到环飞高度（环心正上方）
    phase_box[0] = "climb"
    xn, yn, zn = scene_to_ned(RING_CENTER[0], RING_CENTER[1], HOME_WORLD_Z - RING_Z_NED)
    await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, 0.0))
    log(f"climbing to world z={HOME_WORLD_Z - zn:.2f}")
    await asyncio.sleep(4)

    seq = 0
    for i, (xe, yn_) in enumerate(RING_POINTS, 1):
        seq = i
        await goto(xe, yn_, HOME_WORLD_Z - RING_Z_NED, HOLD_S, seq, "ring")
    seq = 9
    await goto(RING_CENTER[0], RING_CENTER[1], HOME_WORLD_Z - RING_Z_NED, 2.0, seq, "ring")

    # 下降到地板上方 0.15m（世界 0.35 → z_ned=0.65），然后退出 offboard 交给 land
    phase_box[0] = "descend"
    xn, yn, zn = scene_to_ned(RING_CENTER[0], RING_CENTER[1], 0.45)
    await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, 0.0))
    log("descending to world z=0.45 ...")
    await asyncio.sleep(5)

    phase_box[0] = "land"
    await drone.offboard.stop()
    await drone.action.land()
    async for s in drone.telemetry.landed_state():
        if s == LandedState.ON_GROUND:
            break
    log("landed")
    await asyncio.sleep(2)
    logger.cancel()
    trace_f.close()
    log(f"trace saved: {args.trace}")
    print("FLY RING OK")


if __name__ == "__main__":
    asyncio.run(main())

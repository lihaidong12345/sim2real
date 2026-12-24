#!/usr/bin/env python3
"""M2a I3: .waypoints 执行器 —— 解析航线 → MAVSDK 下发 PX4 SITL 执行 → 留痕。

用法:
  python3 run_mission.py <file.waypoints> --trace <out.csv>           # 实飞
  python3 run_mission.py <file.waypoints> --dry-run                   # 只解析+坐标转换
流程: connect → health → arm → takeoff(TAKEOFF_ALT) → upload → start
      → 监控 mission_progress（位置轨迹写 trace CSV）→ mission 完成 → land。
"""
import argparse
import asyncio
import csv
import math
import os
import sys
import time

WGS84_A = 6378137.0
WGS84_E2 = 0.00669437999014
DEG = 180.0 / math.pi


def enu_to_lla(x_e, y_n, lat0, lon0, alt0):
    """ENU 米 → WGS84 经纬度（切面近似，500m 范围内毫米级）。z 相对高度由飞控管。"""
    s = math.sin(math.radians(lat0))
    r1 = WGS84_A * (1 - WGS84_E2) / (1 - WGS84_E2 * s * s) ** 1.5
    r2 = WGS84_A / math.sqrt(1 - WGS84_E2 * s * s)
    lat = lat0 + (y_n / r1) * DEG
    lon = lon0 + (x_e / (r2 * math.cos(math.radians(lat0)))) * DEG
    return lat, lon


def parse_waypoints(path):
    """严格解析 .waypoints v1；未知行报错。"""
    cfg = {"origin": None, "takeoff_alt": None, "speed_default": 8.0, "accept_radius": None}
    wps = []
    with open(path, encoding="utf-8") as f:
        for ln, raw in enumerate(f, 1):
            line = raw.split("#")[0].strip()
            if not line:
                continue
            tok = line.split()
            key = tok[0]
            if key == "ORIGIN":
                cfg["origin"] = tuple(float(v) for v in tok[1:4])
            elif key == "TAKEOFF_ALT":
                cfg["takeoff_alt"] = float(tok[1])
            elif key == "SPEED_DEFAULT":
                cfg["speed_default"] = float(tok[1])
            elif key == "ACCEPT_RADIUS":
                # 可选（M3 室内小环飞新增）：到点判定半径 m；缺省 NAN=PX4 默认（~5m，
                # 室内米级环会被"纸面到达"跳过）。M2a 走廊航线不写此行，行为不变
                cfg["accept_radius"] = float(tok[1])
            elif key == "WP":
                x, y, z, hold = (float(v) for v in tok[1:5])
                speed = float(tok[5]) if len(tok) > 5 else None
                fly_through = bool(int(tok[6])) if len(tok) > 6 else False
                wps.append({"x": x, "y": y, "z": z, "hold": hold,
                            "speed": speed, "fly": fly_through})
            else:
                raise ValueError(f"{path}:{ln}: unknown keyword {key!r}")
    if cfg["origin"] is None or cfg["takeoff_alt"] is None:
        raise ValueError("missing ORIGIN / TAKEOFF_ALT")
    if not wps:
        raise ValueError("no WP lines")
    return cfg, wps


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


async def wait_health(drone, timeout_s=60):
    async def _h():
        async for h in drone.telemetry.health():
            if h.is_global_position_ok and h.is_home_position_ok:
                return
    await asyncio.wait_for(_h(), timeout_s)
    log("health ok (global_pos + home)")


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("waypoints")
    ap.add_argument("--trace", default="m2a_trace.csv")
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    cfg, wps = parse_waypoints(args.waypoints)
    lat0, lon0, alt0 = cfg["origin"]
    items_ll = [enu_to_lla(w["x"], w["y"], lat0, lon0, alt0) for w in wps]
    log(f"parsed {len(wps)} WP, origin=({lat0},{lon0},{alt0}), "
        f"takeoff_alt={cfg['takeoff_alt']}, speed_default={cfg['speed_default']}")

    if args.dry_run:
        for w, (la, lo) in zip(wps, items_ll):
            print(f"  ENU({w['x']:7.1f},{w['y']:6.1f},{w['z']:5.1f}) "
                  f"-> LLA({la:.7f},{lo:.7f}) hold={w['hold']} v={w['speed']}")
        print("DRY-RUN OK")
        return

    from mavsdk import System
    from mavsdk.telemetry import LandedState, FlightMode
    from mavsdk.mission import MissionItem, MissionPlan

    NAN = float("nan")
    NONE = MissionItem.CameraAction.NONE
    VNONE = MissionItem.VehicleAction.NONE

    drone = System()
    log("connecting udp://:14540 ...")
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), 30)
    log("CONNECTED")
    await wait_health(drone)
    await asyncio.sleep(3)  # 让 EKF/位置控制器稳定后再解锁（防启动竞态）

    # 轨迹记录（全程）
    trace_f = open(args.trace, "w", newline="", encoding="utf-8")
    trace = csv.writer(trace_f)
    trace.writerow(["t_s", "phase", "lat_deg", "lon_deg", "rel_alt_m", "mission_seq"])

    async def log_positions(phase_box):
        t0 = time.monotonic()
        warned = False
        while True:
            try:
                async for p in drone.telemetry.position():
                    trace.writerow([round(time.monotonic() - t0, 2), phase_box[0],
                                    f"{p.latitude_deg:.7f}", f"{p.longitude_deg:.7f}",
                                    f"{p.relative_altitude_m:.2f}", seq_box[0]])
                    trace_f.flush()
            except asyncio.CancelledError:
                raise
            except Exception as e:
                # /mnt/c 偶发 I/O 错误不允许杀死记录协程（曾致整轮指标退化为 1.4s）
                if not warned:
                    print(f"[warn] trace write error, keep retrying: {e}", flush=True)
                    warned = True
                await asyncio.sleep(0.5)

    seq_box = [0]
    phase_box = ["idle"]
    logger = asyncio.create_task(log_positions(phase_box))

    # 起飞（带一次自动重试：曾见 "Takeoff detected" 但不爬升的启动竞态）
    phase_box[0] = "takeoff"
    log(f"arm + takeoff to {cfg['takeoff_alt']}m ...")

    async def _reached_alt():
        async for pos in drone.telemetry.position():
            if pos.relative_altitude_m >= cfg["takeoff_alt"] - 2.0:
                return pos

    pos = None
    for attempt in (1, 2):
        try:
            await drone.action.set_takeoff_altitude(cfg["takeoff_alt"])
            await drone.action.arm()
            await drone.action.takeoff()
            pos = await asyncio.wait_for(_reached_alt(), 40)
            break
        except asyncio.TimeoutError:
            log(f"takeoff attempt {attempt} no climb, retrying ...")
            try:
                await drone.action.disarm()
            except Exception:
                pass
            await asyncio.sleep(3)
    if pos is None:
        raise SystemExit("takeoff failed twice")
    log(f"climbing done, rel_alt={pos.relative_altitude_m:.1f}m")

    # 等起飞流程完成进入 HOLD（PX4 AUTO_LOITER）：v1.17 在 AUTO_TAKEOFF 进行中会
    # 拒绝 MISSION_START（UserModeIntention 拒绝模式切换）
    async def _loiter():
        async for fm in drone.telemetry.flight_mode():
            if fm == FlightMode.HOLD:
                return
    await asyncio.wait_for(_loiter(), 60)
    await asyncio.sleep(2)
    log("takeoff complete (LOITER), starting mission")

    # 任务上传
    phase_box[0] = "mission"
    mission_items = []
    for w, (la, lo) in zip(wps, items_ll):
        mission_items.append(MissionItem(
            la, lo, w["z"], w["speed"] or cfg["speed_default"], w["fly"],
            NAN, NAN, NONE, w["hold"], NAN,
            cfg["accept_radius"] if cfg["accept_radius"] is not None else NAN,
            NAN, NAN, VNONE))
    await drone.mission.upload_mission(MissionPlan(mission_items))
    log(f"mission uploaded ({len(mission_items)} items), starting ...")
    await drone.mission.start_mission()

    async def _done():
        async for pr in drone.mission.mission_progress():
            seq_box[0] = pr.current
            if pr.current > 0 and pr.current % 5 == 0:
                log(f"mission progress {pr.current}/{pr.total}")
            if pr.total > 0 and pr.current == pr.total:
                return
    t0 = time.monotonic()
    await asyncio.wait_for(_done(), 420)
    log(f"mission finished in {time.monotonic()-t0:.0f}s")

    # 降落
    phase_box[0] = "land"
    log("landing ...")
    await drone.action.land()
    async for s in drone.telemetry.landed_state():
        if s == LandedState.ON_GROUND:
            break
    log("landed")

    await asyncio.sleep(2)
    logger.cancel()
    trace_f.close()
    log(f"trace saved: {args.trace}")
    print("MISSION RUN OK")
    os._exit(0)  # 跳过解释器关停：内嵌 mavsdk_server 的 atexit 清理会挂死（由外层脚本兜底杀）


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except asyncio.TimeoutError as e:
        log(f"TIMEOUT: {e}")
        os._exit(2)

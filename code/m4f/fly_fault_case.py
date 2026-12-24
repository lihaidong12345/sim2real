# M4F · 故障注入用例编排（OFFBOARD 版，M3 环飞同款门控）
# 流程: connect → health → OFFBOARD 起飞爬升 → 方形航线(60m 边×2 圈, 3m/s) → 途中 FIFO 注入故障
#       gps:   param set EKF2_GPS_CTRL 0/7（降级窗口 45s）   motor: failure -i 2 motor off（物理无效见 C21）
#       battery: failure battery off → 低电量 failsafe 降落
# 时间轴: markers 与 trace 同用 time.monotonic（同进程对齐）；ulog 内部时序独立分析
import argparse
import asyncio
import csv
import json
import math
import os
import sys
import time

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw
from mavsdk.telemetry import LandedState

TAKEOFF_D = -15.0          # NED down（15m 高）
LEG = 60.0
LAPS = 2
CRUISE = 3.0
T_INJECT_S = 18.0
RECOVER_S = 45.0
TOTAL_TIMEOUT_S = 260.0
ARRIVAL_R = 2.5
LEG_DEADLINE_S = 70.0

WPS = [(0.0, 0.0), (LEG, 0.0), (LEG, LEG), (0.0, LEG)] * LAPS + [(0.0, 0.0)]


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


class Case:
    def __init__(self, case, markers_path, fifo):
        self.case = case
        self.markers_path = markers_path
        self.fifo = fifo
        self.markers = []
        self.mission_t0 = None
        self.done = False

    def mark(self, event):
        t = time.monotonic()
        rel = None if self.mission_t0 is None else round(t - self.mission_t0, 2)
        self.markers.append({"event": event, "t_monotonic": round(t, 3), "t_rel_mission": rel})
        log(f"MARK: {event} (t={rel}s)")

    def fifo_cmd(self, cmd):
        with open(self.fifo, "w", encoding="utf-8") as f:
            f.write(cmd + "\n")
            f.flush()
        log(f"fifo> {cmd}")

    async def inject_task(self, drone):
        while self.mission_t0 is None:
            await asyncio.sleep(0.2)
        await asyncio.sleep(T_INJECT_S)
        loop = asyncio.get_event_loop()
        if self.case == "gps":
            # gz 后端无 sensor 注入消费者（C21）→ 功能等效：EKF 关 GPS 融合（默认 7）
            self.mark("inject_gps_loss")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_GPS_CTRL 0")
            await asyncio.sleep(RECOVER_S)
            self.mark("inject_gps_restore")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_GPS_CTRL 7")
        elif self.case == "motor":
            # commander FailureInjector：回执/mask 置位；gz 栈无物理执行层（C21）
            self.mark("inject_motor2_off")
            await loop.run_in_executor(None, self.fifo_cmd, "failure -i 2 motor off")
        elif self.case == "battery":
            # battery_simulator 原生支持：电池强制清空 → 低电量 failsafe
            self.mark("inject_battery_off")
            await loop.run_in_executor(None, self.fifo_cmd, "failure battery off")
        self.done = True


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=["gps", "motor", "battery"], required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--markers", required=True)
    ap.add_argument("--fifo", required=True)
    ap.add_argument("--inject-t", type=float, default=T_INJECT_S)
    args = ap.parse_args()
    case = Case(args.case, args.markers, args.fifo)

    drone = System()
    # 看门狗兜 gRPC 注销挂死（health 最长 120s 先触发 SystemExit；200s 兜之后的挂死）
    loop = asyncio.get_event_loop()
    watchdog = loop.call_later(200, lambda: (log("WATCHDOG: hard exit"), os._exit(2)))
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
    try:
        await asyncio.wait_for(_h(), 120)
    except asyncio.TimeoutError:
        with open(args.fifo, "w", encoding="utf-8") as f:
            f.write("commander check\n")
        await asyncio.sleep(4)
        raise SystemExit("health not ok after 120s (see px4.log commander check)")
    watchdog.cancel()
    log("health ok")
    await asyncio.sleep(3)

    trace_f = open(args.trace, "w", newline="", encoding="utf-8")
    trace = csv.writer(trace_f)
    trace.writerow(["t_s", "phase", "north_m", "east_m", "down_m", "mode"])
    t0 = time.monotonic()
    phase_box = ["idle"]

    async def log_positions():
        warned = False
        while True:
            try:
                async for pv in drone.telemetry.position_velocity_ned():
                    p = pv.position
                    trace.writerow([round(time.monotonic() - t0, 2), phase_box[0],
                                    round(p.north_m, 3), round(p.east_m, 3), round(p.down_m, 3)])
                    trace_f.flush()
            except asyncio.CancelledError:
                raise
            except Exception as e:
                if not warned:
                    log(f"[warn] trace write error: {e}")
                    warned = True
                await asyncio.sleep(0.5)

    logger = asyncio.create_task(log_positions())

    async def get_cur():
        async for pv in drone.telemetry.position_velocity_ned():
            return pv.position

    # 室外巡航速度限制
    for name, val in (("MPC_XY_VEL_MAX", 3.0), ("MPC_XY_CRUISE", 3.0),
                      ("MPC_Z_VEL_MAX_UP", 3.0), ("MPC_Z_VEL_MAX_DN", 2.0)):
        await drone.param.set_param_float(name, val)

    cur = None
    async for pv in drone.telemetry.position_velocity_ned():
        cur = pv.position
        break

    # OFFBOARD 三件套：流式设定点 → start → arm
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
    case.mark("armed")

    # 爬升
    phase_box[0] = "climb"
    await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, TAKEOFF_D, 0.0))
    t_climb = time.monotonic()
    while time.monotonic() - t_climb < 30:
        await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, TAKEOFF_D, 0.0))
        cur = await get_cur()
        if cur.down_m < -13.0:
            break
        await asyncio.sleep(0.2)
    case.mark("climb_done")
    log(f"climbed to {-cur.down_m:.1f}m")

    case.mission_t0 = time.monotonic()
    case.mark("route_start")
    injector = asyncio.create_task(case.inject_task(drone))

    # 落地监视（gps failsafe 降落 / motor 坠机 / battery failsafe 降落 都会走到 ON_GROUND）
    landed = {"v": False}

    async def _watch_landed():
        saw_flight = False
        async for s in drone.telemetry.landed_state():
            if s == LandedState.NOT_LANDED:
                saw_flight = True
                continue
            if saw_flight and s == LandedState.ON_GROUND:
                landed["v"] = True
                return

    watch = asyncio.create_task(_watch_landed())

    # 方形航线（到位门控 2.5m；注入由协程按时刻自动触发）
    n0, e0 = cur.north_m, cur.east_m
    ROUTE_BUDGET_S = 170  # 航线段全局预算，保留下沉+着陆时间给外层超时
    for i, (dn, de) in enumerate([(0, LEG), (LEG, LEG), (LEG, 0), (0, 0)] * LAPS + [(LEG, 0)], 1):
        if landed["v"] or (case.mission_t0 is not None and time.monotonic() - case.mission_t0 > ROUTE_BUDGET_S):
            break
        xn, yn = n0 + dn, e0 + de
        phase_box[0] = f"leg{i}"
        deadline = min(time.monotonic() + LEG_DEADLINE_S, case.mission_t0 + ROUTE_BUDGET_S)
        while time.monotonic() < deadline and not landed["v"]:
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, TAKEOFF_D, 0.0))
            cur = await get_cur()
            if math.hypot(cur.north_m - xn, cur.east_m - yn) < ARRIVAL_R and abs(cur.down_m - TAKEOFF_D) < 2.0:
                break
            await asyncio.sleep(0.2)

    try:
        case.mark("route_done")
        log(f"route phase end (landed={landed['v']})")
        phase_box[0] = "descend"
        t_desc = time.monotonic()
        while time.monotonic() - t_desc < 40 and not landed["v"]:
            await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, 0.5, 0.0))
            cur = await get_cur()
            if cur.down_m > -0.8:
                break
            await asyncio.sleep(0.2)

        if not landed["v"]:
            case.mark("command_land")
            try:
                await drone.offboard.stop()
            except Exception:
                pass
            await drone.action.land()

        t_land = time.monotonic()
        while time.monotonic() - t_land < 60 and not landed["v"]:
            async for s in drone.telemetry.landed_state():
                if s == LandedState.ON_GROUND:
                    landed = {"v": True}
                    break
            await asyncio.sleep(0.5)
        case.mark("on_ground" if landed["v"] else "land_timeout")
        log("landed" if landed["v"] else "[warn] landed_state not confirmed")
    finally:
        # 无论成败，markers 必落盘（挂死路径靠 __main__ 的 os._exit 兜底，也要先有 markers）
        await asyncio.sleep(2)
        injector.cancel()
        watch.cancel()
        logger.cancel()
        trace_f.close()
        outcome = "ok" if landed["v"] else "incomplete"
        case.markers.append({"event": "outcome", "value": outcome})
        with open(args.markers, "w", encoding="utf-8") as f:
            json.dump({"case": args.case, "takeoff_alt": -TAKEOFF_D, "cruise": CRUISE,
                       "leg": LEG, "laps": LAPS, "inject_t_s": args.inject_t,
                       "trace_t0_monotonic": round(t0, 3),
                       "markers": case.markers}, f, ensure_ascii=False, indent=2)
        log(f"trace saved: {args.trace}")
        if landed["v"]:
            print(f"CASE RUN OK ({args.case})")


if __name__ == "__main__":
    rc = 0
    try:
        asyncio.run(main())
    except SystemExit as e:
        rc = int(str(e)) if str(e).isdigit() else 2
        print(f"EXIT: {e}", flush=True)
    except asyncio.TimeoutError as e:
        log(f"TIMEOUT: {e}")
        rc = 2
    finally:
        # 硬退：内嵌 mavsdk_server 的 atexit 清理会挂死（run_mission.py 同坑）
        os._exit(rc)

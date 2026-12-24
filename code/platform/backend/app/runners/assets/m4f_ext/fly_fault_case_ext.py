# 平台 M4F 故障注入扩展 · 用例编排(OFFBOARD 版，票据 23；骨架源自 v1 code/m4f/fly_fault_case.py，v1 代码只读不动)
# 7 用例: gps / motor / battery(v1 等价保留) + mag / baro / rc_loss / battery_rtl(新增)
# 通道实锤(PX4 v1.17 gz SITL 构建):
#   - shell `failure` 命令消费方仅 FailureInjector(motor) 与 BatterySimulator(battery ok/off)；
#     mag/baro/gps 的真传感器级注入只在 simulator_mavlink 构建(jMAVSim)存在，gz_bridge 未实现 → NACK。
#   - mag 等效 = 启动预置 EKF2_MAG_TYPE=5(None，reboot_required 不可运行时切)全程降级飞行，如实标注非运行时注入。
#   - baro 等效 = 运行中 EKF2_BARO_CTRL 1→0→1(无 reboot 标记，运行时生效)。
#   - rc_loss = SITL rcS 默认 COM_RC_IN_MODE=1(MAVLink manual control) → MAVSDK manual_control 流先建立后停发
#               + COM_RC_LOSS_T(预置 2.0s) → NAV_RCL_ACT=2(RTL)。
#   - battery_rtl = failure battery off(BatterySimulator force_empty；wrong 本构建不支持) + COM_LOW_BAT_ACT=3(critical→RTL)。
# 双时钟取证: markers/trace=宿主 time.monotonic(同进程自洽)；status_text 事件两侧各记一时刻，
#             ulog log_message 侧 sim time 由 fault_metrics_ext.py 匹配对齐(lockstep 斜率≈1 校验)。
# 流程: connect → health → OFFBOARD 起飞爬升 → 方形航线(60m 边×2 圈, 3m/s) → 途中注入 → (failsafe 用例返航降落 / 其余恢复后正常降落)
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

CASES = ("gps", "motor", "battery", "mag", "baro", "rc_loss", "battery_rtl")

WPS = [(0.0, 0.0), (LEG, 0.0), (LEG, LEG), (0.0, LEG)] * LAPS + [(0.0, 0.0)]


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


class Case:
    def __init__(self, case, markers_path, fifo):
        self.case = case
        self.markers_path = markers_path
        self.fifo = fifo
        self.markers = []
        self.status_texts = []          # 双时钟桥：宿主钟记录 STATUSTEXT(ulog 侧由 metrics 对齐)
        self.manual_stop = asyncio.Event()  # rc_loss：停发 manual control 流
        self.mission_t0 = None
        self.done = False

    def mark(self, event, **extra):
        t = time.monotonic()
        rel = None if self.mission_t0 is None else round(t - self.mission_t0, 2)
        self.markers.append({"event": event, "t_monotonic": round(t, 3), "t_rel_mission": rel, **extra})
        log(f"MARK: {event} (t={rel}s)")

    def fifo_cmd(self, cmd):
        with open(self.fifo, "w", encoding="utf-8") as f:
            f.write(cmd + "\n")
            f.flush()
        log(f"fifo> {cmd}")

    async def status_text_task(self, drone):
        warned = False
        while True:
            try:
                async for st in drone.telemetry.status_text():
                    if len(self.status_texts) < 800:
                        self.status_texts.append({
                            "text": st.text, "level": str(st.type),
                            "t_monotonic": round(time.monotonic(), 3),
                            "t_rel_mission": None if self.mission_t0 is None else round(time.monotonic() - self.mission_t0, 2),
                        })
            except asyncio.CancelledError:
                raise
            except Exception as e:
                if not warned:
                    log(f"[warn] status_text error: {e}")
                    warned = True
                await asyncio.sleep(0.5)

    async def manual_control_task(self, drone):
        """rc_loss 用例：持续发 MAVLink manual control 流「扮演 RC」，注入时停发触发 COM_RC_LOSS_T。"""
        try:
            while not self.manual_stop.is_set():
                await drone.manual_control.set_manual_control_input(x=0.0, y=0.0, z=0.5, r=0.0)
                try:
                    await asyncio.wait_for(self.manual_stop.wait(), timeout=0.1)
                except asyncio.TimeoutError:
                    pass
        except asyncio.CancelledError:
            raise
        except Exception as e:
            log(f"[warn] manual_control stream error: {e}")

    async def inject_task(self, drone):
        while self.mission_t0 is None:
            await asyncio.sleep(0.2)
        await asyncio.sleep(T_INJECT_S)
        loop = asyncio.get_event_loop()
        if self.case == "gps":
            # gz 后端无 sensor 注入消费者（C21 同族限制）→ 功能等效：EKF 关 GPS 融合（默认 7）
            self.mark("inject_gps_loss")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_GPS_CTRL 0")
            await asyncio.sleep(RECOVER_S)
            self.mark("inject_gps_restore")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_GPS_CTRL 7")
        elif self.case == "motor":
            # commander FailureInjector：回执/mask 置位；gz 栈无物理执行层（C21，回执级证据）
            self.mark("inject_motor2_off")
            await loop.run_in_executor(None, self.fifo_cmd, "failure -i 2 motor off")
        elif self.case == "battery":
            # battery_simulator 原生支持：电池强制清空 → 低电量 failsafe 降落（默认 COM_LOW_BAT_ACT=0 下 emergency 行为）
            self.mark("inject_battery_off")
            await loop.run_in_executor(None, self.fifo_cmd, "failure battery off")
        elif self.case == "mag":
            # 启动预置 EKF2_MAG_TYPE=5（run 脚本），全程磁融合禁用飞行；运行时真注入在 gz 构建不可用
            self.mark("mag_preset_disabled", note="EKF2_MAG_TYPE=5 preset at boot; not runtime injection")
        elif self.case == "baro":
            # EKF2_BARO_CTRL 无 reboot 标记 → 运行时切换气压高度辅助关/恢复
            self.mark("inject_baro_disable")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_BARO_CTRL 0")
            await asyncio.sleep(RECOVER_S)
            self.mark("inject_baro_restore")
            await loop.run_in_executor(None, self.fifo_cmd, "param set EKF2_BARO_CTRL 1")
        elif self.case == "rc_loss":
            # 停发 manual control 流 → COM_RC_LOSS_T(2.0s) 超时 → NAV_RCL_ACT=2(RTL)
            self.mark("inject_rc_stream_stop")
            self.manual_stop.set()
        elif self.case == "battery_rtl":
            # 同 battery 注入；启动预置 COM_LOW_BAT_ACT=3 → critical 电量 RTL，emergency 降落
            self.mark("inject_battery_off_rtl_preset")
            await loop.run_in_executor(None, self.fifo_cmd, "failure battery off")
        self.done = True


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--case", choices=CASES, required=True)
    ap.add_argument("--trace", required=True)
    ap.add_argument("--markers", required=True)
    ap.add_argument("--fifo", required=True)
    ap.add_argument("--inject-t", type=float, default=T_INJECT_S)
    ap.add_argument("--plan", default=None,
                    help="票43 场景模式：flight_plan.json（环航点×2 圈替代 60m 方形，"
                         "爬升/巡航按 plan 剖面缩放）；缺省=走廊空世界方形剖面")
    ap.add_argument("--stop-on-failsafe", action="store_true",
                    help="failsafe 接管(模式离开 OFFBOARD)后停发 setpoint，不再干预，等 failsafe 动作自然收尾")
    args = ap.parse_args()

    # 航线剖面：legacy 60m 方形 vs 场景 plan 环航（世界 ENU → 出生点局部 NED：
    # n=y_w−y_s, e=x_w−x_s, down=−z；局部原点=上电位置≈出生点）
    plan_meta = {}
    if args.plan:
        with open(args.plan, encoding="utf-8") as f:
            plan = json.load(f)
        wps = [(float(w[0]), float(w[1]), float(w[2])) for w in plan["waypoints_enu"]]
        # 出生取 spawn_enu 的 x,y（与 run_m4f_ext.sh 部署的 PX4_GZ_MODEL_POSE 同源）
        spawn = plan.get("spawn_enu", [0.0, 0.0, 0.0])
        sx, sy = float(spawn[0]), float(spawn[1])
        ring_z = wps[0][2]
        takeoff_d = -ring_z
        cruise = float(plan.get("speed_mps", 2.0))
        legs_local = [((y - sy), (x - sx)) for (x, y, _z) in wps]
        laps = 2
        route_legs = [legs_local[i % len(legs_local)] for i in range(1, len(legs_local) * laps)]
        perimeter = sum(math.dist(legs_local[i], legs_local[(i + 1) % len(legs_local)])
                        for i in range(len(legs_local)))
        route_budget = min(420.0, perimeter * laps / cruise * 3.0 + 90.0)
        plan_meta = {"plan": args.plan, "scene": plan.get("scene"),
                     "ring_z_m": ring_z, "ring_wp": len(wps), "perimeter_m": round(perimeter, 1)}
        log(f"plan route: scene={plan.get('scene')} ring_z={ring_z}m wps={len(wps)} "
            f"perimeter={perimeter:.0f}m laps={laps} cruise={cruise}")
    else:
        takeoff_d = TAKEOFF_D
        cruise = CRUISE
        route_legs = [(0.0, LEG), (LEG, LEG), (LEG, 0.0), (0.0, 0.0)] * LAPS + [(LEG, 0.0)]
        route_budget = 170.0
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

    st_task = asyncio.create_task(case.status_text_task(drone))
    if args.case == "rc_loss":
        mc_task = asyncio.create_task(case.manual_control_task(drone))

    # 模式监听：stop-on-failsafe 用例注入后据此判断 failsafe 接管（模式离开 OFFBOARD）
    mode_box = [""]

    async def flight_mode_task():
        async for fm in drone.telemetry.flight_mode():
            mode_box[0] = str(fm).split(".")[-1]

    fm_task = asyncio.create_task(flight_mode_task())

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

    # 巡航速度限制（场景 plan 模式按 plan.speed_mps 缩放；legacy 3 m/s）
    for name, val in (("MPC_XY_VEL_MAX", cruise), ("MPC_XY_CRUISE", cruise),
                      ("MPC_Z_VEL_MAX_UP", max(1.5, cruise)), ("MPC_Z_VEL_MAX_DN", max(1.2, cruise * 0.7))):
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

    # 爬升（场景 plan 模式爬到环航高度；legacy 15m）
    phase_box[0] = "climb"
    await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, takeoff_d, 0.0))
    t_climb = time.monotonic()
    while time.monotonic() - t_climb < 30:
        await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, takeoff_d, 0.0))
        cur = await get_cur()
        if cur.down_m < takeoff_d + 2.0:
            break
        await asyncio.sleep(0.2)
    case.mark("climb_done")
    log(f"climbed to {-cur.down_m:.1f}m")

    case.mission_t0 = time.monotonic()
    case.mark("route_start")
    injector = asyncio.create_task(case.inject_task(drone))

    # 落地监视（failsafe RTL/降落与正常降落都走 ON_GROUND 收尾）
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

    # 航线（到位门控 2.5m；注入由协程按时刻自动触发；failsafe RTL 时 landed 翻转收尾）
    n0, e0 = cur.north_m, cur.east_m
    ROUTE_BUDGET_S = route_budget  # 航线段全局预算，保留下沉+着陆时间给外层超时
    failsafe_takeover = {"v": False}
    for i, (dn, de) in enumerate(route_legs, 1):
        if landed["v"] or (case.mission_t0 is not None and time.monotonic() - case.mission_t0 > ROUTE_BUDGET_S):
            break
        # stop-on-failsafe：注入已发生且模式被 failsafe 接管 → 停发 setpoint 交还 failsafe 控制
        if args.stop_on_failsafe and case.done and case.mission_t0 is not None \
                and mode_box[0] not in ("OFFBOARD", ""):
            failsafe_takeover["v"] = True
            case.mark("failsafe_takeover", mode=mode_box[0])
            log(f"failsafe takeover: mode={mode_box[0]}, stop sending setpoints")
            break
        xn, yn = n0 + dn, e0 + de
        phase_box[0] = f"leg{i}"
        deadline = min(time.monotonic() + LEG_DEADLINE_S, case.mission_t0 + ROUTE_BUDGET_S)
        while time.monotonic() < deadline and not landed["v"]:
            if failsafe_takeover["v"]:
                break
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, takeoff_d, 0.0))
            cur = await get_cur()
            if math.hypot(cur.north_m - xn, cur.east_m - yn) < ARRIVAL_R and abs(cur.down_m - takeoff_d) < 2.0:
                break
            await asyncio.sleep(0.2)

    try:
        if not failsafe_takeover["v"]:
            case.mark("route_done")
        log(f"route phase end (landed={landed['v']}, takeover={failsafe_takeover['v']})")
        if not landed["v"] and not failsafe_takeover["v"]:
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

        if not landed["v"]:
            # failsafe 接管（RTL 返航+降落）等待窗口更长；正常落地确认 60s 足够
            t_land = time.monotonic()
            land_budget = 240 if failsafe_takeover["v"] else 60
            while time.monotonic() - t_land < land_budget and not landed["v"]:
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
        st_task.cancel()
        fm_task.cancel()
        trace_f.close()
        outcome = "ok" if landed["v"] else "incomplete"
        case.markers.append({"event": "outcome", "value": outcome})
        with open(args.markers, "w", encoding="utf-8") as f:
            json.dump({"case": args.case, "takeoff_alt": -takeoff_d, "cruise": cruise,
                       "leg": LEG, "laps": LAPS, "inject_t_s": args.inject_t,
                       **plan_meta,
                       "trace_t0_monotonic": round(t0, 3),
                       "markers": case.markers,
                       "status_texts": case.status_texts}, f, ensure_ascii=False, indent=2)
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

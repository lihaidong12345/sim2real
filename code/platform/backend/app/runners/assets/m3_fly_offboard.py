#!/usr/bin/env python3
"""平台 M3 重建场景 OFFBOARD 环飞（票据 21，基于 v1 code/m3/fly_ring_offboard.py 改造，v1 只读）.

差异点：
  - 航线来自 flight_plan.json（scene_import 自由空间分析建议：spawn/8 点环/碰撞靶点），非脚本常量；
  - 开机原点自标定（app/runners/_m3_frames.py，与本仓库测试共用）：出生点世界 ENU 已知
    （PX4_GZ_MODEL_POSE），用上电位置反推 EKF local 原点的世界坐标，两种原点约定
    （世界原点/出生点）都能正确飞行；
  - trace 写「世界系 NED」（x_ned=北=世界 y，y_ned=东=世界 x，z_ned=-z_world），与
    vehicle_local_position_groundtruth 同框，3D 视图与 gt 指标直接对位；
  - 大场景速度（2 m/s）；wall_probe 模式插入穿墙靶点（碰撞冒烟，作证据不作门槛）。

用法: python3 m3_fly_offboard.py --plan <flight_plan.json> --trace <out.csv> [--mode ring|wall_probe] [--speed 2.0]
"""
import argparse
import asyncio
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

# 独立脚本运行（WSL）时引导仓库 backend 目录进 sys.path，复用与单测同一份帧数学
_BACKEND = Path(__file__).resolve().parents[3]
if str(_BACKEND) not in sys.path:
    sys.path.insert(0, str(_BACKEND))

from app.runners.m3_frames import OriginCalib  # noqa: E402

from mavsdk import System  # noqa: E402
from mavsdk.offboard import OffboardError, PositionNedYaw  # noqa: E402
from mavsdk.telemetry import LandedState  # noqa: E402

# 大场景限速（v1 室内 1.0 m/s 在 r=5m 环上过慢）；上下行同放宽
SPEED_LIMITS = (("MPC_XY_VEL_MAX", 2.0), ("MPC_XY_CRUISE", 2.0),
                ("MPC_Z_VEL_MAX_UP", 1.5), ("MPC_Z_VEL_MAX_DN", 1.2))
# C33/票39 EV 模式参数钉扎（运行期 set，m4f_ext 同纪律）：关 GPS 融合（室内假 GPS=爆炸源），
# EV 融合开 水平+垂直+速度+偏航（bit0+1+2+3=15）。速度位必开（ev15 实锤：crash 冲击令速度状态
# 毒化到 40m/s，EV 只复位位置不复位速度，速度无锚则 reset 永远粘不住、估计永久发散；
# 注入器差分速度已同步供给）。偏航位实测与磁航向共存正常（ev14: yFuse=1 全程,arm 正常）
EV_PARAMS = (("EKF2_GPS_CTRL", 0), ("EKF2_EV_CTRL", 15), ("EKF2_BARO_CTRL", 0), ("EKF2_HGT_REF", 3))
# gz 仿真偶发单点 27g z-accel 毛刺（ev16 实锤 t=25.73 连续两采样 262m/s²,悬停背景 -9.8;
# EKF 无 accel 毛刺拒绝,速度状态被积分毒化到 13.6m/s → 控制器暴力反打 → 毁机;
# GPS 时代 t45 同现象,非 C33 引入）。sensors 模块在 delta_velocity 积分前做低通,
# 30→10Hz 把 16ms 毛刺衰减 ~85%(27g→4g→+2m/s 可存活);仅 EV(室内)钉扎,户外回归零影响
EV_PARAMS_FLOAT = (("IMU_ACCEL_CUTOFF", 10.0),
                   ("EKF2_EVP_GATE", 5.0), ("EKF2_EVV_GATE", 3.0),
                   # gz 求解器随机力脉冲(ev19-22 实锤:kick→估计毒化→控制器满倾角反打→翻机坠地,
                   # 每次损耗 20-40s):加速度限幅后毒化速度误差只产生 ~12° 倾角修正,级联降级为可存活抖动
                   ("MPC_ACC_HOR_MAX", 2.0), ("MPC_ACC_HOR", 1.5),
                   ("MPC_ACC_UP_MAX", 2.0), ("MPC_ACC_DOWN_MAX", 2.0))
HOLD_S = 1.5
ACCEPT_XY_M = 0.4   # 到位门控（v1 0.25 对 r=0.5 环；场景环 4-6m 取 0.4）
ACCEPT_Z_M = 0.35
GOTO_DEADLINE_S = 45.0


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plan", required=True)
    ap.add_argument("--trace", default="m3_trace_live.csv")
    ap.add_argument("--mode", choices=["ring", "wall_probe"], default="ring")
    ap.add_argument("--gz-spawn", default=None, help="覆盖出生位姿 x,y,z(世界 ENU;与 PX4_GZ_MODEL_POSE 一致)")
    ap.add_argument("--speed", type=float, default=None, help="覆盖 plan.speed_mps")
    ap.add_argument("--ev", action="store_true",
                    help="EV 视觉定位模式(室内):EKF2_GPS_CTRL=0+EKF2_EV_CTRL=15 钉扎,健康门改 local")
    args = ap.parse_args()

    with open(args.plan, "r", encoding="utf-8") as f:
        plan = json.load(f)
    speed = args.speed or float(plan.get("speed_mps", 2.0))
    # EKF 原点自标定基准 = Gazebo 出生位姿(落地出生,票据 24;无则回退 spawn_enu 空中出生)
    # EKF 原点自标定基准 = Gazebo 出生位姿(落地出生,票据 24;--gz-spawn 操作员覆盖优先)
    spawn = plan.get("gazebo_spawn_enu") or plan["spawn_enu"]
    if args.gz_spawn:
        spawn = [float(v) for v in args.gz_spawn.split(",")]
    ring_center = plan.get("ring_center_enu", [spawn[0], spawn[1]])
    wps = [(float(w[0]), float(w[1]), float(w[2])) for w in plan["waypoints_enu"]]
    ring_z = wps[0][2]
    probe = plan.get("wall_probe") if args.mode == "wall_probe" else None
    log(f"plan: scene={plan.get('scene')} spawn={spawn} ring r={plan.get('ring_radius_m')} "
        f"z={ring_z:.1f} wps={len(wps)} mode={args.mode}")
    if probe:
        log(f"wall_probe target={probe['target_enu']}（指令穿墙,观察碰停）")

    drone = System()
    log("connecting udp://:14540 ...")
    await drone.connect(system_address="udp://:14540")

    async def _c():
        async for st in drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(_c(), 30)
    log("CONNECTED")

    # C33/票39 EV 模式：先钉扎再等健康（GPS 关断后 global position 永不 ok）
    if args.ev:
        for name, val in EV_PARAMS:
            try:
                await drone.param.set_param_int(name, val)
            except Exception:  # noqa: BLE001 — bitmask 参数 ParamExtInt,ext 协议回退
                await drone.param.set_param_ext_int(name, val)
        log("EKF2 EV pinning: GPS_CTRL=0 EV_CTRL=15 (定位源=EV·视觉,仿真等效完美VIO)")
        for name, val in EV_PARAMS_FLOAT:
            await drone.param.set_param_float(name, val)
        log("IMU accel glitch defense: IMU_ACCEL_CUTOFF=10Hz (gz accel 伪影衰减;"
            "EVP/EVV_GATE 显式钉默认值——ev19/20 实锤放宽 50 反加剧摔机,票39)")

    async def _h():
        async for h in drone.telemetry.health():
            if args.ev:
                if h.is_local_position_ok:  # EV 模式:global/home 恒不 ok(EV 无全局源)
                    return
            elif h.is_global_position_ok and h.is_home_position_ok:
                return
    await asyncio.wait_for(_h(), 60)
    log("health ok" + (" (local, EV 模式)" if args.ev else ""))
    await asyncio.sleep(3)

    trace_f = open(args.trace, "w", newline="", encoding="utf-8")
    trace = csv.writer(trace_f)
    trace.writerow(["t_s", "phase", "x_ned", "y_ned", "z_ned", "seq"])

    for name, val in SPEED_LIMITS:
        await drone.param.set_param_float(name, val)
    log(f"speed limits set (xy {speed:.1f} m/s)")
    # C33/票39(office ev7 实锤):gz 上电伪影在 arm 前 ~10s 内毒化 est z(±10~100m),若 offboard
    # flighttask 在毒化窗初始化,后续爬升指令不产生推力响应(悬停推力卡死,截距积分不恢复)。
    # EV 模式 arm 前静置 10s,让伪影自愈、est 收敛后再初始化 offboard。
    if args.ev:
        log("EV 模式 arm 前静置 10s(躲上电伪影窗,票39) ...")
        await asyncio.sleep(10)

    phase_box = ["idle"]
    seq_box = [0]
    z_watchdog_busy = [False]  # EV z 看门狗重入锁(票39)
    calib = OriginCalib(spawn)

    # 空中出生(disarmed)自由落体,须等落地再自标定/arm(票据 24 实锤:高空出生窗口 arm
    # 过早 → "Disarmed by auto preflight disarming" → 电机失效全程趴地;坠落中标定还会让
    # setpoint 系统性偏移)。落地后 3s 弹跳/EKF 收敛窗。
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 30.0:
        st = None
        async for s in drone.telemetry.landed_state():
            st = s
            break
        if st == LandedState.ON_GROUND:
            log("spawn landed (air spawn free-fall complete)")
            break
        await asyncio.sleep(0.3)
    else:
        log("WARN: 30s 未检测到落地状态,继续(按已落地处理)")
    await asyncio.sleep(3.0)

    async def log_positions():
        t0 = time.monotonic()
        async for pv in drone.telemetry.position_velocity_ned():
            p = pv.position
            if not calib.ok:
                calib.calibrate((p.north_m, p.east_m, p.down_m))
                log(f"origin calib: spawn_world={spawn} boot_ned=({p.north_m:.2f},{p.east_m:.2f},{p.down_m:.2f}) "
                    f"-> origin_world={calib.origin_world}")
            # C33/票39:EV 模式 est z 看门狗——gz 求解器力脉冲可把 EKF z 状态毒化到 ±12~100m 且被
            # EV 高度偏置估计器吸收(fusion 照常,innovation=0,永不自愈,office 三轮实锤)。
            # 室内 legit |z|<5m,越限即切 EV_CTRL off→on 强制 startEv*Fusion 重置(复位预算随重启刷新),
            # est 拍回 EV 真值。仅 --ev 模式挂载。
            if args.ev and abs(p.down_m) > 20.0 and not z_watchdog_busy[0]:
                z_watchdog_busy[0] = True
                log(f"[ev-watchdog] est z={p.down_m:.1f}m 异常(室内 legit<5m),重锚 EV 融合...")
                try:
                    await drone.param.set_param_int("EKF2_EV_CTRL", 0)
                    await asyncio.sleep(1.0)
                    await drone.param.set_param_int("EKF2_EV_CTRL", 15)
                    log("[ev-watchdog] EV_CTRL 已重启,EKF 高度/位置将重置到 EV")
                except Exception as exc:  # noqa: BLE001
                    log(f"[ev-watchdog] 重锚失败: {exc!r}")
                z_watchdog_busy[0] = False
            # trace 写世界系 NED（与 gz ground truth 同框）：x_ned=北=世界 y, y_ned=东=世界 x
            wx, wy, wz = calib.to_world(p.north_m, p.east_m, p.down_m)
            trace.writerow([round(time.monotonic() - t0, 2), phase_box[0],
                            round(wy, 3), round(wx, 3), round(-wz, 3), seq_box[0]])
            trace_f.flush()

    logger = asyncio.create_task(log_positions())
    while not calib.ok:
        await asyncio.sleep(0.1)

    cur = None
    async for pv in drone.telemetry.position_velocity_ned():
        cur = pv.position
        break
    log(f"boot ned=({cur.north_m:+.2f},{cur.east_m:+.2f},{cur.down_m:+.2f})")

    # C33/票39(t44 office 实锤):EV 模式消灭起飞窗口 yaw 对齐战——EV 初始航向=真值 90°,
    # 任务设定点硬编码 yaw=0 令姿态控制器从 offboard.start 起满速率转 90°,满差动状态憋到
    # 离地瞬间(0.2m 高度)叠加 dart 扭矩毛刺直接掀翻(gyro 25 rad/s,office 5/5 轮复现);
    # hotel 恰好升空后完成对齐而幸免。全部设定点保持 boot 航向(MAVSDK yaw 单位=度)。
    # EV 模式限定,户外 GPS 路径零改动。
    hold_yaw = 0.0
    if args.ev:
        async for e in drone.telemetry.attitude_euler():
            hold_yaw = e.yaw_deg
            break
        log(f"hold_yaw={hold_yaw:.1f}°(EV boot 航向,免起飞 yaw 对齐战,票39/t44)")

    phase_box[0] = "offboard_start"
    await drone.offboard.set_position_ned(PositionNedYaw(cur.north_m, cur.east_m, cur.down_m, hold_yaw))
    try:
        await drone.offboard.start()
    except OffboardError as e:
        log(f"offboard start rejected: {e._result.result}")
        await drone.offboard.stop()
        raise SystemExit(2)
    # arm + 校验未被自动撤防(auto preflight disarming,票据 24 实锤),失败重试
    armed = False

    async def _status_texts():
        async for st in drone.telemetry.status_text():
            log(f"[px4:{st.type.name}] {st.text}")

    _st_task = asyncio.create_task(_status_texts())
    for attempt in range(1, 9):  # 家具顶出生磁航向收敛慢(hotel 实锤:heading estimate not stable),耐心档 ~40s
        try:
            await drone.action.arm()
        except Exception as e:  # noqa: BLE001 — MAVSDK 异常类型按结果文本记录
            log(f"arm attempt {attempt} rejected: {e}")
        await asyncio.sleep(5)
        st = None
        async for s in drone.telemetry.armed():
            st = s
            break
        if st:
            armed = True
            break
        # C33/票39:arm 拒因可见化——打印全字段健康(离线 EV 模式排障实锤手段)
        h = None
        async for hh in drone.telemetry.health():
            h = hh
            break
        if h is not None:
            log(f"health 字段: local={h.is_local_position_ok} global={h.is_global_position_ok} "
                f"home={h.is_home_position_ok} armable={h.is_armable} "
                f"gyro_cal={h.is_gyrometer_calibration_ok} accel_cal={h.is_accelerometer_calibration_ok} "
                f"mag={getattr(h, 'is_magnetometer_ok', None)}")
        log(f"arm attempt {attempt}: 未就绪(health/heading 收敛中),重试")
    if not armed:
        log("FATAL: 8 次 arm 均被拒,放弃")
        raise SystemExit(3)
    log("armed in offboard")
    await asyncio.sleep(1)
    # C33 机制级修复(2026-09-13 ulog/innovation 实锤):armed 后地面静息持位期间,怠速 spool 振动
    # 被 EKF 吸收为加速度计偏置,首次爬升推力瞬变时偏置爆发 → 速度积分跑飞(z 3s 内假升 9.5m),
    # 位置控制器输出乱舵把机体拍进地面/家具(或 mixer NaN 段错误)。EKF 收敛已由 arm 前的
    # health 门控+开机时长保证,armed 静息等待只有毒化价值 → 压缩为 1s 即爬升。
    # (9/9 成功轮=下落中 arm,无地面 armed 静息窗,故无此现象)
    # C33/票39 再修(ev17 实锤):gz 电机起转产生单点 27g 级 accel 伪影(IMU_ACCEL_CUTOFF=10
    # 已衰减但仍有残kick),估计野值 ~1.4s 后由 EV 速度锚+自动复位自愈;爬升若在此窗内开始,
    # 控制器吃野值 → 首个航点震荡。arm 后静置 3s 等瞬态自愈完再爬升,代价仅 2s 起飞延迟。
    log("EKF settle 3s (gz 起转 accel 伪影自愈窗,票39) ...")
    await asyncio.sleep(3)

    async def goto(x_e, y_n, z_u, hold_s, seq, phase, deadline_s=GOTO_DEADLINE_S):
        """到位门控：流式下发设定点(5Hz)，距目标 <ACCEPT 才算到位，再悬停 hold_s。

        超时不停链（碰撞冒烟依赖此行为：靶点不可达,记录后继续）。
        """
        phase_box[0] = phase
        seq_box[0] = seq
        xn, yn, zn = calib.to_local(x_e, y_n, z_u)
        reached = False
        deadline = time.monotonic() + deadline_s
        while time.monotonic() < deadline:
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, hold_yaw))
            got = None
            async for pv in drone.telemetry.position_velocity_ned():
                got = pv.position
                break
            if got is not None and math.hypot(got.north_m - xn, got.east_m - yn) < ACCEPT_XY_M \
                    and abs(got.down_m - zn) < ACCEPT_Z_M:
                reached = True
                break
            await asyncio.sleep(0.2)
        t_end = time.monotonic() + hold_s
        while time.monotonic() < t_end:
            await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, hold_yaw))
            await asyncio.sleep(0.2)
        log(f"wp{seq}: target scene=({x_e:.2f},{y_n:.2f},{z_u:.2f}) reached={reached}")

    # 两段式爬升(票据 24 实锤:出生点与环心不同柱时,斜爬会穿过家具/桌体区域被卡):
    # 先在出生柱垂直爬到环高,再于环高水平平移到环心
    await goto(spawn[0], spawn[1], ring_z, 2.0, 0, "climb")
    await goto(ring_center[0], ring_center[1], ring_z, 2.0, 0, "climb")

    seq = 0
    for i, (xe, yn_, zu) in enumerate(wps, 1):
        seq = i
        await goto(xe, yn_, zu, HOLD_S, seq, "ring")
    if probe:
        tx, ty, tz = probe["target_enu"]
        ax, ay, az = probe.get("approach_enu", probe["target_enu"])
        seq += 1
        await goto(float(ax), float(ay), float(az), 1.0, seq, "probe_approach")
        seq += 1
        await goto(float(tx), float(ty), float(tz), 2.0, seq, "wall_probe", deadline_s=20.0)
        # 靶点不可达属预期；回到环心再降落
        await goto(ring_center[0], ring_center[1], ring_z, 1.5, seq + 1, "return")

    # 下降到地面 0.8m 悬停片刻，退出 offboard 交给 land
    phase_box[0] = "descend"
    xn, yn, zn = calib.to_local(ring_center[0], ring_center[1], 0.8)
    await drone.offboard.set_position_ned(PositionNedYaw(xn, yn, zn, hold_yaw))
    log("descending to world z=0.8 ...")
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
    print("FLY SCENE OK")
    # C33/票39:成功轮 mission rc 曾被记 124——asyncio/MAVSDK System 收尾挂起(timeout 掐死),
    # 平台把已达标的飞行判 failed。工作已全部完成(证据落盘),硬退出绕过收尾。
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    asyncio.run(main())

#!/usr/bin/env python3
"""C33/票39：gz 真值位姿 → MAVLink ODOMETRY → PX4 EKF2 EV 融合注入（室内定位清偿）。

口径：仿真等效完美视觉定位（GT 直喂，无噪声，如实标注「EV·视觉(仿真)」，非真实 VIO）。

数据链:
  gz SceneBroadcaster(/world/<world>/dynamic_pose/info, gz.msgs.Pose_V,动力学模型位姿)
  → 本脚本(gz-transport13 Python 直订,按 model_re 过滤机型, ENU→NED, 节流 rate_hz)
  → pymavlink ODOMETRY(estimator_type=VISION, frame=LOCAL_NED) → UDP <target>:14540
  → PX4 mavlink_receiver → vehicle_visual_odometry uORB → EKF2 EV 融合
    (EKF2_EV_CTRL bit0 水平+bit1 垂直+bit2 速度+bit3 偏航=15,由 m3_fly_offboard --ev / c33_param_pin 钉扎)

为何 MAVLink 而非 uXRCE-DDS：本环境不存在 MicroXRCEAgent（px4 rcS 只起 client，
票39 冒烟实锤 /fmu/out 全空），而 MAVLink ODOMETRY→EV 是 PX4 原生路径，零新增基础设施。
m2b 的 ROS2 odom 实走 MAVSDK→UDP→ros_udp_bridge，同样不经 DDS。

帧约定（v1 gt_metrics 同框）:
  - gz 世界系 = ENU(z 上)；NED: n=y_enu, e=x_enu, d=-z_enu；
  - ENU→NED 框架旋转 = 绕 (1,1,0)/√2 轴 180°，Q=(0, √2/2, √2/2, 0)；
  - 姿态 q = Q ⊗ q_gz ⊗ X180，Hamilton (w,x,y,z)，body(FRD)→world(NED) 元组映射——
    左乘换世界系、右乘换机体约定(gz FLU→PX4 FRD)；三明治共轭会丢 90° 航向(ev15 实锤)。
    PX4 mavlink_receiver 对 LOCAL_NED 位置/速度原样接收、q 原样透传（票39 源码核实）。

方差：pose_covariance 上三角(21):x/y/z 对角 [0]/[6]/[11]=pos_var，yaw [20]=yaw_var；
EKF2_EV_NOISE_MD=0 下与 EKF2_EVP/EVA_NOISE(0.1m/0.1rad)取大。

用法: python3 c33_ev_inject.py --world <场景名> [--model-re x500] [--rate 30] [--target 127.0.0.1:14540]
"""
import argparse
import math
import re
import time

# gz-transport/pymavlink 重依赖在 main() 内导入(WSL 运行环境才有;模块级只留纯函数,
# 后端 venv 单测可直接 import 帧变换,票39)

# ENU→NED 框架旋转四元数 (w,x,y,z)：绕 (1,1,0)/√2 轴 180°
ENU2NED_WXYZ = (0.0, math.sqrt(0.5), math.sqrt(0.5), 0.0)
# gz 机体约定 FLU(x前 y左 z上) → MAVLink/PX4 机体约定 FRD(x前 y右 z下):绕机体 x 轴 180°
FLU2FRD_X180 = (0.0, 1.0, 0.0, 0.0)


def log(msg):
    print(f"[{time.strftime('%H:%M:%S')}] {msg}", flush=True)


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def quat_conj(q):
    return (q[0], -q[1], -q[2], -q[3])


def quat_normalize(q):
    n = math.sqrt(sum(c * c for c in q)) or 1.0
    return tuple(c / n for c in q)


def ema_vec(prev, raw, alpha=0.6):
    """速度 EMA 平滑(纯函数,票39 单测用):alpha 越大越跟新值。"""
    return tuple(alpha * v + (1 - alpha) * s for v, s in zip(raw, prev))


def gz_pose_to_ned(pos_enu, q_enu):
    """gz ENU 位姿 → MAVLink NED 位姿元组(票39 终版帧约定,纯函数供单测)。

    位置 n=y_enu,e=x_enu,d=-z_enu;姿态 q=Q⊗q_gz⊗X180(世界系左乘+机体 FLU→FRD 右乘)。"""
    x, y, z = pos_enu[1], pos_enu[0], -pos_enu[2]
    q = quat_normalize(quat_mul(quat_mul(ENU2NED_WXYZ, tuple(q_enu)), FLU2FRD_X180))
    return (x, y, z), q


def main():
    from gz.transport13 import Node as GzNode
    import gz.msgs10.pose_v_pb2 as pose_v_pb2
    from pymavlink import mavutil
    from pymavlink.dialects.v20.common import MAVLink_odometry_message

    ap = argparse.ArgumentParser()
    ap.add_argument("--world", required=True, help="gz 世界名（=场景名）")
    ap.add_argument("--model-re", default="x500", help="机型名正则（gz spawn 名为 x500_0 等带后缀）")
    ap.add_argument("--rate", type=float, default=30.0)
    ap.add_argument("--target", default="127.0.0.1:18570",
                    help="PX4 mavlink GCS 实例本地口 18570(无 QGC 竞争绑定,首个来源即被锁为伙伴,"
                         "票39 ev18 实飞全环达标口)")
    ap.add_argument("--pos-var", type=float, default=0.01)
    ap.add_argument("--yaw-var", type=float, default=0.01)
    args = ap.parse_args()
    model_re = re.compile(args.model_re)
    min_dt = 1.0 / max(args.rate, 1.0)
    host, _, port = args.target.rpartition(":")
    if not host:
        host, port = "127.0.0.1", args.target

    mavutil.set_dialect("common")  # 默认 ardupilotmega 无 odometry_send(票39 冒烟实锤)
    mav = mavutil.mavlink_connection(
        f"udpout:{host}:{port}", source_system=2, source_component=191, input=False)

    cov = [0.0] * 21  # 6x6 上三角:x[0] y[6] z[11] R[15] P[18] Y[20]
    cov[0] = cov[6] = cov[11] = args.pos_var
    cov[20] = args.yaw_var
    est_vision = getattr(mavutil.mavlink, "MAV_ESTIMATOR_TYPE_VISION", 7)
    frame_ned = getattr(mavutil.mavlink, "MAV_FRAME_LOCAL_NED", 1)

    state = {"last_pub": 0.0, "locked": False, "last_warn": 0.0, "sent": 0,
             "prev": None, "prev_t": 0.0,  # 上一次已发布位姿(NED)与时刻,用于差分速度
             "vel": [0.0, 0.0, 0.0]}

    def on_poses(msg):
        state["sent"] += 1
        if state["sent"] % 300 == 0:
            log(f"gz 消息计数 {state['sent']}")
        hit = None
        for pose in msg.pose:
            if model_re.search(pose.name or ""):
                hit = pose
                break
        if hit is None:
            now = time.monotonic()
            if now - state["last_warn"] > 5.0:
                log(f"模型 {args.model_re!r} 未匹配; 现有={sorted({p.name or '?' for p in msg.pose})}")
                state["last_warn"] = now
            return
        now = time.monotonic()
        if now - state["last_pub"] < min_dt:
            return
        state["last_pub"] = now

        # ENU→NED 位姿换系(纯函数,票39 单测覆盖);速度=已发布位姿差分+EMA 平滑
        # (EV_CTRL bit2 开启后参与融合,锚定速度状态:票39 实锤 crash 后 EV 只复位位置
        #  不复位速度,速度无锚则 reset 永远粘不住)
        (x, y, z), q = gz_pose_to_ned(
            (float(hit.position.x), float(hit.position.y), float(hit.position.z)),
            (float(hit.orientation.w), float(hit.orientation.x),
             float(hit.orientation.y), float(hit.orientation.z)))
        if state["prev"] is not None:
            dt = now - state["prev_t"]
            if dt > 1e-3:
                raw = [(c - p) / dt for c, p in zip((x, y, z), state["prev"])]
                state["vel"] = ema_vec(state["vel"], raw)
        state["prev"], state["prev_t"] = (x, y, z), now
        try:
            # pymavlink 2.4.49 未生成 odometry_send(票39 实锤)→手工构造消息对象发送
            vx, vy, vz = state["vel"]
            mav.mav.send(MAVLink_odometry_message(
                int(time.time_ns() // 1000),   # time_usec(timesync 对齐)
                frame_ned, frame_ned,          # frame_id / child_frame_id = LOCAL_NED
                x, y, z,
                [q[0], q[1], q[2], q[3]],      # q: body→local(NED), (w,x,y,z)
                vx, vy, vz,                    # velocity(NED,位姿差分;child=LOCAL_NED 同框)
                0.0, 0.0, 0.0,                 # angular velocity
                cov, cov,
                0,                             # reset_counter
                est_vision,                    # estimator_type=VISION → vehicle_visual_odometry
                0))                            # quality
        except Exception as exc:  # noqa: BLE001 — 发送异常不得杀死 gz 回调线程(订阅会静默死亡,票39 教训)
            now = time.monotonic()
            if now - state["last_warn"] > 5.0:
                log(f"odometry_send 失败: {exc!r}")
                state["last_warn"] = now
            return

        if not state["locked"]:
            state["locked"] = True
            log(f"锁定模型 {hit.name!r},开始发布 ODOMETRY(VISION)→{args.target} "
                f"pos_ned=({x:.2f},{y:.2f},{z:.2f})")

    gz = GzNode()
    topic = f"/world/{args.world}/dynamic_pose/info"
    ok = gz.subscribe(pose_v_pb2.Pose_V, topic, on_poses)
    log(f"ev_inject: gz-sub={topic}({'ok' if ok else 'FAIL'}) model_re={args.model_re} "
        f"rate={args.rate:.0f}Hz → mavlink ODOMETRY(VISION) → {args.target}")
    if not ok:
        raise SystemExit(2)
    while True:
        time.sleep(1)


if __name__ == "__main__":
    main()

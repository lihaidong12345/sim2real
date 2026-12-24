#!/usr/bin/env python3
"""M2b 降级桥接（票据 12 实测记录）：MAVSDK ↔ ROS2

uXRCE/DDS 原生路线实测卡点（详见票据 12）：WSL2 mirrored 组播不可靠 → agent(FastDDS) 与
CycloneDDS 不互相发现；加载 FastDDS profile 修复发现会触发 agent 2.4.2 + fastdds 2.14 的
建实体段错误；vendored fastdds 2.12 编译又遇 GCC-13 缺 cstdint + 本机 VM 编译期反复崩溃。
本桥用已在 M2a 验证的 MAVSDK 承担 PX4↔ROS2 两侧：

  遥测: MAVSDK position_velocity_ned + attitude_quaternion → /m2b/odom (nav_msgs/Odometry, ENU)
  控制: /m2b/pos_cmd (quadrotor_msgs/PositionCommand, ENU) → MAVSDK offboard setpoint (NED)

状态机: HOLD(悬停流 2.5s) → OFFBOARD+ARM → ENGAGED(发 /m2b/engaged) → 轨迹出现即 TRACK；
pos_cmd 断流 >1.5s 回 ENGAGED 悬停保护。
坐标: ENU=(NED_y, NED_x, -NED_z)（与 M2a metrics.py 同式）；yaw: NED=π/2−ENU。
用法: python3 mavsdk_bridge.py [--trace out.csv]
"""
import argparse
import asyncio
import math
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool

from mavsdk import System
from mavsdk.offboard import OffboardError, PositionNedYaw

Q_DELTA = (0.0, math.sqrt(2) / 2, math.sqrt(2) / 2, 0.0)  # 180° about (1,1,0)/√2


def qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def qnorm(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    return (w / n, x / n, y / n, z / n)


def yaw_enu_to_ned(yaw_enu):
    y = math.pi / 2.0 - yaw_enu
    return math.atan2(math.sin(y), math.cos(y))


class RosBridge(Node):
    def __init__(self, trace_path):
        super().__init__('m2b_mavsdk_bridge')
        # use_sim_time 由代码设置（不走 --ros-args CLI：rclpy 对未知参数会抛
        # UnknownROSArgsError，票据 12 实测坑）
        self.set_parameters([
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub_odom = self.create_publisher(Odometry, '/m2b/odom', 10)
        self.pub_engaged = self.create_publisher(Bool, '/m2b/engaged', 10)
        self.sub_cmd = self.create_subscription(
            PositionCommand, '/m2b/pos_cmd', self.on_cmd, 10)
        self.last_cmd = None
        self.last_cmd_t = 0.0
        self.lock = threading.Lock()
        self.ros_q = (1.0, 0.0, 0.0, 0.0)
        self.trace_f = open(trace_path, 'w', buffering=1, newline='') if trace_path else None
        if self.trace_f:
            self.trace_f.write('t,x,y,z\n')

    def on_cmd(self, pc):
        with self.lock:
            self.last_cmd = pc
            self.last_cmd_t = time.time()

    def publish_odom(self, ned_pos, ned_vel, q_ned):
        q_enu = qnorm(qmul(Q_DELTA, q_ned))
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.child_frame_id = 'x500'
        m.pose.pose.position.x = ned_pos[1]
        m.pose.pose.position.y = ned_pos[0]
        m.pose.pose.position.z = -ned_pos[2]
        m.pose.pose.orientation.w = q_enu[0]
        m.pose.pose.orientation.x = q_enu[1]
        m.pose.pose.orientation.y = q_enu[2]
        m.pose.pose.orientation.z = q_enu[3]
        m.twist.twist.linear.x = ned_vel[1]
        m.twist.twist.linear.y = ned_vel[0]
        m.twist.twist.linear.z = -ned_vel[2]
        self.pub_odom.publish(m)
        if self.trace_f:
            t = self.get_clock().now().nanoseconds() / 1e9
            self.trace_f.write(
                f'{t:.3f},{ned_pos[1]:.3f},{ned_pos[0]:.3f},{-ned_pos[2]:.3f}\n')

    def publish_engaged(self):
        b = Bool()
        b.data = True
        self.pub_engaged.publish(b)

    def get_cmd(self):
        with self.lock:
            return self.last_cmd, self.last_cmd_t

    def close(self):
        if self.trace_f:
            self.trace_f.close()


class Bridge:
    def __init__(self, ros: RosBridge):
        self.ros = ros
        self.drone = System()
        self.state = 'HOLD'
        self.ned_pos = None
        self.ned_vel = (0.0, 0.0, 0.0)
        self.hold = None
        self.t_state = time.time()
        self.arm_tried = False
        self.started = False

    async def run(self):
        print('[bridge] FSM 循环启动', flush=True)
        tick = 0
        while True:
            try:
                await self.fsm_tick()
                tick += 1
                if tick % 200 == 0:
                    print(f'[bridge] FSM 存活 tick={tick} state={self.state}',
                          flush=True)
            except Exception as e:  # noqa: BLE001
                print(f'[bridge] fsm_tick 异常: {e!r}', flush=True)
            await asyncio.sleep(0.05)

    async def pos_stream(self):
        first = True
        async for pos in self.drone.telemetry.position_velocity_ned():
            if first:
                print('[bridge] pos_stream 首条消息', flush=True)
                first = False
            self.ned_pos = (pos.position.north_m, pos.position.east_m,
                            pos.position.down_m)
            self.ned_vel = (pos.velocity.north_m_s, pos.velocity.east_m_s,
                            pos.velocity.down_m_s)
            self.ros.publish_odom(self.ned_pos, self.ned_vel, self.ros.ros_q)

    async def att_stream(self):
        async for q in self.drone.telemetry.attitude_quaternion():
            self.ros.ros_q = (q.w, q.x, q.y, q.z)

    async def fsm_tick(self):
        if self.ned_pos is None:
            return
        s = self.state
        if s == 'HOLD':
            self.hold = self.ned_pos
            await self.push(self.hold, 0.0)
            if time.time() - self.t_state > 2.5:
                self.state = 'ENGAGE'
                self.t_state = time.time()
                print('[bridge] → ENGAGE', flush=True)
        elif s == 'ENGAGE':
            await self.push(self.hold or self.ned_pos, 0.0)
            if not self.started:
                try:
                    await self.push(self.hold or self.ned_pos, 0.0)
                    await asyncio.wait_for(self.drone.offboard.start(), 2.0)
                    self.started = True
                    print('[bridge] offboard started', flush=True)
                except OffboardError as e:
                    print(f'[bridge] offboard start 拒绝: {e._result.result}',
                          flush=True)
                    self.t_state = time.time()
                    return
                except asyncio.TimeoutError:
                    print('[bridge] offboard start 超时重试', flush=True)
                    self.t_state = time.time()
                    return
            if not self.arm_tried and time.time() - self.t_state > 1.0:
                try:
                    await asyncio.wait_for(self.drone.action.arm(), 2.0)
                    self.arm_tried = True
                    print('[bridge] armed', flush=True)
                except Exception as e:  # noqa: BLE001
                    print(f'[bridge] arm 失败重试: {e!r}', flush=True)
                    self.t_state = time.time()
                    return
            if self.arm_tried and time.time() - self.t_state > 2.0:
                self.state = 'ENGAGED'
                self.ros.publish_engaged()
                print('[bridge] ENGAGED — 等 planner 轨迹', flush=True)
        elif s == 'ENGAGED':
            await self.push(self.hold or self.ned_pos, 0.0)
            cmd, t_cmd = self.ros.get_cmd()
            if cmd is not None and time.time() - t_cmd < 0.5:
                self.state = 'TRACK'
                print('[bridge] 收到轨迹 → TRACK', flush=True)
        elif s == 'TRACK':
            cmd, t_cmd = self.ros.get_cmd()
            if cmd is not None and time.time() - t_cmd < 1.5:
                cmd = cmd  # noqa: F841
                ned = (cmd.position.y, cmd.position.x, -cmd.position.z)
                await self.push(ned, yaw_enu_to_ned(cmd.yaw))
            else:
                print('[bridge] pos_cmd 断流 → 悬停保护', flush=True)
                self.hold = self.ned_pos
                self.state = 'ENGAGED'

    async def push(self, ned, yaw_ned):
        # set_position_ned 的 gRPC 调用实测可能无限阻塞（卡死状态机）→ 强制超时
        try:
            await asyncio.wait_for(
                self.drone.offboard.set_position_ned(
                    PositionNedYaw(ned[0], ned[1], ned[2], yaw_ned)), 0.5)
        except asyncio.TimeoutError:
            pass  # 超时按已发送处理：offboard 流以频率为先，丢一拍无害
        except Exception as e:  # noqa: BLE001
            print(f'[bridge] setpoint 异常: {e}', flush=True)


async def amain(argv):
    parser = argparse.ArgumentParser()
    parser.add_argument('--trace', default=None)
    rclpy.init()  # 不传 argv：业务参数与 ROS 参数彻底分离（见 RosBridge 注释）
    args = parser.parse_args(argv[1:])
    ros = RosBridge(args.trace)
    spin = threading.Thread(target=rclpy.spin, args=(ros,), daemon=True)
    spin.start()

    bridge = Bridge(ros)
    print('[bridge] connecting udp://:14540 ...', flush=True)
    await bridge.drone.connect(system_address='udp://:14540')

    async def wait_conn():
        async for st in bridge.drone.core.connection_state():
            if st.is_connected:
                return
    await asyncio.wait_for(wait_conn(), 60)
    print('[bridge] CONNECTED', flush=True)

    await asyncio.gather(
        bridge.pos_stream(),
        bridge.att_stream(),
        bridge.run(),
    )


def main():
    import faulthandler
    faulthandler.dump_traceback_later(30, repeat=True)  # 每 30s 转储线程栈（冻结定位）
    try:
        asyncio.run(amain(sys.argv))
    except asyncio.TimeoutError as e:
        print(f'[bridge] TIMEOUT: {e}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        # 跳过解释器关停：内嵌 mavsdk_server 的 atexit 清理会挂死（M2a 实测坑，外层脚本兜底杀）
        import os
        os._exit(0)


if __name__ == '__main__':
    main()

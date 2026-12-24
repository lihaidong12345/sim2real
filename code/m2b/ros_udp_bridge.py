#!/usr/bin/env python3
"""M2b 桥接（ROS 侧，纯 rclpy——与 mavsdk_io.py 经 UDP 127.0.0.1 交接）

职责:
  - UDP 16100 收遥测 JSON → 发布 /m2b/odom（nav_msgs/Odometry，ENU 世界系）
    NED→ENU 与 M2a metrics.py 同式: ENU=(NED_y, NED_x, -NED_z)
  - 订阅 /m2b/pos_cmd（quadrotor_msgs，ENU）→ 20Hz 发控制帧
    {"cmd":"track","ned":[..],"yaw_ned":..}（无新鲜轨迹则发 hold）
  - UDP 16102 收 engaged 事件 → 发布 /m2b/engaged
  - 票60: UDP 16102 收 failsafe 事件 → trace 冻结(写 F,标记行)+停发 odom/track——
    EKF 发散估计不再外流(planner 输入冻结/监控冻结),由脚本轮询标记提前收尾判 failed
用法: python3 ros_udp_bridge.py [--trace out.csv]
"""
import argparse
import json
import math
import socket
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool, String

Q_DELTA = (0.0, 0.7071067811865476, 0.7071067811865476, 0.0)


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


class RosUdpBridge(Node):
    def __init__(self, trace_path):
        super().__init__('m2b_mavsdk_bridge')
        # Plan B 用 wall time（无 /clock 桥：gz-transport 对慢订阅者无界排队会
        # 撑爆 gz 服务端内存——票据 12 实测）；无深度同步约束，全链 wall 一致。
        self.pub_odom = self.create_publisher(Odometry, '/m2b/odom', 10)
        self.pub_engaged = self.create_publisher(Bool, '/m2b/engaged', 10)
        self.pub_failsafe = self.create_publisher(String, '/m2b/failsafe', 10)
        self.sub_cmd = self.create_subscription(
            PositionCommand, '/m2b/pos_cmd', self.on_cmd, 10)

        self.sk_t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sk_t.bind(('127.0.0.1', 16100))
        self.sk_t.setblocking(False)
        self.sk_c = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sk_e = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sk_e.bind(('127.0.0.1', 16102))
        self.sk_e.setblocking(False)

        self.last_cmd = None
        self.last_cmd_t = 0.0
        self.engaged_sent = False
        self.failsafe_reason = None  # 票60:非 None 即链路已中止(冻结态)
        self.trace_f = open(trace_path, 'w', buffering=1, newline='') \
            if trace_path else None
        if self.trace_f:
            self.trace_f.write('t,x,y,z\n')

        self.create_timer(0.05, self.tick_ctrl)   # 20Hz 控制帧
        self.create_timer(0.02, self.tick_recv)   # 50Hz 收遥测/事件

    # ---- 回调 ----
    def on_cmd(self, pc):
        self.last_cmd = pc
        self.last_cmd_t = time.time()

    # ---- 定时器 ----
    def tick_recv(self):
        try:
            while True:
                data, _ = self.sk_t.recvfrom(4096)
                pkt = json.loads(data)
                ned, vel, q = pkt['ned'], pkt['vel'], pkt['q']
                q_enu = qnorm(qmul(Q_DELTA, tuple(q)))
                # 票60:failsafe 后不再外流发散估计(odom/trace 双冻结)
                if self.failsafe_reason is None:
                    m = Odometry()
                    m.header.stamp = self.get_clock().now().to_msg()
                    m.header.frame_id = 'world'
                    m.child_frame_id = 'x500'
                    m.pose.pose.position.x = ned[1]
                    m.pose.pose.position.y = ned[0]
                    m.pose.pose.position.z = -ned[2]
                    m.pose.pose.orientation.w = q_enu[0]
                    m.pose.pose.orientation.x = q_enu[1]
                    m.pose.pose.orientation.y = q_enu[2]
                    m.pose.pose.orientation.z = q_enu[3]
                    m.twist.twist.linear.x = vel[1]
                    m.twist.twist.linear.y = vel[0]
                    m.twist.twist.linear.z = -vel[2]
                    self.pub_odom.publish(m)
                    if self.trace_f:
                        t = self.get_clock().now().nanoseconds / 1e9
                        self.trace_f.write(
                            f'{t:.3f},{ned[1]:.3f},{ned[0]:.3f},{-ned[2]:.3f}\n')
        except BlockingIOError:
            pass
        try:
            while True:
                data, _ = self.sk_e.recvfrom(4096)
                pkt = json.loads(data)
                if pkt.get('event') == 'engaged' and not self.engaged_sent:
                    b = Bool()
                    b.data = True
                    self.pub_engaged.publish(b)
                    self.engaged_sent = True
                    self.get_logger().info('engaged 事件已转发')
                elif pkt.get('event') == 'failsafe':
                    # 幂等:只认第一次(事件重发容丢包);原因清洗成单行 CSV 安全串
                    reason = str(pkt.get('reason') or 'PX4 failsafe')[:120] \
                        .replace(',', ';').replace('\r', ' ').replace('\n', ' ')
                    if self.failsafe_reason is None:
                        self.failsafe_reason = reason
                        self.get_logger().error(
                            f'failsafe 事件: {reason} — trace 冻结+停发 odom/track')
                        s = String()
                        s.data = reason
                        self.pub_failsafe.publish(s)
                        if self.trace_f:
                            self.trace_f.write(
                                f'F,{time.time():.3f},{reason}\n')
                        self.last_cmd = None  # 控制帧即刻转 hold
        except BlockingIOError:
            pass

    def tick_ctrl(self):
        if self.failsafe_reason is not None:
            pkt = {'cmd': 'hold'}  # 票60:链路中止后不再喂 track
        else:
            pc = self.last_cmd
            fresh = pc is not None and time.time() - self.last_cmd_t < 1.5
            if fresh:
                pkt = {'cmd': 'track',
                       'ned': [pc.position.y, pc.position.x, -pc.position.z],
                       'yaw': yaw_enu_to_ned(pc.yaw)}
            else:
                pkt = {'cmd': 'hold'}
        self.sk_c.sendto(json.dumps(pkt).encode(), ('127.0.0.1', 16101))

    def close(self):
        if self.trace_f:
            self.trace_f.close()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--trace', default=None)
    rclpy.init()
    args = ap.parse_args(sys.argv[1:])
    node = RosUdpBridge(args.trace)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

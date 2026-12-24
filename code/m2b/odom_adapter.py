#!/usr/bin/env python3
"""M2b I2: PX4 VehicleOdometry → nav_msgs/Odometry(ENU world) 适配节点

- 订阅 fmu/out/VehicleOdometry (px4_msgs, NED, 原点=home/ekf origin)
- 发布 /m2b/odom (nav_msgs/Odometry, ENU 米制场景系) —— 与 M2a metrics.py 同一换算式
  ENU=(NED_y, NED_x, -NED_z)，M2a 实飞已验证
- 四元数换算: q_enu = q_delta ⊗ q_ned, q_delta = 180°绕 (1,1,0)/√2（NED↔ENU 轴交换矩阵）
- 时间戳: 节点时钟（use_sim_time + gz /clock 桥）→ 与 gz 深度图时间戳同源，
  grid_map 的 message_filters 近似同步才能配对
- 附带: /vins_estimator/extrinsic（OakD 深度相机 cam2body 外参，1Hz 重发）
  （grid_map 源码硬编码订阅该话题；OakD 安装位姿 (0.12,0.03,0.242) 无旋转，取自 x500_depth SDF）
- 附带: --trace CSV 记录（t,x,y,z ENU，供 M2a metrics.py 复用）

用法: python3 odom_adapter.py [--trace out.csv]
"""
import argparse
import math
import sys

import rclpy
import rclpy.utilities
from rclpy.node import Node
from px4_msgs.msg import VehicleOdometry
from nav_msgs.msg import Odometry

# NED→ENU 轴交换对应的旋转（det=1, 180° about (1,1,0)/√2）
Q_DELTA = (0.0, math.sqrt(2) / 2, math.sqrt(2) / 2, 0.0)  # (w,x,y,z)


def qmul(a, b):
    """四元数乘 (w,x,y,z): a⊗b"""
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


class OdomAdapter(Node):
    def __init__(self, trace_path):
        super().__init__('m2b_odom_adapter')
        self.sub = self.create_subscription(
            VehicleOdometry, '/fmu/out/VehicleOdometry', self.on_vo, 10)
        self.pub = self.create_publisher(Odometry, '/m2b/odom', 10)
        self.pub_ext = self.create_publisher(Odometry, '/vins_estimator/extrinsic', 10)
        self.trace = None
        self.trace_f = None
        if trace_path:
            self.trace_f = open(trace_path, 'w', newline='')
            self.trace_f.write('t,x,y,z\n')
            self.trace = 0
        self.extrinsic_timer = self.create_timer(1.0, self.pub_extrinsic)
        self.pub_extrinsic()
        self.get_logger().info('odom_adapter ready (VO → /m2b/odom ENU)')

    def pub_extrinsic(self):
        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.pose.position.x = 0.12
        m.pose.pose.position.y = 0.03
        m.pose.pose.position.z = 0.242
        m.pose.pose.orientation.w = 1.0
        self.pub_ext.publish(m)

    def on_vo(self, vo: VehicleOdometry):
        # 位置/速度 NED→ENU（与 metrics.py 同式）
        ex, ey, ez = vo.position[1], vo.position[0], -vo.position[2]
        if vo.velocity_frame == VehicleOdometry.VELOCITY_FRAME_NED:
            vx, vy, vz = vo.velocity[1], vo.velocity[0], -vo.velocity[2]
        elif vo.velocity_frame == VehicleOdometry.VELOCITY_FRAME_FRD:
            # 机体系速度经 NED 系四元数旋转到世界系再换轴
            w = vo.q[0]
            qv = (vo.q[1], vo.q[2], vo.q[3])
            v = (vo.velocity[0], vo.velocity[1], vo.velocity[2])
            # v' = v + w*(2*cross(qv,v)) + 2*cross(qv, cross(qv,v))
            tx = 2.0 * (qv[1] * v[2] - qv[2] * v[1])
            ty = 2.0 * (qv[2] * v[0] - qv[0] * v[2])
            tz = 2.0 * (qv[0] * v[1] - qv[1] * v[0])
            vn = (
                v[0] + w * tx + (qv[1] * tz - qv[2] * ty),
                v[1] + w * ty + (qv[2] * tx - qv[0] * tz),
                v[2] + w * tz + (qv[0] * ty - qv[1] * tx),
            )
            vx, vy, vz = vn[1], vn[0], -vn[2]
        else:
            vx = vy = vz = 0.0

        q_enu = qnorm(qmul(Q_DELTA, (vo.q[0], vo.q[1], vo.q[2], vo.q[3])))

        m = Odometry()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'world'
        m.child_frame_id = 'x500'
        m.pose.pose.position.x = ex
        m.pose.pose.position.y = ey
        m.pose.pose.position.z = ez
        m.pose.pose.orientation.w = q_enu[0]
        m.pose.pose.orientation.x = q_enu[1]
        m.pose.pose.orientation.y = q_enu[2]
        m.pose.pose.orientation.z = q_enu[3]
        m.twist.twist.linear.x = vx
        m.twist.twist.linear.y = vy
        m.twist.twist.linear.z = vz
        self.pub.publish(m)

        if self.trace_f is not None:
            t = self.get_clock().now().nanoseconds() / 1e9
            self.trace_f.write(f'{t:.3f},{ex:.3f},{ey:.3f},{ez:.3f}\n')
            self.trace += 1

    def close(self):
        if self.trace_f is not None:
            self.trace_f.close()
            self.get_logger().info(f'trace samples: {self.trace}')


def main():
    import sys
    ap = argparse.ArgumentParser()
    ap.add_argument('--trace', default=None, help='轨迹 CSV 输出路径')
    # --ros-args（use_sim_time 等）由 rclpy 消费，argparse 只看业务参数
    rclpy.init(args=sys.argv)
    argv = rclpy.utilities.remove_ros_args(args=sys.argv)[1:]
    args = ap.parse_args(argv)
    node = OdomAdapter(args.trace)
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

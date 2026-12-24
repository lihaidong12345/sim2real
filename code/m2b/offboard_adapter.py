#!/usr/bin/env python3
"""M2b I2: quadrotor_msgs/PositionCommand → PX4 offboard 适配节点

链路: ego-planner traj_server (/m2b/pos_cmd, ENU) → fmu/in/TrajectorySetpoint (NED)
      + fmu/in/OffboardControlMode 20Hz 流 + fmu/in/VehicleCommand (切 OFFBOARD + 解锁)

状态机:
  WAIT_FMU     等 fmu/out/VehicleOdometry 到流（PX4 SITL 启动完成）
  HOLD         以当前 NED 位置悬停 setpoint 流（20Hz），odom 稳定 2s 后发 OFFBOARD+ARM
  ENGAGE       发模式/解锁命令，轮询 fmu/out/VehicleStatus 确认 armed && nav_state==OFFBOARD(14)
  ENGAGED_HOLD 悬停流，等 /m2b/pos_cmd 出现（planner 被 trigger 触发后规划）
  TRACK        转发最新 PositionCommand（ENU→NED）；pos_cmd 断流 >1.5s 回 HOLD 悬停保护
确认后发布 /m2b/engaged（latched Bool），mission_feeder 据此发 /traj_start_trigger

姿态约定: PositionCommand.yaw 为 ENU 航向；NED yaw = π/2 − yaw_ENU
用法: python3 offboard_adapter.py
"""
import math
import time

import rclpy
from rclpy.node import Node
from px4_msgs.msg import (VehicleOdometry, VehicleStatus, VehicleCommand,
                          OffboardControlMode, TrajectorySetpoint)
from quadrotor_msgs.msg import PositionCommand
from std_msgs.msg import Bool

NAV_STATE_OFFBOARD = 14
CMD_DO_SET_MODE = 176
CMD_ARM_DISARM = 400
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6


class OffboardAdapter(Node):
    def __init__(self):
        super().__init__('m2b_offboard_adapter')
        self.sub_vo = self.create_subscription(
            VehicleOdometry, '/fmu/out/VehicleOdometry', self.on_vo, 10)
        self.sub_status = self.create_subscription(
            VehicleStatus, '/fmu/out/VehicleStatus', self.on_status, 10)
        self.sub_cmd = self.create_subscription(
            PositionCommand, '/m2b/pos_cmd', self.on_pos_cmd, 10)
        self.pub_ocm = self.create_publisher(OffboardControlMode, '/fmu/in/OffboardControlMode', 10)
        self.pub_ts = self.create_publisher(TrajectorySetpoint, '/fmu/in/TrajectorySetpoint', 10)
        self.pub_vc = self.create_publisher(VehicleCommand, '/fmu/in/VehicleCommand', 10)
        self.pub_engaged = self.create_publisher(Bool, '/m2b/engaged', 10)

        self.state = 'WAIT_FMU'
        self.vo_n = 0
        self.hold_pos = None            # NED
        self.state_t = time.time()
        self.armed = False
        self.nav_state = -1
        self.mode_sent = False
        self.arm_sent = False
        self.last_pos_cmd = None        # PositionCommand
        self.last_pos_cmd_t = 0.0
        self.engaged_published = False
        self.create_timer(0.05, self.loop)   # 20Hz

    # ---------- 回调 ----------
    def on_vo(self, vo):
        self.vo_n += 1
        self.hold_pos = (vo.position[0], vo.position[1], vo.position[2])  # NED

    def on_status(self, st):
        self.armed = int(st.arming_state) == VehicleStatus.ARMING_STATE_ARMED
        self.nav_state = int(st.nav_state)

    def on_pos_cmd(self, pc):
        self.last_pos_cmd = pc
        self.last_pos_cmd_t = time.time()

    # ---------- 命令 ----------
    def send_mode_offboard(self):
        c = VehicleCommand()
        c.timestamp = int(self.get_clock().now().nanoseconds() / 1000)
        c.command = CMD_DO_SET_MODE
        c.param1 = 1.0                              # MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        c.param2 = float(PX4_CUSTOM_MAIN_MODE_OFFBOARD << 16)
        c.target_system = 1
        c.target_component = 1
        c.from_external = True
        self.pub_vc.publish(c)

    def send_arm(self, value):
        c = VehicleCommand()
        c.timestamp = int(self.get_clock().now().nanoseconds() / 1000)
        c.command = CMD_ARM_DISARM
        c.param1 = 1.0 if value else 0.0
        c.target_system = 1
        c.target_component = 1
        c.from_external = True
        self.pub_vc.publish(c)

    def publish_ocm(self):
        m = OffboardControlMode()
        m.timestamp = int(self.get_clock().now().nanoseconds() / 1000)
        m.position = True
        m.velocity = False
        m.acceleration = False
        m.attitude = False
        m.body_rate = False
        self.pub_ocm.publish(m)

    def publish_ts(self, ned, yaw_ned=0.0):
        m = TrajectorySetpoint()
        m.timestamp = int(self.get_clock().now().nanoseconds() / 1000)
        m.position[0] = ned[0]
        m.position[1] = ned[1]
        m.position[2] = ned[2]
        m.velocity[0] = m.velocity[1] = m.velocity[2] = float('nan')
        m.acceleration[0] = m.acceleration[1] = m.acceleration[2] = float('nan')
        m.yaw = yaw_ned
        m.yawspeed = float('nan')
        self.pub_ts.publish(m)

    def publish_hold(self):
        if self.hold_pos is None:
            return
        self.publish_ocm()
        self.publish_ts(self.hold_pos, 0.0)

    def publish_track(self):
        pc = self.last_pos_cmd
        ned = (pc.position.y, pc.position.x, -pc.position.z)
        yaw_ned = math.pi / 2.0 - pc.yaw
        yaw_ned = math.atan2(math.sin(yaw_ned), math.cos(yaw_ned))
        self.publish_ocm()
        self.publish_ts(ned, yaw_ned)

    # ---------- 主循环 ----------
    def loop(self):
        s = self.state
        if s == 'WAIT_FMU':
            if self.vo_n > 30:
                self.state = 'HOLD'
                self.state_t = time.time()
                self.get_logger().info('FMU 流就绪 → HOLD')
        elif s == 'HOLD':
            self.publish_hold()
            cmd_fresh = (self.last_pos_cmd is not None
                         and time.time() - self.last_pos_cmd_t < 1.0)
            # 等 odom 稳定 + 首帧轨迹出现（PRESET 模式 odom 一到就自动规划），
            # 避免 OFFBOARD 接管时轨迹时间已推进数秒
            if time.time() - self.state_t > 2.0 and self.hold_pos is not None \
                    and cmd_fresh:
                self.state = 'ENGAGE'
                self.state_t = time.time()
                self.get_logger().info('odom 稳定 + 轨迹就绪 → ENGAGE')
            elif time.time() - self.state_t > 20.0 and self.hold_pos is not None:
                self.state = 'ENGAGE'
                self.state_t = time.time()
                self.get_logger().warn('20s 未收到轨迹，强制 ENGAGE（planner 异常排查用）')
        elif s == 'ENGAGE':
            self.publish_hold()
            if not self.mode_sent:
                self.send_mode_offboard()
                self.mode_sent = True
            if self.mode_sent and not self.arm_sent and time.time() - self.state_t > 1.0:
                self.send_arm(True)
                self.arm_sent = True
            if self.armed and self.nav_state == NAV_STATE_OFFBOARD:
                self.state = 'ENGAGED_HOLD'
                self.state_t = time.time()
                self.get_logger().info('OFFBOARD 已确认 → 等 planner 轨迹')
            elif time.time() - self.state_t > 8.0:
                # 重试一轮（armed/offboard 未确认）
                self.mode_sent = self.arm_sent = False
                self.state_t = time.time()
                self.get_logger().warn(f'engage 超时重试 (armed={self.armed} nav={self.nav_state})')
        elif s == 'ENGAGED_HOLD':
            self.publish_hold()
            if not self.engaged_published:
                b = Bool()
                b.data = True
                self.pub_engaged.publish(b)
                self.engaged_published = True
            if self.last_pos_cmd is not None and time.time() - self.last_pos_cmd_t < 0.5:
                self.state = 'TRACK'
                self.get_logger().info('收到轨迹 → TRACK')
        elif s == 'TRACK':
            if self.last_pos_cmd is not None and time.time() - self.last_pos_cmd_t < 1.5:
                self.publish_track()
            else:
                self.get_logger().warn('pos_cmd 断流 >1.5s → HOLD 悬停保护', throttle_duration_sec=2.0)
                self.publish_hold()


def main():
    import sys
    rclpy.init(args=sys.argv)
    node = OffboardAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

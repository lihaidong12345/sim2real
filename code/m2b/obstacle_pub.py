#!/usr/bin/env python3
"""M2b Plan B：障碍点云发布节点（世界系 CSV → /m2b/cloud, PointCloud2, 1Hz）

用法: python3 obstacle_pub.py <cloud.csv> [--rate 1.0]
"""
import argparse
import struct
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField


class ObstaclePub(Node):
    def __init__(self, csv_path, rate):
        super().__init__('m2b_obstacle_pub')
        # 注意：勿设 use_sim_time——Plan B 不桥 /clock，ROS 时间冻结在 0 会使
        # 定时器永不触发，点云只在构造时发布一次、planner 订阅后永远收不到
        # （2026-09-06 avoid case4-7 空地图根因）。Plan B 全链 wall time。
        self.pub = self.create_publisher(PointCloud2, '/m2b/cloud', 10)
        pts = []
        with open(csv_path, encoding='utf-8') as f:
            next(f)
            for ln in f:
                x, y, z = ln.strip().split(',')
                pts.append((float(x), float(y), float(z)))
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        data = b''.join(struct.pack('fff', *p) for p in pts)

        def make_msg():
            m = PointCloud2()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'world'
            m.height = 1
            m.width = len(pts)
            m.fields = fields
            m.is_bigendian = False
            m.point_step = 12
            m.row_step = 12 * len(pts)
            m.data = data
            m.is_dense = True
            return m

        self._msg = make_msg()
        n = max(1, int(1.0 / rate))
        self.create_timer(n, self.pub_once)
        self.pub_once()
        self.get_logger().info(f'obstacle cloud: {len(pts)} pts @ {rate}Hz')

    def pub_once(self):
        self._msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self._msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--rate', type=float, default=1.0)
    rclpy.init()
    args = ap.parse_args(sys.argv[1:])
    node = ObstaclePub(args.csv, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

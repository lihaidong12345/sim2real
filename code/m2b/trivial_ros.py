#!/usr/bin/env python3
"""C14 bisect 最小探针：rclpy init + 空节点 spin。

仅制造一个 DDS 参与者（SPDP 发现流量），零话题、零数据。
用于回答：泄漏是否由「DDS 参与者存在」本身触发（参与者数假说），
还是由具体组件/话题数据触发（组件/流量假说）。
"""
import rclpy
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node('c14_trivial_probe')
    node.get_logger().info('c14 trivial participant up (no topics, no data)')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

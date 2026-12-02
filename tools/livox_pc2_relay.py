#!/usr/bin/env python3
"""실시간: /livox/lidar (livox CustomMsg) -> /livox/points (PointCloud2, 점마다 time 필드). GLIM 실시간 입력용.
run_field.sh 가 SLAM=glim (기본) 일 때 띄운다. 변환은 tools/livox_to_pc2.py 와 같다.
"""
import os
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

from livox_ros_driver2.msg import CustomMsg

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from livox_to_pc2 import to_pc2  # noqa: E402


class Relay(Node):
    def __init__(self):
        super().__init__('livox_pc2_relay')
        self.pub = self.create_publisher(PointCloud2, '/livox/points', qos_profile_sensor_data)
        self.create_subscription(CustomMsg, '/livox/lidar', self.on_msg, qos_profile_sensor_data)
        self.n = 0

    def on_msg(self, m):
        self.pub.publish(to_pc2(m))
        self.n += 1
        if self.n == 1:
            self.get_logger().info('첫 스캔 변환')


def main():
    rclpy.init()
    rclpy.spin(Relay())


if __name__ == '__main__':
    main()

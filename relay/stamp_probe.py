#!/usr/bin/env python3
"""/livox/imu, /livox/lidar 타임스탬프 품질 측정 (시각 보정 시험용)."""
import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from livox_ros_driver2.msg import CustomMsg

dur = float(sys.argv[1]) if len(sys.argv) > 1 else 15
rclpy.init()
n = Node('stamp_probe')
imu, lid = [], []
n.create_subscription(Imu, '/livox/imu', lambda m: imu.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time())), 1000)
n.create_subscription(CustomMsg, '/livox/lidar', lambda m: lid.append((m.timebase * 1e-9, time.time())), 100)
end = time.time() + dur
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
for name, a in (('imu', imu), ('lidar', lid)):
    a = np.array(a)
    if len(a) < 3:
        print(name, '데이터 없음'); continue
    d = np.diff(a[:, 0]) * 1000
    print(f'{name}: {len(a)}개, 간격 중앙값 {np.median(d):.2f} ms, 표준편차 {d.std():.2f} ms, 최소 {d.min():.2f} 최대 {d.max():.2f}, 뒤로 간 횟수 {(d < 0).sum()}')

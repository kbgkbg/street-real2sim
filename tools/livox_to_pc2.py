#!/usr/bin/env python3
"""녹화의 /livox/lidar (livox CustomMsg) 를 sensor_msgs/PointCloud2 로 바꾼 녹화를 만든다 (GLIM 등 표준 형식만 읽는 도구용).

점 필드: x y z intensity (float32), time (float32, 스캔 시작부터 초) -> GLIM 이 점마다 시각으로 움직임 보정.
IMU 는 시각 순으로 정렬하고 같은 시각 중복을 뺀다 (셀룰러 중계로 순서가 바뀐 IMU).
사용 (source env.sh): python3 livox_to_pc2.py <rosbag 폴더> -o <출력 폴더>
"""
import argparse
import os
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField

from livox_ros_driver2.msg import CustomMsg

DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('time', '<f4')])


def to_pc2(m):
    n = len(m.points)
    a = np.zeros(n, DTYPE)
    if n:
        p = np.array([(q.x, q.y, q.z, q.reflectivity, q.offset_time) for q in m.points], np.float64)
        a['x'], a['y'], a['z'], a['intensity'] = p[:, 0], p[:, 1], p[:, 2], p[:, 3]
        a['time'] = p[:, 4] * 1e-9
        a = a[np.linalg.norm(p[:, :3], axis=1) > 0.1]
    msg = PointCloud2()
    msg.header = m.header
    # 시각은 메시지 머리(header.stamp)를 그대로 쓴다. 실제 녹화는 timebase 와 같고, 가짜 라이다는 timebase 가 부팅 후 시간이라 다르다
    msg.height, msg.width = 1, len(a)
    msg.fields = [PointField(name=k, offset=DTYPE.fields[k][1], datatype=PointField.FLOAT32, count=1) for k in DTYPE.names]
    msg.is_bigendian, msg.point_step = False, DTYPE.itemsize
    msg.row_step, msg.is_dense = DTYPE.itemsize * len(a), True
    msg.data = a.tobytes()
    return msg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', required=True)
    args = ap.parse_args()
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/livox/lidar', '/livox/imu']))
    imu, clouds = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/livox/imu':
            m = deserialize_message(data, Imu)
            imu.append((m.header.stamp.sec * 10 ** 9 + m.header.stamp.nanosec, m))
        else:
            m = deserialize_message(data, CustomMsg)
            clouds.append((int(m.timebase), to_pc2(m)))
    imu.sort(key=lambda x: x[0])
    uniq = [x for k, x in enumerate(imu) if k == 0 or x[0] > imu[k - 1][0]]
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=args.out, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    w.create_topic(rosbag2_py.TopicMetadata(0, '/livox/imu', 'sensor_msgs/msg/Imu', 'cdr'))
    w.create_topic(rosbag2_py.TopicMetadata(1, '/livox/points', 'sensor_msgs/msg/PointCloud2', 'cdr'))
    ev = [(t, '/livox/imu', m) for t, m in uniq] + [(t, '/livox/points', m) for t, m in clouds]
    ev.sort(key=lambda e: e[0])
    for t, topic, m in ev:
        w.write(topic, serialize_message(m), t)
    del w
    print(f'IMU {len(imu)} -> {len(uniq)}, 점구름 {len(clouds)}개 -> {args.out}')


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""녹화(rosbag)를 FAST-LIO 에 다시 넣어서 설정별 결과를 비교한다. 현장 실행과 안 섞이게 다른 ROS_DOMAIN_ID 를 쓴다.

같은 자리로 돌아온 녹화라면 끝-시작 차이가 곧 누적 오차다: 수평(m)과 높이(m)로 나눠 보여 준다.
사용 (source env.sh 후):
  python3 tools/replay_slam.py bags/<구간>/<구간>_0.mcap                                  (지금 설정)
  python3 tools/replay_slam.py <mcap> --set mapping.extrinsic_est_en=false --tag noext
  python3 tools/replay_slam.py <mcap> --recorded                                         (녹화된 /Odometry 만 분석)
결과: logs/replay/<tag>.npz (t, p, q), 표준 출력에 오차 요약
"""
import argparse
import os
import signal
import subprocess
import sys
import time

import numpy as np
import yaml

WS = os.path.expanduser('~/livox_ws')
BASE_CFG = os.path.join(WS, 'install/fast_lio/share/fast_lio/config/mid360.yaml')


def read_topic(bag, topic, kind):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while r.has_next():
        _, d, _ = r.read_next()
        out.append(deserialize_message(d, kind))
    return out


def up_vector(bag, seconds=1.0):
    """처음 정지 구간의 가속도 평균 = 위쪽 (FAST-LIO 세계 좌표 = 시작 때 IMU 좌표)."""
    from sensor_msgs.msg import Imu
    msgs = read_topic(bag, '/livox/imu', Imu)
    t0 = msgs[0].header.stamp.sec + msgs[0].header.stamp.nanosec * 1e-9
    a = [(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z) for m in msgs
         if m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 - t0 < seconds]
    u = np.mean(a, 0)
    return u / np.linalg.norm(u)


def odom_arrays(msgs):
    t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs])
    p = np.array([(m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z) for m in msgs])
    q = np.array([(m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z,
                   m.pose.pose.orientation.w) for m in msgs])
    return t, p, q


def summary(t, p, up, label):
    d = p - p[0]
    h = d @ up
    horiz = d - np.outer(h, up)
    length = np.linalg.norm(np.diff(p, axis=0), axis=1).sum()
    end_h, end_xy = h[-1], np.linalg.norm(horiz[-1])
    print(f'[{label}] {t[-1] - t[0]:.0f}초, 이동 {length:.0f} m | 끝-시작: 수평 {end_xy:.2f} m, 높이 {end_h:+.2f} m '
          f'({100 * abs(end_h) / max(length, 1):.1f}%) | 높이 범위 {h.min():+.1f} ~ {h.max():+.1f} m')
    return dict(length=length, end_xy=end_xy, end_h=end_h)


def clean_bag(src, dst, max_gap=5.0):
    """셀룰러 중계로 순서가 바뀐 IMU 를 시각 순으로 다시 정렬하고 같은 시각 중복을 뺀다.
    5초 넘는 틈이 있으면 그 앞까지만 쓴다 (구간 끝에 멈춰 있다가 다시 붙은 데이터)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message, serialize_message
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import Imu
    imu = read_topic(src, '/livox/imu', Imu)
    lid = read_topic(src, '/livox/lidar', CustomMsg)
    st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    imu.sort(key=st)
    uniq, last = [], None
    for m in imu:
        if last is None or st(m) - last > 1e-6:
            uniq.append(m)
            last = st(m)
    lt = np.array([m.timebase * 1e-9 for m in lid])
    gaps = np.where(np.diff(lt) > max_gap)[0]
    t_end = lt[gaps[0]] + 0.2 if len(gaps) else lt[-1] + 1
    lid = [m for m, t in zip(lid, lt) if t <= t_end]
    uniq = [m for m in uniq if st(m) <= t_end]
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    w.create_topic(rosbag2_py.TopicMetadata(0, '/livox/imu', 'sensor_msgs/msg/Imu', 'cdr'))
    w.create_topic(rosbag2_py.TopicMetadata(1, '/livox/lidar', 'livox_ros_driver2/msg/CustomMsg', 'cdr'))
    ev = [(st(m), '/livox/imu', m) for m in uniq] + [(m.timebase * 1e-9, '/livox/lidar', m) for m in lid]
    ev.sort(key=lambda e: e[0])
    for t, topic, m in ev:
        w.write(topic, serialize_message(m), int(t * 1e9))
    del w
    print(f'정리: IMU {len(imu)} -> {len(uniq)}, 라이다 {len(lid)} 스캔, {ev[-1][0] - ev[0][0]:.0f}초')


def write_cfg(path, sets):
    with open(BASE_CFG) as f:
        cfg = yaml.safe_load(f)
    p = cfg['/**']['ros__parameters']
    p['pcd_save']['pcd_save_en'] = False
    p['publish']['map_en'] = False
    p['publish']['path_en'] = False
    p['map_file_path'] = '/dev/null'
    for s in sets:
        k, v = s.split('=', 1)
        node = p
        keys = k.split('.')
        for key in keys[:-1]:
            node = node[key]
        node[keys[-1]] = yaml.safe_load(v)
    with open(path, 'w') as f:
        yaml.safe_dump(cfg, f)


def replay(bag, cfg_path, rate, domain):
    import rclpy
    from nav_msgs.msg import Odometry
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    slam = subprocess.Popen(['ros2', 'run', 'fast_lio', 'fastlio_mapping', '--ros-args', '--params-file', cfg_path],
                            env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    rclpy.init()
    node = rclpy.create_node('replay_odom_rec')
    got = []
    node.create_subscription(Odometry, '/Odometry', got.append, 1000)
    time.sleep(3)
    play = subprocess.Popen(['ros2', 'bag', 'play', bag, '-r', str(rate), '--topics', '/livox/lidar', '/livox/imu'],
                            env=env, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)
    while play.poll() is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    end = time.time() + 3
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    os.killpg(slam.pid, signal.SIGINT)
    try:
        slam.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(slam.pid, signal.SIGKILL)
    node.destroy_node()
    rclpy.shutdown()
    return got


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='mcap 파일 (녹화 중인 구간도 파일을 직접 주면 된다)')
    ap.add_argument('--set', action='append', default=[], help='설정 바꾸기: mapping.extrinsic_est_en=false')
    ap.add_argument('--tag', default='base')
    ap.add_argument('--rate', type=float, default=1.0)
    ap.add_argument('--domain', type=int, default=77)
    ap.add_argument('--clean', action='store_true', help='IMU 순서 정렬 + 끝의 긴 틈 뒤 자르기 후 재생')
    ap.add_argument('--recorded', action='store_true', help='다시 돌리지 않고 녹화된 /Odometry 만 분석')
    args = ap.parse_args()
    from nav_msgs.msg import Odometry
    if args.clean:
        dst = os.path.join(WS, 'logs/replay', os.path.basename(args.bag).replace('.mcap', '') + '_clean')
        if not os.path.exists(dst):
            os.makedirs(os.path.dirname(dst), exist_ok=True)
            clean_bag(args.bag, dst)
        args.bag = dst
    up = up_vector(args.bag)
    out_dir = os.path.join(WS, 'logs/replay')
    os.makedirs(out_dir, exist_ok=True)
    if args.recorded:
        msgs = read_topic(args.bag, '/Odometry', Odometry)
    else:
        cfg = os.path.join(out_dir, f'{args.tag}.yaml')
        write_cfg(cfg, args.set)
        msgs = replay(args.bag, cfg, args.rate, args.domain)
    if len(msgs) < 10:
        sys.exit(f'/Odometry 가 {len(msgs)}개뿐: FAST-LIO 가 안 돌았음')
    t, p, q = odom_arrays(msgs)
    np.savez(os.path.join(out_dir, f'{args.tag}.npz'), t=t, p=p, q=q, up=up)
    summary(t, p, up, args.tag)


if __name__ == '__main__':
    main()

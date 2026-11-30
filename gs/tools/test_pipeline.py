#!/usr/bin/env python3
"""촬영 세션 -> calib_sync -> export_dataset 전체 경로 합성 시험.

합성 방 안을 라이다+아이패드가 함께 움직인다고 보고 아이패드 세션 폴더(사진, frames.jsonl, imu.csv, meta.json)를
실제 형식 그대로 쓴 뒤, 시간·외부 파라미터를 다시 찾고 데이터셋 자세가 정답과 맞는지 본다.
사용: python3 test_pipeline.py <출력 폴더>   (ROS 환경의 시스템 python3)
"""
import json
import os
import sys

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation as R

import calib_sync as cs
from export_dataset import export
from make_synthetic import render, room_points, write_pcd

OUT = sys.argv[1] if len(sys.argv) > 1 else '/tmp/gs_pipeline_test'
OFFSET, CLOCK_ERR, T_END = 5432.1, -0.35, 60.0
rng = np.random.default_rng(3)


def rotvec(t):  # 라이다 body 회전: 천천히 둘러보며 흔들기
    return np.stack([0.25 * np.sin(0.9 * t) + 0.1 * np.sin(3.1 * t), 0.2 * np.sin(0.7 * t + 1) + 0.1 * np.sin(2.7 * t),
                     0.9 * np.sin(0.15 * t) + 0.2 * np.sin(1.3 * t)], -1)


def pos(t):
    return np.stack([0.8 * np.sin(0.1 * t), 0.6 * np.sin(0.13 * t + 1), 1.2 + 0.05 * np.sin(0.8 * t)], -1)


def pose(t):
    T = np.repeat(np.eye(4)[None], len(t), 0)
    T[:, :3, :3] = R.from_rotvec(rotvec(t)).as_matrix()
    T[:, :3, 3] = pos(t)
    return T


def omega(t, h=1e-4):
    return (R.from_rotvec(rotvec(t - h)).inv() * R.from_rotvec(rotvec(t + h))).as_rotvec() / (2 * h)


# 정답: 카메라는 body +x 를 본다 (OpenGL: -z 가 앞), 약간 기울고 10 cm 떨어짐
X = np.eye(4)
X[:3, :3] = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0.0]]) @ R.from_euler('xyz', [3, -2, 1], degrees=True).as_matrix()
X[:3, 3] = [0.06, 0.02, 0.10]
R_BI = R.from_euler('xyz', [0, 90, 90], degrees=True).as_matrix()   # 아이패드 IMU 방향
W = np.eye(4)
W[:3, :3] = R.from_euler('z', -50, degrees=True).as_matrix()
W[:3, 3] = [0.4, 2.0, -1.0]                                            # ARKit 월드는 라이다 월드와 다름

# 라이다 쪽 (rosbag 대신 dict)
t_l = np.arange(0, T_END, 1 / 200)
bag = {'imu_t': t_l, 'imu_recv': t_l + 1.7e9 + 0.03 + np.abs(rng.normal(0, 0.01, len(t_l))),
       'imu_w': omega(t_l) + rng.normal(0, 0.005, (len(t_l), 3))}
t_o = np.arange(0, T_END, 0.1)
To = pose(t_o)
bag.update(odom_t=t_o, odom_p=To[:, :3, 3], odom_q=R.from_matrix(To[:, :3, :3]).as_quat())

# 아이패드 세션 폴더 (실제 앱과 같은 형식)
ses = os.path.join(OUT, 'session')
os.makedirs(os.path.join(ses, 'images'), exist_ok=True)
with open(os.path.join(ses, 'meta.json'), 'w') as f:
    json.dump({'start': {'uptime': 50.0, 'wall': 50.0 + 1.7e9 + OFFSET + CLOCK_ERR}}, f)
t_i = np.arange(3, T_END - 3, 1 / 100)                 # 라이다 시계 기준
with open(os.path.join(ses, 'imu.csv'), 'w') as f:
    f.write('t,gx,gy,gz,ax,ay,az,qx,qy,qz,qw\n')
    for t, w in zip(t_i - OFFSET, omega(t_i) @ R_BI + rng.normal(0, 0.005, (len(t_i), 3))):
        f.write(f'{t:.6f},{w[0]:.6f},{w[1]:.6f},{w[2]:.6f},0,0,-1,0,0,0,1\n')
xyz, rgb = room_points(rng, 1_500_000)
w, h, fx, cx, cy = 480, 360, 380.0, 239.5, 179.5
K = [fx, 0, cx, 0, fx, cy, 0, 0, 1]
t_c = np.arange(4, T_END - 4, 0.3)
truth = {}
with open(os.path.join(ses, 'frames.jsonl'), 'w') as f:
    for n, (t, P) in enumerate(zip(t_c, pose(t_c)), 1):
        c2w = P @ X
        name = f'images/{n:06d}.jpg'
        Image.fromarray(render(xyz, rgb, c2w, fx, fx, cx, cy, w, h)).save(os.path.join(ses, name), quality=95)
        C = W @ c2w
        C[:3, 3] += rng.normal(0, 0.003, 3)            # ARKit 잡음
        f.write(json.dumps({'t': t - OFFSET, 'file': name, 'w': w, 'h': h, 'K': K, 'T_world_cam': C.reshape(-1).tolist(),
                            'tracking': 'normal', 'exposure': 0.004}) + '\n')
        truth[os.path.basename(name)] = c2w
pcd = os.path.join(OUT, 'map.pcd')
write_pcd(pcd, xyz[rng.choice(len(xyz), 200_000, replace=False)])

# 실행
ipad = cs.load_ipad(ses)
sync = cs.run(bag, ipad)
print(f"시간차 오차 {1000 * (sync['offset'] - OFFSET):.2f} ms, hand-eye 쌍 {sync['hand_eye']['pairs']}")
frames = export(bag, ipad, sync, ses, pcd, os.path.join(OUT, 'dataset'), downscale=1, max_blur_px=50)
rot_err, pos_err = [], []
for fr in frames:
    T, G = np.array(fr['transform_matrix']), truth[os.path.basename(fr['file_path'])]
    rot_err.append(np.degrees(np.linalg.norm(R.from_matrix(T[:3, :3].T @ G[:3, :3]).as_rotvec())))
    pos_err.append(np.linalg.norm(T[:3, 3] - G[:3, 3]))
print(f'데이터셋 자세 오차: 회전 중앙값 {np.median(rot_err):.3f}도 (최대 {max(rot_err):.3f}), 위치 중앙값 {1000 * np.median(pos_err):.1f} mm (최대 {1000 * max(pos_err):.1f})')
assert abs(sync['offset'] - OFFSET) < 0.005 and np.median(rot_err) < 0.3 and np.median(pos_err) < 0.01
print('OK')

#!/usr/bin/env python3
"""FAST-LIO 가 미끄러지거나 망가진 녹화에서, 아이패드 ARKit 카메라 자세를 라이다 자세 대신 쓴다.

지금 장착(라이다 윗면이 정면)은 곧은 골목에서 앞뒤 이동을 놓쳐 FAST-LIO 가 미끄러진다 (2026-12-02 두 번).
ARKit 은 카메라 무늬로 앞뒤 이동을 잡으므로 그 구간에서도 멀쩡하다. 대신 라이다보다 덜 정밀하고 3.3 Hz 다.
-> 라이다 자세(body) B(t) = C(t) X^-1  (C: ARKit 카메라 자세, X = T_body_cam)
   시각은 calib_sync 의 offset (IMU 상관) 으로 라이다 시계로 바꾼다.
-> 결과 bag.npz 는 rosbag 의 IMU 는 그대로, /Odometry 만 ARKit 에서 온 자세로 바꾼 것.
   loop_close.py --odom <bag.npz> 로 라이다 스캔을 이 자세로 쌓고, 두 번 지나간 곳을 맞춘다.

사용: python3 arkit_odom.py <rosbag> <아이패드 세션> --sync <sync.json> [--X X.npy] [--skip 20] -o <bag.npz>
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_sync as cs  # noqa: E402

Y_UP_TO_Z_UP = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])   # ARKit 세계(y 위) -> z 위


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('session')
    ap.add_argument('--sync', required=True, help='calib_sync 결과 (offset, T_body_cam)')
    ap.add_argument('--X', default=None, help='T_body_cam 4x4 .npy (없으면 sync 의 것)')
    ap.add_argument('--cam-t', type=float, nargs=3, default=None, help='X 의 이동 성분을 실측값으로')
    ap.add_argument('--skip', type=float, default=20.0, help='라이다 녹화 처음 N 초는 버림 (ARKit 이 자리 잡는 동안)')
    ap.add_argument('--max-step', type=float, default=0.8, help='사진 사이 이만큼(m) 넘게 뛰면 ARKit 튐으로 보고 버림')
    ap.add_argument('-o', '--out', required=True)
    args = ap.parse_args()

    bag = cs.load_bag(args.bag)
    ip = cs.load_ipad(args.session)
    sync = json.load(open(args.sync))
    X = np.load(args.X) if args.X else np.array(sync['T_body_cam'])
    if args.cam_t is not None:
        X[:3, 3] = args.cam_t
    t = ip['cam_t'] + sync['offset']
    C = np.einsum('ij,njk->nik', Y_UP_TO_Z_UP, ip['cam_T'])
    B = C @ np.linalg.inv(X)
    ok = np.array([f.get('tracking') == 'normal' for f in ip['frames']])
    ok &= (t >= bag['imu_t'][0] + args.skip) & (t <= bag['imu_t'][-1])
    step = np.r_[0, np.linalg.norm(np.diff(B[:, :3, 3], axis=0), axis=1)]
    jump = step > args.max_step
    ok &= ~jump & ~np.r_[jump[1:], False]                     # 튄 사진과 그 앞 사진
    idx = np.nonzero(ok)[0]
    out = dict(bag)
    out['odom_t'] = t[idx]
    out['odom_p'] = B[idx, :3, 3]
    out['odom_q'] = R.from_matrix(B[idx, :3, :3]).as_quat()
    np.savez(args.out, **out)
    length = np.linalg.norm(np.diff(out['odom_p'], axis=0), axis=1).sum()
    print(f'[arkit] 자세 {len(idx)}개 ({t[idx[-1]] - t[idx[0]]:.0f}초, {length:.0f} m), 튐 {int(jump.sum())}곳 뺌 -> {args.out}')


if __name__ == '__main__':
    main()

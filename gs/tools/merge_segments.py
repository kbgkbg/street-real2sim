#!/usr/bin/env python3
"""'이어 찍기'로 나뉜 구간들을 하나의 좌표계로 합친다 (3DGS 용).

run_field.sh 한 번 실행에 구간이 여러 개 생길 수 있다: bags/field_<시각>, field_<시각>_2, ...
맵 서버가 logs/field_<시각>/segments.jsonl 에 구간마다 '맵 좌표 = T @ 중력회전 @ FAST-LIO 좌표' 를 남긴다.
- 'resume' 구간은 앞 구간과 같은 맵에 이어 붙는다. '새 맵' 구간부터는 별개의 맵이라 따로 묶인다.
- 발산한 부분은 뺀다: 자세가 초속 15 m 넘게 움직인 시각의 1초 전부터 그 구간 끝까지.

사용: python3 merge_segments.py ~/livox_ws/logs/field_<시각> [-o 출력 폴더]   (ROS 환경의 시스템 python3)
출력: <출력>/group<N>/bag.npz, map.pcd  -> make_3dgs.sh <bag.npz> <아이패드 세션> <map.pcd>
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_sync as cs  # noqa: E402
from export_dataset import read_pcd_xyz  # noqa: E402
from make_synthetic import write_pcd  # noqa: E402

WS = os.path.expanduser('~/livox_ws')
DIVERGE_SPEED = 15.0


def segment_groups(log_dir):
    """[[(구간 이름, 4x4 맵<-FAST-LIO), ...], ...]  같은 맵끼리 한 묶음."""
    groups, cur, T_pending = [], None, {}
    with open(os.path.join(log_dir, 'segments.jsonl')) as f:
        rows = [json.loads(line) for line in f if line.strip()]
    for r in rows:
        if r['kind'] == 'gravity':
            G = np.eye(4)
            G[:3, :3] = r['gravity_rot']
            if not r['resume'] or cur is None:
                cur = []
                groups.append(cur)
                cur.append([r['segment'], G])            # 새 맵: 맵 좌표 = 중력회전 @ FAST-LIO
            else:
                T_pending[r['segment']] = G              # 위치를 찾으면 T 를 곱한다
        elif r['kind'] == 'resume' and r['segment'] in T_pending:
            cur.append([r['segment'], np.array(r['T_old_from_new_gravity']) @ T_pending.pop(r['segment'])])
    for name in T_pending:
        print(f'[merge] {name}: 위치를 못 찾고 끝난 구간이라 뺀다')
    return groups


def cut_divergence(bag):
    p, t = bag['odom_p'], bag['odom_t']
    v = np.linalg.norm(np.diff(p, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)
    bad = np.nonzero(v > DIVERGE_SPEED)[0]
    if not len(bad):
        return bag, None
    t_cut = t[bad[0]] - 1.0
    keep_o, keep_i = t < t_cut, bag['imu_t'] < t_cut
    out = dict(bag)
    for k in ('odom_t', 'odom_p', 'odom_q'):
        out[k] = bag[k][keep_o]
    for k in ('imu_t', 'imu_recv', 'imu_w', 'imu_a'):
        out[k] = bag[k][keep_i]
    return out, t_cut


def transform_bag(bag, T):
    out = dict(bag)
    out['odom_p'] = bag['odom_p'] @ T[:3, :3].T + T[:3, 3]
    out['odom_q'] = (R.from_matrix(T[:3, :3]) * R.from_quat(bag['odom_q'])).as_quat()
    return out


def merge(log_dir, out_dir):
    results = []
    for gi, group in enumerate(segment_groups(log_dir), 1):
        bags, clouds = [], []
        for name, T in group:
            bag_dir, pcd = os.path.join(WS, 'bags', name), os.path.join(WS, 'maps', name + '.pcd')
            if not os.path.isdir(bag_dir):
                print(f'[merge] {name}: rosbag 없음, 건너뜀')
                continue
            bag, t_cut = cut_divergence(cs.load_bag(bag_dir))
            if t_cut is not None:
                # FAST-LIO 맵 PCD 에는 발산 쓰레기가 섞여 있으니, 발산 전 스캔을 자세로 다시 쌓아서 맵을 만든다
                from check_map import load_scans, to_world, voxel
                scans = [(t, p) for t, p in load_scans(bag_dir, 2) if t[-1] < t_cut]
                if scans:
                    tt, pp = to_world(scans, bag)
                    pp, _ = voxel(pp, tt, 0.03)
                    clouds.append(pp @ T[:3, :3].T + T[:3, 3])
                print(f'[merge] {name}: 발산 부분 제외, 발산 전 스캔 {len(scans)}개로 맵을 다시 쌓음')
            elif os.path.exists(pcd):
                clouds.append(read_pcd_xyz(pcd) @ T[:3, :3].T + T[:3, 3])
            if len(bag['odom_t']) < 10:
                continue
            bags.append(transform_bag(bag, T))
            print(f'[merge] {name}: 자세 {len(bag["odom_t"])}개, {bag["odom_t"][-1] - bag["odom_t"][0]:.0f}초')
        if not bags:
            continue
        merged = {k: np.concatenate([b[k] for b in bags]) for k in bags[0]}
        o, i = np.argsort(merged['odom_t']), np.argsort(merged['imu_t'])
        for k in ('odom_t', 'odom_p', 'odom_q'):
            merged[k] = merged[k][o]
        for k in ('imu_t', 'imu_recv', 'imu_w', 'imu_a'):
            merged[k] = merged[k][i]
        d = os.path.join(out_dir, f'group{gi}')
        os.makedirs(d, exist_ok=True)
        np.savez(os.path.join(d, 'bag.npz'), **merged)
        if clouds:
            write_pcd(os.path.join(d, 'map.pcd'), np.vstack(clouds))
        print(f'[merge] 묶음 {gi}: 구간 {len(bags)}개 -> {d}')
        results.append(d)
    return results


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('log_dir')
    ap.add_argument('-o', '--out', default=None)
    args = ap.parse_args()
    out = args.out or os.path.join(WS, 'gs', 'data', 'merged_' + os.path.basename(os.path.normpath(args.log_dir)))
    for d in merge(args.log_dir, out):
        print(f'다음: ~/livox_ws/gs/make_3dgs.sh {d}/bag.npz <아이패드 세션> {d}/map.pcd')


if __name__ == '__main__':
    main()

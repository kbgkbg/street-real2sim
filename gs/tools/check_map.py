#!/usr/bin/env python3
"""맵 어긋남 검사: 같은 곳을 다시 지나갔을 때(왕복 골목 등) 두 번 찍힌 면이 얼마나 어긋나는지 잰다.

FAST-LIO 에는 loop closure 가 없어서, 오차가 쌓이면 같은 벽이 두 겹으로 남는다. 3DGS 에서는 흐릿하게 나온다.
- rosbag 의 /livox/lidar 를 /Odometry 로 세계 좌표에 놓는다 (점마다 시각으로 자세 보간 = 움직임 보정).
- 시간을 CHUNK 초 단위로 나누고, 서로 멀리 떨어진 시간 구간끼리 겹치는 점의 '면까지 거리'(점-면 거리)를 잰다.
- 중앙값이 3 cm 이하면 좋음, 3~10 cm 면 학습 중 자세 미세 조정(train_gs.py --pose-opt) 권장, 10 cm 넘으면 loop closure 필요.

사용: python3 check_map.py <rosbag 폴더> [--every 3]   (ROS 환경의 시스템 python3)
"""
import argparse
import os
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_sync as cs  # noqa: E402

T_IMU_LIDAR = np.array([-0.011, -0.02329, 0.04412])   # mid360.yaml extrinsic_T (회전 없음)
CHUNK = 15.0     # 초
GAP = 30.0       # 이만큼 떨어진 시간 구간끼리만 비교 (바로 이어진 구간은 원래 잘 맞는다)


def load_scans(bag_dir, every):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from livox_ros_driver2.msg import CustomMsg
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/livox/lidar']))
    out, n = [], 0
    while reader.has_next():
        _, data, _ = reader.read_next()
        n += 1
        if n % every:
            continue
        m = deserialize_message(data, CustomMsg)
        p = np.array([(q.x, q.y, q.z, q.offset_time) for q in m.points], float)
        if len(p):
            p = p[np.linalg.norm(p[:, :3], axis=1) > 0.5]
            out.append((m.timebase * 1e-9 + p[:, 3] * 1e-9, p[:, :3]))
    return out


def to_world(scans, bag):
    ts, pts = [], []
    for t, p in scans:
        P = cs.interp_poses(t, bag['odom_t'], bag['odom_p'], bag['odom_q'])
        ok = ~np.isnan(P[:, 0, 0])
        q = p[ok] + T_IMU_LIDAR
        pts.append(np.einsum('nij,nj->ni', P[ok, :3, :3], q) + P[ok, :3, 3])
        ts.append(t[ok])
    return np.concatenate(ts), np.vstack(pts)


def voxel(points, times, size):
    k = np.floor(points / size).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return points[i], times[i]


def misalignment(times, points, chunk=CHUNK, gap=GAP, voxel_size=0.05):
    """반환: 구간 쌍마다 (i, j, 겹친 점 수, 점-면 거리 중앙값), 전체 중앙값, 전체 90%."""
    t0 = times.min()
    cid = ((times - t0) // chunk).astype(int)
    clouds = {}
    for c in np.unique(cid):
        p, _ = voxel(points[cid == c], times[cid == c], voxel_size)
        if len(p) > 200:
            clouds[c] = (p, cKDTree(p))
    rows, all_d = [], []
    keys = sorted(clouds)
    for a in keys:
        pa, _ = clouds[a]
        for b in keys:
            if (b - a) * chunk < gap:
                continue
            pb, tb = clouds[b]
            d, j = tb.query(pa, k=8, distance_upper_bound=0.3)
            ok = np.isfinite(d).all(1)          # 8개 이웃이 다 0.3 m 안: 같은 면을 다시 찍은 곳
            if ok.sum() < 200:
                continue
            nb = pb[j[ok]]
            c = nb.mean(1)
            cov = np.einsum('nki,nkj->nij', nb - c[:, None], nb - c[:, None])
            w, v = np.linalg.eigh(cov)
            planar = w[:, 0] / np.maximum(w.sum(1), 1e-12) < 0.02     # 면이 분명한 곳만
            normal = v[:, :, 0]
            dist = np.abs(np.einsum('ni,ni->n', pa[ok] - c, normal))[planar]
            if len(dist) < 100:
                continue
            rows.append((a, b, len(dist), float(np.median(dist))))
            all_d.append(dist)
    if not all_d:
        return rows, None, None
    d = np.concatenate(all_d)
    return rows, float(np.median(d)), float(np.percentile(d, 90))


def verdict(med):
    if med is None:
        return '같은 곳을 다시 지나간 구간이 없어 잴 수 없음 (왕복하거나 출발점으로 돌아오기)'
    if med <= 0.03:
        return '좋음: 그대로 3DGS'
    if med <= 0.10:
        return '조금 어긋남: train_gs.py --pose-opt 권장'
    return '많이 어긋남: loop closure 필요'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('--every', type=int, default=3, help='스캔 N 개 중 하나만 (속도)')
    args = ap.parse_args()
    bag = cs.load_bag(args.bag)
    scans = load_scans(args.bag, args.every)
    t, p = to_world(scans, bag)
    print(f'스캔 {len(scans)}개, 점 {len(p):,}, 길이 {t.max() - t.min():.0f}초')
    rows, med, p90 = misalignment(t, p)
    for a, b, n, m in rows:
        print(f'  {a * CHUNK:5.0f}s 대 {b * CHUNK:5.0f}s: 겹친 점 {n:6d}, 어긋남 중앙값 {100 * m:.1f} cm')
    if med is not None:
        print(f'전체 어긋남: 중앙값 {100 * med:.1f} cm, 90% {100 * p90:.1f} cm')
    print('판정:', verdict(med))


if __name__ == '__main__':
    main()

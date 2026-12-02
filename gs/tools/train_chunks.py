#!/usr/bin/env python3
"""넓은 장면(블록 한 바퀴 이상, 사진 수천 장)을 구역으로 나눠 3DGS 를 학습하고 하나로 합친다.

한 번에 학습하면 사진마다 볼 기회가 적고 점 개수도 모자라 전체가 흐릿하게 뭉개진다
(2026-12-02 낮 두 바퀴: 사진 2400장 전체 학습 14 dB, 같은 데이터 200장만 떼면 21 dB).
1. 카메라 위치(수평)를 k-means 로 K 구역으로 나눈다.
2. 구역마다: 그 구역 카메라 + 경계에서 margin 안의 이웃 카메라로 학습 (train_gs.py), 시작 점은 그 범위 + 여유.
3. 합치기: 각 구역 결과에서, 가장 가까운 구역 중심이 자기 구역인 가우시안만 남긴다 (수평 거리 기준 보로노이).

사용 (gs/.venv): python train_chunks.py <데이터셋> -o <출력> [--chunks 8] [--iters 30000] [-- train_gs.py 옵션...]
결과: <출력>/point_cloud.ply (합친 것), <출력>/chunk_<k>/ (구역별)
"""
import argparse
import json
import os
import subprocess
import sys

import numpy as np
from plyfile import PlyData, PlyElement
from scipy.spatial import cKDTree


def kmeans(x, k, iters=50, seed=0):
    rng = np.random.default_rng(seed)
    c = x[rng.choice(len(x), k, replace=False)]
    for _ in range(iters):
        lab = np.argmin(((x[:, None] - c[None]) ** 2).sum(-1), 1)
        c = np.array([x[lab == j].mean(0) if np.any(lab == j) else c[j] for j in range(k)])
    return c, lab


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--chunks', type=int, default=8)
    ap.add_argument('--margin', type=float, default=8.0, help='구역 경계에서 이만큼(m) 안의 이웃 카메라도 같이 학습')
    ap.add_argument('--point-margin', type=float, default=25.0, help='시작 점: 구역 카메라 범위 + 이만큼(m)')
    ap.add_argument('--iters', type=int, default=30000)
    args, extra = ap.parse_known_args()
    extra = [a for a in extra if a != '--']
    T = json.load(open(os.path.join(args.data, 'transforms.json')))
    frames = T['frames']
    cams = np.array([np.array(f['transform_matrix'])[:3, 3] for f in frames])
    centers, lab = kmeans(cams[:, :2], args.chunks)
    ply = PlyData.read(os.path.join(args.data, T.get('ply_file_path', 'points.ply')))['vertex']
    pts = np.stack([ply['x'], ply['y'], ply['z']], 1)
    os.makedirs(args.out, exist_ok=True)
    json.dump({'centers': centers.tolist()}, open(os.path.join(args.out, 'chunks.json'), 'w'))
    core_tree = cKDTree(centers)
    for k in range(args.chunks):
        d = os.path.join(args.out, f'chunk_{k}')
        if os.path.exists(os.path.join(d, 'run', 'point_cloud.ply')):
            print(f'[chunk {k}] 이미 있음, 건너뜀', flush=True)
            continue
        os.makedirs(d, exist_ok=True)
        core = np.nonzero(lab == k)[0]
        near = cKDTree(cams[core, :2]).query(cams[:, :2], distance_upper_bound=args.margin)[0]
        use = np.nonzero(np.isfinite(near))[0]
        sub = []
        for i in use:
            f = dict(frames[i])
            f['file_path'] = os.path.abspath(os.path.join(args.data, f['file_path']))
            sub.append(f)
        lo = cams[use, :2].min(0) - args.point_margin
        hi = cams[use, :2].max(0) + args.point_margin
        m = np.all((pts[:, :2] >= lo) & (pts[:, :2] <= hi), 1)
        PlyData([PlyElement.describe(ply.data[m], 'vertex')]).write(os.path.join(d, 'points.ply'))
        T2 = dict(T)
        T2['frames'], T2['ply_file_path'] = sub, 'points.ply'
        json.dump(T2, open(os.path.join(d, 'transforms.json'), 'w'))
        print(f'[chunk {k}] 사진 {len(sub)}장 (자기 구역 {len(core)}), 시작 점 {m.sum()}개', flush=True)
        cmd = [sys.executable, '-u', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'train_gs.py'),
               d, '-o', os.path.join(d, 'run'), '--iters', str(args.iters)] + extra
        r = subprocess.run(cmd, capture_output=True, text=True)
        open(os.path.join(d, 'train.log'), 'w').write(r.stdout + r.stderr)
        last = [l for l in r.stdout.splitlines() if l.startswith('완료')]
        print(f'[chunk {k}] {last[-1] if last else "실패: " + r.stderr[-300:]}', flush=True)

    # 합치기: 자기 구역(수평 보로노이) 안의 가우시안만
    parts, total = [], 0
    for k in range(args.chunks):
        p = os.path.join(args.out, f'chunk_{k}', 'run', 'point_cloud.ply')
        if not os.path.exists(p):
            continue
        v = PlyData.read(p)['vertex'].data
        xy = np.stack([v['x'], v['y']], 1)
        own = core_tree.query(xy)[1] == k
        parts.append(v[own])
        total += len(v)
    merged = np.concatenate(parts)
    PlyData([PlyElement.describe(merged, 'vertex')]).write(os.path.join(args.out, 'point_cloud.ply'))
    psnr = []
    for k in range(args.chunks):
        lj = os.path.join(args.out, f'chunk_{k}', 'run', 'log.json')
        if os.path.exists(lj):
            L = json.load(open(lj))
            psnr.append((k, L.get('test_psnr'), L.get('test_psnr_color_corrected')))
    print(f'합침: 구역 {len(parts)}개, 가우시안 {total:,} 중 {len(merged):,} 남김 -> {args.out}/point_cloud.ply')
    for k, a, b in psnr:
        print(f'  구역 {k}: 검증 PSNR {a} dB (밝기 맞춘 뒤 {b})')


if __name__ == '__main__':
    main()

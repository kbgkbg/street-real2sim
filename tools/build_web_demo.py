#!/usr/bin/env python3
"""웹 데모(docs/demo, GitHub Pages)용 데이터: 라이다 맵 점구름 + 로봇이 다닐 바닥 높이 · 장애물 격자.

- points.bin: int16 x,y,z (cm, 맵 중심 기준, z 위) 점마다 6 바이트. 복셀로 줄임.
- grid.bin:   int16 바닥 높이(cm, 없으면 -32768) + uint8 장애물(1) 칸마다. 행 우선(y, x).
- meta.json:  중심, 격자 원점 · 크기, 시작 자세 (궤적 첫 자세).

바닥 = 칸 안 점 높이의 하위 5%. 장애물 = 바닥 위 0.25 ~ 1.6 m 에 점이 몇 개 이상 (차, 벽, 기둥). 그 위(나무, 처마)는 지나감.
사용 (gs/.venv): python build_web_demo.py <맵.pcd> <궤적 traj_imu.txt> -o docs/demo
"""
import argparse
import json
import os

import numpy as np
import open3d as o3d
from scipy import ndimage


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('pcd')
    ap.add_argument('traj')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--voxel', type=float, default=0.12)
    ap.add_argument('--cell', type=float, default=0.2)
    ap.add_argument('--ghost-out', default=None, help='도로 위 "안 보이는 장애물" 칸을 npz 로 (Isaac 충돌 메시에서도 지우려고)')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    pc = o3d.io.read_point_cloud(args.pcd)
    full = np.asarray(pc.voxel_down_sample(0.05).points)
    T = np.loadtxt(args.traj)
    # 궤적에서 너무 먼 점(멀리 보이는 건물 끝, 하늘 잡음)은 뺀다
    from scipy.spatial import cKDTree
    d, _ = cKDTree(T[::10, 1:3]).query(full[:, :2])
    full = full[d < 35]
    # 들고 걸은 사람 몸(다리 · 팔)이 궤적을 따라 찍혀 장애물이 된다 -> 궤적 0.9 m 안, 바닥보다 위 점은 뺀다
    tr = T[:, 1:4]
    dh, ix = cKDTree(tr[:, :2]).query(full[:, :2])
    body = (dh < 0.9) & (full[:, 2] > tr[ix, 2] - 1.15)
    full = full[~body]
    print(f'몸 점 {body.sum():,} 개 뺌')
    center = np.round(np.median(T[:, 1:4], 0), 2)

    pts = np.asarray(o3d.geometry.PointCloud(o3d.utility.Vector3dVector(full)).voxel_down_sample(args.voxel).points)
    q = np.round((pts - center) * 100).astype(np.int16)
    q.tofile(os.path.join(args.out, 'points.bin'))

    # 격자
    c = args.cell
    lo = full[:, :2].min(0)
    ij = np.floor((full[:, :2] - lo) / c).astype(int)
    W, H = ij.max(0) + 1
    key = ij[:, 1] * W + ij[:, 0]
    o = np.lexsort((full[:, 2], key))
    key_s, z_s = key[o], full[o, 2]
    starts = np.r_[0, np.nonzero(np.diff(key_s))[0] + 1]
    counts = np.diff(np.r_[starts, len(key_s)])
    ground = np.full(W * H, np.nan)
    ground[key_s[starts]] = z_s[starts + (counts * 0.05).astype(int)]
    ground = ground.reshape(H, W)
    # 바닥 높이는 이웃 칸 중앙값으로 다듬음 (벽 칸에 벽 밑동 높이가 잡히는 것 줄이기)
    g2 = ndimage.generic_filter(np.nan_to_num(ground, nan=1e4), lambda v: np.median(v[v < 1e3]) if np.any(v < 1e3) else np.nan,
                                size=5, mode='nearest')
    ground = np.where(np.isfinite(ground), np.minimum(ground, g2 + 0.15), np.nan)
    rel = full[:, 2] - ground.reshape(-1)[key]
    obs_pts = (rel > 0.25) & (rel < 1.6)
    obs = np.bincount(key[obs_pts], minlength=W * H).reshape(H, W) >= 3
    # 칸마다 가장 높이 솟은 점 (바닥 기준, 3 m 까지). 도로 위에서 낮게 튀어나온 것(턱, 바닥 잡음)을 깎는 데 씀
    hmax = np.full(W * H, -1.0)
    up = np.isfinite(rel) & (rel < 3.0)
    np.maximum.at(hmax, key[up], rel[up])
    hmax = hmax.reshape(H, W)
    # 도로 = 걸은 길 5 m 안
    pj0 = np.floor((T[:, 1:3] - lo) / c).astype(int)
    pth = np.zeros((H, W), bool)
    okp = (pj0[:, 0] >= 0) & (pj0[:, 1] >= 0) & (pj0[:, 0] < W) & (pj0[:, 1] < H)
    pth[pj0[okp, 1], pj0[okp, 0]] = True
    road = ndimage.distance_transform_edt(~pth) * c < 5.0
    low = road & obs & (hmax < 1.0)
    print(f'도로 위 낮은 장애물 깎음 {low.sum():,} 칸 (1.0 m 넘게 솟은 차 · 기둥 · 벽만 남김)')
    obs &= ~low
    # 3DGS 도 장애물에 넣는다: 라이다가 못 본 것(정면 사각에만 있던 차 등)을 사진으로 만든 가우시안이 메운다
    import glob
    sp = sorted(glob.glob(os.path.join(args.out, 'part_*.splat')))
    if sp:
        rec = np.concatenate([np.fromfile(f, dtype=[('p', '<f4', 3), ('s', '<f4', 3), ('c', 'u1', 4), ('r', 'u1', 4)]) for f in sp])
        gp = rec['p'].astype(np.float64) + center
        solid = (rec['c'][:, 3] >= 150) & (rec['s'].max(1) < 0.3)
        gp = gp[solid]
        dg, _ = cKDTree(T[::5, 1:3]).query(gp[:, :2])
        gp = gp[dg > 0.6]                                   # 걸은 길 바로 위는 비워 둠
        gij = np.floor((gp[:, :2] - lo) / c).astype(int)
        inb = (gij[:, 0] >= 0) & (gij[:, 1] >= 0) & (gij[:, 0] < W) & (gij[:, 1] < H)
        gp, gij = gp[inb], gij[inb]
        gkey = gij[:, 1] * W + gij[:, 0]
        grel = gp[:, 2] - ground.reshape(-1)[gkey]
        gobs = np.bincount(gkey[(grel > 0.4) & (grel < 1.5)], minlength=W * H).reshape(H, W) >= 15
        gobs = ndimage.binary_opening(gobs)                  # 바닥에 뜬 가우시안 점 몇 개(floater)는 빼고 덩어리만
        # 도로 위에서는 차만 한 덩어리(0.2 m 칸 20개 이상)만 남김 (바닥에 뜬 가우시안 얼룩 제외)
        glab, _ = ndimage.label(gobs)
        gsize = np.bincount(glab.ravel()); gsize[0] = 0
        gobs &= ~(road & (gsize[glab] < 20))
        print(f'3DGS 장애물 칸 {gobs.sum():,} (그중 라이다에 없던 칸 {(gobs & ~obs).sum():,})')
        # 도로 위에서 3DGS 에 아무것도 안 보이는 장애물은 지운다 ('허공에 박힘'): 라이다 맵에만 남은 유령
        # (첫 바퀴엔 있다 떠난 차, 지나간 차 · 사람, 메시 잡음). 로봇 높이(0.3~1.6 m)에 불투명 가우시안이 3x3 칸 안에 3개 이상이면 '보임'
        sup_sel = (rec['c'][:, 3] >= 100)
        sp_ = rec['p'][sup_sel].astype(np.float64) + center
        sij = np.floor((sp_[:, :2] - lo) / c).astype(int)
        sin_ = (sij[:, 0] >= 0) & (sij[:, 1] >= 0) & (sij[:, 0] < W) & (sij[:, 1] < H)
        sp_, sij = sp_[sin_], sij[sin_]
        srel = sp_[:, 2] - ground[sij[:, 1], sij[:, 0]]
        band = (srel > 0.3) & (srel < 1.6)
        seen = np.zeros((H, W)); np.add.at(seen, (sij[band, 1], sij[band, 0]), 1)
        seen = ndimage.maximum_filter(seen, 3) >= 3
        ghost = road & obs & ~seen
        print(f'도로 위 안 보이는 장애물(유령) {ghost.sum():,} 칸 지움')
        obs &= ~ghost
        if args.ghost_out:
            np.savez(args.ghost_out, ghost=ghost, ground=ground, lo=lo, cell=c)
        obs |= gobs
    obs = ndimage.binary_closing(obs, iterations=1)
    # 작은 장애물 조각(0.2 m 칸 3개 미만)은 잡음으로 보고 뺀다
    lab, nlab = ndimage.label(obs)
    size = np.bincount(lab.ravel())
    obs &= size[lab] >= 3
    # 사람이 실제로 걸어간 곳(궤적 0.45 m 안)은 비어 있는 게 확실하다
    pj = np.floor((T[:, 1:3] - lo) / c).astype(int)
    walked = np.zeros((H, W), bool)
    ok = (pj[:, 0] >= 0) & (pj[:, 1] >= 0) & (pj[:, 0] < W) & (pj[:, 1] < H)
    walked[pj[ok, 1], pj[ok, 0]] = True
    walked = ndimage.binary_dilation(walked, iterations=int(round(0.45 / c)))
    obs &= ~walked
    # 바닥 구멍(점이 없는 칸)은 1 m 안 이웃 바닥으로 채움
    known = np.isfinite(ground)
    dist, (ii, jj) = ndimage.distance_transform_edt(~known, return_indices=True)
    fill = ground[ii, jj]
    ground = np.where(known, ground, np.where(dist * c <= 1.0, fill, np.nan))
    # 바닥 높이 스무딩: 5x5 (1 m) 중앙값 -> 3x3 평균. 칸마다 튀는 높이 때문에 로봇이 덜컹이거나 '턱'으로 막히지 않게
    known = np.isfinite(ground)
    gm = ndimage.generic_filter(np.where(known, ground, np.nan), np.nanmedian, size=5, mode='nearest')
    gm = np.where(known, gm, np.nan)
    num = ndimage.uniform_filter(np.nan_to_num(gm), 3); den = ndimage.uniform_filter(np.isfinite(gm).astype(float), 3)
    ground = np.where(known, num / np.maximum(den, 1e-6), np.nan)
    gcm = np.where(np.isfinite(ground), np.round((ground - center[2]) * 100), -32768).astype(np.int16)
    with open(os.path.join(args.out, 'grid.bin'), 'wb') as f:
        f.write(gcm.tobytes())
        f.write(obs.astype(np.uint8).tobytes())

    # 시작 자리: 머리 위가 트인 곳 (필로티 주차장 같은 지붕 밑이 아닌 곳)
    ptree = cKDTree(full[:, :2])
    p0 = T[min(50, len(T) - 1)]
    def disk_free(x, y, r=0.5):
        i0, j0 = int((x - lo[0]) / c), int((y - lo[1]) / c)
        n = int(np.ceil(r / c))
        return 0 <= i0 - n and i0 + n < W and 0 <= j0 - n and j0 + n < H and not obs[j0 - n:j0 + n + 1, i0 - n:i0 + n + 1].any()
    blocked = sum(not disk_free(*T[k, 1:3], r=0.35) for k in range(0, len(T), 20))
    print(f'궤적 위 로봇이 막히는 곳 {blocked} / {len(range(0, len(T), 20))}')
    for k in range(300, len(T), 10):                    # 처음 흔들기 구간은 건너뜀
        idx = ptree.query_ball_point(T[k, 1:3], 2.0)
        if np.sum(full[idx, 2] > T[k, 3] + 1.0) < 5 and disk_free(*T[k, 1:3], r=0.8):
            p0 = T[k]
            break
    from scipy.spatial.transform import Rotation as R
    fwd = R.from_quat(p0[4:8]).apply([0, 0, 1])          # 라이다 z = 앞 (옆으로 눕힌 장착)
    meta = {
        'center': center.tolist(),
        'points': int(len(q)),
        'voxel': args.voxel,
        'grid': {'origin': (lo - center[:2]).tolist(), 'cell': c, 'w': int(W), 'h': int(H)},
        'start': {'x': float(p0[1] - center[0]), 'y': float(p0[2] - center[1]), 'yaw': float(np.arctan2(fwd[1], fwd[0]))},
        'path': np.round(T[::20, 1:3] - center[:2], 2).tolist(),
        'source': 'GLIM 맵 (2026-12-02 낮, 골목 두 바퀴)',
        'version': __import__('time').strftime('%Y%m%d%H%M%S'),   # 브라우저 캐시 무효화용 (grid.bin?v=...)
    }
    old = os.path.join(args.out, 'meta.json')
    if os.path.exists(old) and 'splats' in json.load(open(old)):
        meta['splats'] = json.load(open(old))['splats']       # export_web_splat.py 가 넣은 3DGS 목록은 유지
    json.dump(meta, open(old, 'w'))
    print(f'점 {len(q):,} ({len(q) * 6 / 1e6:.1f} MB), 격자 {W}x{H}, 장애물 칸 {obs.sum():,}, 바닥 칸 {np.isfinite(ground).sum():,}')


if __name__ == '__main__':
    main()

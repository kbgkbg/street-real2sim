#!/usr/bin/env python3
"""합성 장면으로 3DGS 데이터셋을 만든다 (실제 데이터 없이 export/학습 경로 시험용).

무늬가 있는 방(바닥, 벽, 상자)을 점으로 만들고, 방 안을 도는 카메라로 z-버퍼 렌더링한다.
FAST-LIO 맵 대신 PCD 를 써 두고 export_dataset 의 함수(읽기, 복셀, 색 입히기, ply 쓰기)로 시작 점구름을 만든다.
"""
import argparse
import json
import os

import numpy as np
from PIL import Image

from export_dataset import colorize, read_pcd_xyz, voxel_down, write_ply


def room_points(rng, n=2_500_000):
    """6 x 5 x 2.6 m 방 + 상자 두 개. 위치에 따라 색이 다른 무늬."""
    pts, cols = [], []

    def plane(origin, u, v, count, base):
        a, b = rng.random(count), rng.random(count)
        p = origin + a[:, None] * u + b[:, None] * v
        checker = ((np.floor(a * np.linalg.norm(u) * 2) + np.floor(b * np.linalg.norm(v) * 2)) % 2)[:, None]
        stripes = (0.5 + 0.5 * np.sin(p[:, :1] * 7 + p[:, 1:2] * 5 + p[:, 2:3] * 3))
        c = np.clip(base * (0.55 + 0.35 * checker) + 0.25 * stripes * np.array([1, 0.6, 0.3]), 0, 1)
        pts.append(p)
        cols.append(c)

    W, D, H = 6.0, 5.0, 2.6
    o = np.array([-W / 2, -D / 2, 0])
    k = n // 8
    plane(o, [W, 0, 0], [0, D, 0], k * 2, np.array([0.6, 0.5, 0.4]))                 # 바닥
    plane(o + [0, 0, H], [W, 0, 0], [0, D, 0], k, np.array([0.9, 0.9, 0.85]))       # 천장
    plane(o, [W, 0, 0], [0, 0, H], k, np.array([0.3, 0.5, 0.8]))                     # 벽 4개
    plane(o + [0, D, 0], [W, 0, 0], [0, 0, H], k, np.array([0.8, 0.4, 0.3]))
    plane(o, [0, D, 0], [0, 0, H], k, np.array([0.4, 0.8, 0.4]))
    plane(o + [W, 0, 0], [0, D, 0], [0, 0, H], k, np.array([0.8, 0.8, 0.3]))
    for c, s, col in (([1.2, 0.8, 0], [0.8, 0.6, 0.9], [0.9, 0.2, 0.6]), ([-1.5, -1.0, 0], [0.6, 1.0, 0.6], [0.2, 0.7, 0.9])):
        c, s = np.array(c), np.array(s)
        m = k // 6
        for axis in range(3):
            for side in (0, 1):
                u, v = [np.eye(3)[i] * s[i] for i in range(3) if i != axis]
                origin = c - s / 2 * np.array([1, 1, 0]) + np.eye(3)[axis] * s[axis] * side
                plane(origin, u, v, m, np.array(col))
    return np.concatenate(pts), np.concatenate(cols)


def look_at(eye, target):
    """OpenGL c2w (카메라는 -z 를 봄, y 위)."""
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2], T[:3, 3] = r, u, -f, eye
    return T


def render(xyz, rgb, c2w, fx, fy, cx, cy, w, h):
    w2c = np.linalg.inv(c2w)
    pc = xyz @ w2c[:3, :3].T + w2c[:3, 3]
    z = -pc[:, 2]
    ok = z > 0.05
    u = (fx * pc[ok, 0] / z[ok] + cx).round().astype(int)
    v = (-fy * pc[ok, 1] / z[ok] + cy).round().astype(int)
    zz, cc = z[ok], rgb[ok]
    img = np.zeros((h, w, 3))
    depth = np.full((h, w), np.inf)
    for du in (0, 1):                     # 2x2 로 찍어서 구멍을 줄인다
        for dv in (0, 1):
            uu, vv = u + du, v + dv
            m = (uu >= 0) & (uu < w) & (vv >= 0) & (vv < h)
            order = np.argsort(-zz[m])    # 먼 것부터 써서 가까운 것이 남게
            iu, iv = uu[m][order], vv[m][order]
            img[iv, iu] = cc[m][order]
            depth[iv, iu] = np.minimum(depth[iv, iu], zz[m][order])
    return (img * 255).astype(np.uint8)


def write_pcd(path, xyz):
    n = len(xyz)
    data = np.zeros((n, 8), np.float32)
    data[:, :3] = xyz
    with open(path, 'wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z normal_x normal_y normal_z intensity curvature\n'
                 f'SIZE 4 4 4 4 4 4 4 4\nTYPE F F F F F F F F\nCOUNT 1 1 1 1 1 1 1 1\nWIDTH {n}\nHEIGHT 1\n'
                 f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode())
        f.write(data.tobytes())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--frames', type=int, default=120)
    args = ap.parse_args()
    rng = np.random.default_rng(0)
    xyz, rgb = room_points(rng)
    os.makedirs(os.path.join(args.out, 'images'), exist_ok=True)
    w, h = 480, 360
    fx = fy = 380.0
    cx, cy = w / 2 - 0.5, h / 2 - 0.5
    frames, imgs = [], []
    for i in range(args.frames):
        a = 2 * np.pi * i / args.frames
        eye = np.array([1.6 * np.cos(a), 1.3 * np.sin(a), 1.3 + 0.3 * np.sin(3 * a)])
        target = np.array([2.5 * np.cos(a + 1.2), 2.0 * np.sin(a + 1.2), 0.9 + 0.4 * np.cos(2 * a)])
        c2w = look_at(eye, target)
        img = render(xyz, rgb, c2w, fx, fy, cx, cy, w, h)
        name = f'{i:06d}.jpg'
        Image.fromarray(img).save(os.path.join(args.out, 'images', name), quality=95)
        frames.append({'file_path': f'images/{name}', 'transform_matrix': c2w.tolist(),
                       'fl_x': fx, 'fl_y': fy, 'cx': cx, 'cy': cy, 'w': w, 'h': h})
        imgs.append(img)
    # FAST-LIO 맵 흉내: 색 없는 성긴 점구름 + 약간의 잡음 -> export 경로로 시작 점구름 생성
    pcd = os.path.join(args.out, 'fake_map.pcd')
    sparse = xyz[rng.choice(len(xyz), 300_000, replace=False)] + rng.normal(0, 0.01, (300_000, 3))
    write_pcd(pcd, sparse)
    init = voxel_down(read_pcd_xyz(pcd), 0.05, 200_000)
    write_ply(os.path.join(args.out, 'points.ply'), init, colorize(init, frames[::4], imgs[::4]))
    with open(os.path.join(args.out, 'transforms.json'), 'w') as f:
        json.dump({'camera_model': 'PINHOLE', 'ply_file_path': 'points.ply', 'frames': frames}, f, indent=1)
    print(f'{len(frames)}장, 시작 점 {len(init)}개 -> {args.out}')


if __name__ == '__main__':
    main()

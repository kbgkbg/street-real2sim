"""Isaac Sim 충돌 메시(라이다로 만든 collision.ply)의 빈 곳 찾기.

웹 데모 충돌 격자(docs/demo/grid.bin, 라이다 + 3DGS 로 판단한 장애물)와 비교해서, 장애물인데 메시에 로봇 높이(바닥 위 0.3~1.5 m)
면이 없는 칸을 고른다. 라이다 맵을 줄여서 만든 메시라 얇은 벽 · 기둥이 빠지고, 라이다가 못 본 차는 아예 없다.
결과 gs_fill.npz -> isaac_fill_collision.py 가 그 칸에 안 보이는 충돌 상자를 세운다.

사용 (gs/.venv): python collision_gaps.py <collision.ply> <docs/demo> <출력 gs_fill.npz>
"""
import json
import os
import sys

import numpy as np
import open3d as o3d
from scipy import ndimage

ply, demo, out = sys.argv[1:4]
m = json.load(open(os.path.join(demo, 'meta.json')))
W, H, c = m['grid']['w'], m['grid']['h'], m['grid']['cell']
cen = np.array(m['center'])
lo = np.array(m['grid']['origin']) + cen[:2]                      # 맵(절대) 좌표
b = open(os.path.join(demo, 'grid.bin'), 'rb').read()
g = np.frombuffer(b[:W * H * 2], np.int16).reshape(H, W).astype(float)
ob = np.frombuffer(b[W * H * 2:], np.uint8).reshape(H, W) > 0
ground = np.where(g > -32768, g / 100 + cen[2], np.nan)

P = np.asarray(o3d.io.read_triangle_mesh(ply).sample_points_uniformly(4_000_000).points)
ij = np.floor((P[:, :2] - lo) / c).astype(int)
ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < W) & (ij[:, 1] < H)
P, ij = P[ok], ij[ok]
rel = P[:, 2] - ground[ij[:, 1], ij[:, 0]]
band = np.isfinite(rel) & (rel > 0.3) & (rel < 1.5)
cov = np.zeros((H, W), bool)
cov[ij[band, 1], ij[band, 0]] = True
cov = ndimage.binary_dilation(cov)                                # 바로 옆 칸에 메시가 있으면 덮인 것으로
mask = ob & ~cov
lab, _ = ndimage.label(mask)
size = np.bincount(lab.ravel()); size[0] = 0
mask &= size[lab] >= 2                                            # 외톨이 칸 하나는 뺌
np.savez(out, mask=mask, top=np.full((H, W), np.nan), ground=ground, lo=lo, cell=c)
print(f'장애물 칸 {ob.sum():,} 중 메시에 없는 칸 {mask.sum():,} -> {out}')

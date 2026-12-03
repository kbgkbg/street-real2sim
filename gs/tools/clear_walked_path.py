"""라이다 충돌 메시에서 '들고 걸은 사람'을 지운다.

라이다를 들고 걸으면 내 몸(다리 · 팔)이 걸은 길을 따라 찍혀서, 그 점으로 만든 충돌 메시에 걸은 길 위로 벽 같은 면이 생긴다.
Isaac Sim 에서 로봇이 걸은 길 한가운데서 막혔다. 사람이 실제로 걸어간 곳은 비어 있는 게 확실하니,
궤적에서 수평 0.5 m 안이고 바닥(라이다 높이 - 1.2 m)보다 위인 삼각형을 지운다. 바닥 면은 남는다.

또 웹 데모 격자가 찾은 '도로 위 안 보이는 장애물'(build_web_demo.py --ghost-out) 칸의 로봇 높이(0.2~2 m) 삼각형도 지운다.

사용 (gs/.venv): python clear_walked_path.py <collision.ply> <traj_imu.txt> <출력 폴더> [ghost.npz]
결과: <출력 폴더>/collision.ply, collision.usda (export_isaac.py 와 같은 형식, 안 보이게 + 충돌)
"""
import os
import sys

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_isaac import write_usd  # noqa: E402

ply, traj, out = sys.argv[1:4]
mesh = o3d.io.read_triangle_mesh(ply)
V, F = np.asarray(mesh.vertices), np.asarray(mesh.triangles)
T = np.loadtxt(traj)[:, 1:4]
cent = V[F].mean(1)
d, ix = cKDTree(T[:, :2]).query(cent[:, :2])
body = (d < 0.5) & (cent[:, 2] > T[ix, 2] - 1.2)
if len(sys.argv) > 4:
    gz = np.load(sys.argv[4]); gh, gr, glo, gc = gz['ghost'], gz['ground'], gz['lo'], float(gz['cell'])
    ij = np.floor((cent[:, :2] - glo) / gc).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 1] >= 0) & (ij[:, 0] < gh.shape[1]) & (ij[:, 1] < gh.shape[0])
    g_ = np.zeros(len(cent), bool); rel = np.full(len(cent), np.nan)
    g_[ok] = gh[ij[ok, 1], ij[ok, 0]]; rel[ok] = cent[ok, 2] - gr[ij[ok, 1], ij[ok, 0]]
    ghost_tri = g_ & (rel > 0.2) & (rel < 2.0)
    print(f'도로 위 유령 삼각형 {ghost_tri.sum():,} 개')
    body |= ghost_tri
mesh.remove_triangles_by_mask(body)
mesh.remove_unreferenced_vertices()
os.makedirs(out, exist_ok=True)
o3d.io.write_triangle_mesh(os.path.join(out, 'collision.ply'), mesh)
write_usd(os.path.join(out, 'collision.usda'), mesh)
print(f'삼각형 {len(F):,} 중 걸은 길 위 {body.sum():,} 개 지움 -> {out}')

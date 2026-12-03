"""Isaac Sim 충돌 메시를 GLIM 전체 맵에서 촘촘하게 다시 만든다 (export_isaac.py 의 개선판).

디지털 트윈 검증(lidar_twin_check.py)에서, 줄인 맵(50만 점) · 30만 삼각형으로 만든 메시는 로봇 높이(0.3~2 m) 면이 많이 비어
빈 곳을 0.2 m 상자로 메웠고, 그 상자 때문에 가상 라이다 거리 오차가 컸다 (상자에 맞은 레이 중앙값 76 cm). 그래서:
- 전체 맵(930만 점)에서, 들고 걸은 사람 몸(궤적 0.9 m 안, 바닥 위)을 먼저 지우고
- 법선을 '그 점을 본 라이다 위치'(가장 가까운 궤적 점) 쪽으로 맞춘다 (예전엔 50 m 하늘 쪽이라 벽 법선이 엉망)
- Poisson depth 11 (약 6 cm 칸), 실제 점에서 12 cm 넘게 떨어진 면은 지우고, 150만 삼각형까지만 줄인다.

사용 (gs/.venv): python build_collision_mesh.py <GLIM 맵.pcd> <traj_imu.txt> <출력 isaac 폴더>
결과: collision.ply, collision.usda (안 보이게 + 충돌, export_isaac.py 와 같은 형식)
"""
import os
import sys
import time

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_isaac import write_usd  # noqa: E402

pcd, traj, out = sys.argv[1:4]
t0 = time.time()
P = np.asarray(o3d.io.read_point_cloud(pcd).voxel_down_sample(0.04).points)
T = np.loadtxt(traj)[:, 1:4]
tt = cKDTree(T[:, :2])
d, ix = tt.query(P[:, :2])
P = P[~((d < 0.9) & (P[:, 2] > T[ix, 2] - 1.15)) & (d < 35)]          # 사람 몸 · 궤적에서 35 m 넘게 먼 점 제거
pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P))
pc, _ = pc.remove_statistical_outlier(20, 2.0)
P = np.asarray(pc.points)
pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.15, max_nn=30))
N = np.asarray(pc.normals)
_, ix = cKDTree(T[::5]).query(P)                                   # 그 점을 본 라이다(가장 가까운 궤적 점) 쪽으로
view = T[::5][ix] - P
N[np.einsum('ij,ij->i', N, view) < 0] *= -1
pc.normals = o3d.utility.Vector3dVector(N)
print(f'점 {len(P):,}, 법선 {time.time() - t0:.0f}s', flush=True)
mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=11)
V = np.asarray(mesh.vertices)
dist, _ = cKDTree(P).query(V)
mesh.remove_vertices_by_mask(dist > 0.12)
mesh.remove_degenerate_triangles()
mesh.remove_unreferenced_vertices()
n0 = len(mesh.triangles)
if n0 > 1_500_000:
    mesh = mesh.simplify_quadric_decimation(1_500_000)
mesh.compute_vertex_normals()
os.makedirs(out, exist_ok=True)
o3d.io.write_triangle_mesh(os.path.join(out, 'collision.ply'), mesh)
write_usd(os.path.join(out, 'collision.usda'), mesh)
print(f'삼각형 {n0:,} -> {len(mesh.triangles):,}, {time.time() - t0:.0f}s -> {out}')

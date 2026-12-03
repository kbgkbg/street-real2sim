"""라이다 충돌 메시의 빈 곳(얇은 벽 · 기둥, 라이다가 못 보고 3DGS 에만 있는 차 등)에 안 보이는 충돌 상자를 세우고,
바닥이 빈 곳(들고 걸은 사람 발밑)을 위해 스무딩한 바닥 높이장을 깐다.

입력 gs_fill.npz 는 gs/tools/collision_gaps.py 가 만든다 (웹 데모 충돌 격자의 장애물 중 메시에 없는 칸):
  mask  장애물인데 라이다 메시에 로봇 높이 면이 없는 0.2 m 칸
  top   칸 높이 (없으면 1.5 m), ground 바닥 높이, lo 격자 원점, cell 칸 크기
칸마다 바닥에서 top(최대 2.5 m)까지 상자를 세워 한 메시(/World/GaussianCollision)로, 안 보이게 + 충돌만.

사용 (Isaac Sim python): ~/env_isaacsim/bin/python isaac_fill_collision.py <isaac 폴더>
결과: <isaac 폴더>/collision_3dgs.usda (isaac_scene.py 가 있으면 같이 합친다)
"""
import os
import sys

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, Vt

iso = sys.argv[1]
d = np.load(os.path.join(iso, 'gs_fill.npz'))
mask, top, ground, lo, c = d['mask'], d['top'], d['ground'], d['lo'], float(d['cell'])
js, is_ = np.nonzero(mask & np.isfinite(ground))
V, F = [], []
for j, i in zip(js, is_):
    z0 = ground[j, i]
    h = top[j, i] if np.isfinite(top[j, i]) else 1.5
    z1 = z0 + float(np.clip(h, 0.5, 2.5))
    x0, y0 = lo[0] + i * c, lo[1] + j * c
    x1, y1 = x0 + c, y0 + c
    b = len(V)
    V += [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0), (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)]
    for q in ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)):
        F += [b + q[0], b + q[1], b + q[2], b + q[0], b + q[2], b + q[3]]
# 바닥: 라이다 메시는 들고 걸은 사람 발밑(라이다가 바닥을 거의 못 보는 곳)에 바닥 면이 없어 로봇이 '구멍'으로 막혔다.
# 웹 데모와 같은 스무딩한 바닥 높이 격자(0.2 m)를 칸 중심끼리 이은 높이장(heightfield) 메시로 깐다.
gv = np.isfinite(ground)
Hh, Ww = ground.shape
idx = -np.ones((Hh, Ww), np.int64)
jj, ii = np.nonzero(gv)
idx[jj, ii] = np.arange(len(jj)) + len(V)
V += list(zip((lo[0] + (ii + 0.5) * c).tolist(), (lo[1] + (jj + 0.5) * c).tolist(), ground[jj, ii].tolist()))
a00, a10, a01, a11 = idx[:-1, :-1], idx[:-1, 1:], idx[1:, :-1], idx[1:, 1:]
ok = (a00 >= 0) & (a10 >= 0) & (a01 >= 0) & (a11 >= 0)
tri = np.concatenate([np.stack([a00[ok], a10[ok], a11[ok]], 1), np.stack([a00[ok], a11[ok], a01[ok]], 1)])
F += tri.ravel().tolist()
print(f'바닥 칸 {gv.sum():,} -> 삼각형 {len(tri):,}')
out = os.path.join(iso, 'collision_3dgs.usda')
st = Usd.Stage.CreateNew(out)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(UsdGeom.Xform.Define(st, '/World').GetPrim())
m = UsdGeom.Mesh.Define(st, '/World/GaussianCollision')   # 빈 곳 상자 + 바닥
v = np.array(V, np.float32)
m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * (len(F) // 3)))
m.CreateFaceVertexIndicesAttr(Vt.IntArray(F))
m.CreateExtentAttr([Gf.Vec3f(*v.min(0).tolist()), Gf.Vec3f(*v.max(0).tolist())])
m.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
UsdPhysics.CollisionAPI.Apply(m.GetPrim())
UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)
m.GetPrim().SetCustomDataByKey('source', 'livox_ws/gs/tools/isaac_fill_collision.py (3DGS 로 메운 충돌)')
st.GetRootLayer().Save()
print(f'칸 {len(js):,} -> 상자 {len(js):,}, 삼각형 {len(F) // 3:,} -> {out}')

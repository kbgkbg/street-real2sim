"""라이다 충돌 메시의 빈 곳(얇은 벽 · 기둥, 라이다가 못 보고 3DGS 에만 있는 차 등)에 안 보이는 충돌 상자를 세운다.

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
out = os.path.join(iso, 'collision_3dgs.usda')
st = Usd.Stage.CreateNew(out)
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
st.SetDefaultPrim(UsdGeom.Xform.Define(st, '/World').GetPrim())
m = UsdGeom.Mesh.Define(st, '/World/GaussianCollision')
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

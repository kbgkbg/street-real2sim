"""Blender 에서 손으로 지운 충돌 메시를 Isaac Sim 장면과 웹 데모에 반영한다.

자동 처리(remove_dynamic.py, 3DGS 로 거르기)가 못 지운 유령(떠난 차 등)은 collision.ply 를 Blender 로 열어
면을 직접 지웠다 (Import Stanford PLY -> 편집 모드에서 면 선택 -> X Faces -> Export PLY).
이 스크립트는
- 지우기 전 메시(collision.usda)와 Blender 가 내보낸 PLY 를 비교해 지운 삼각형을 찾고 (삼각형 중심 비교)
- 원래 파일을 manual_backup/ 에 두고 collision.usda / collision.ply 를 새 메시로 바꾸고
- 지운 곳(로봇 높이 0.2~2 m)의 웹 데모 충돌 격자 칸과 메운 상자 칸(gs_fill.npz)도 비운다.
지운 삼각형 중심은 manual_erase.npy 에 남긴다.
그 다음 isaac_fill_collision.py(상자가 바뀌었으면) -> isaac_scene.py 로 장면을 다시 합친다.

사용 (gs/.venv): python apply_manual_erase.py <isaac 폴더> <Blender 가 내보낸 ply> [웹 데모 폴더 docs/demo]
"""
import json
import os
import shutil
import sys
import time

import numpy as np
import open3d as o3d
from pxr import Usd, UsdGeom
from scipy import ndimage
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from export_isaac import write_usd  # noqa: E402

iso, edited = sys.argv[1], sys.argv[2]
demo = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(__file__), '..', '..', 'docs', 'demo')

st = Usd.Stage.Open(os.path.join(iso, 'collision.usda'))
m = UsdGeom.Mesh(st.GetPrimAtPath('/World/LidarCollision'))
P0 = np.asarray(m.GetPointsAttr().Get(), np.float64)
F0 = np.asarray(m.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
c0 = P0[F0].mean(1)
del m, st                                                # 같은 파일을 다시 써야 해서 열린 레이어를 놓음
new = o3d.io.read_triangle_mesh(edited)
# Blender 의 기본 큐브(원점의 2 m 상자)가 같이 내보내지면 원점에 벽이 생긴다 (실제로 겪음): 꼭짓점이 모두 ±1 인 삼각형은 뺀다
cube = np.all(np.isclose(np.abs(np.asarray(new.vertices)), 1.0, atol=1e-5), axis=1)
ct = cube[np.asarray(new.triangles)].all(1)
if ct.any():
    print(f'Blender 기본 큐브 삼각형 {int(ct.sum())} 개 뺌 (내보낼 때 Selected Only 를 켜면 안 생김)')
    new.remove_triangles_by_mask(ct); new.remove_unreferenced_vertices()
c1 = np.asarray(new.vertices)[np.asarray(new.triangles)].mean(1)
d, _ = cKDTree(c1).query(c0)
gone = c0[d > 1e-3]
print(f'삼각형 {len(F0):,} -> {len(c1):,}, 손으로 지운 것 {len(gone):,}')
if len(gone) == 0:
    sys.exit('지운 삼각형이 없음')

bk = os.path.join(iso, 'manual_backup', time.strftime('%Y%m%d_%H%M%S'))
os.makedirs(bk)
for f in ('collision.usda', 'collision.ply', 'gs_fill.npz'):
    if os.path.exists(os.path.join(iso, f)):
        shutil.copy2(os.path.join(iso, f), bk)
prev = np.load(os.path.join(iso, 'manual_erase.npy')) if os.path.exists(os.path.join(iso, 'manual_erase.npy')) else np.zeros((0, 3))
np.save(os.path.join(iso, 'manual_erase.npy'), np.vstack([prev, gone]).astype(np.float32))
new.compute_vertex_normals()
o3d.io.write_triangle_mesh(os.path.join(iso, 'collision.ply'), new)
write_usd(os.path.join(iso, 'collision.usda'), new)
print(f'충돌 메시 바꿈 (원래 것은 {bk})')

# 웹 데모 격자: 지운 삼각형이 로봇 높이에 있던 칸(+ 둘레 한 칸)의 장애물을 비움
meta = json.load(open(os.path.join(demo, 'meta.json')))
G, cen = meta['grid'], meta['center']
raw = open(os.path.join(demo, 'grid.bin'), 'rb').read()
n = G['w'] * G['h']
gcm = np.frombuffer(raw[:2 * n], np.int16).reshape(G['h'], G['w'])
obs = np.frombuffer(raw[2 * n:], np.uint8).reshape(G['h'], G['w']).copy()
i = np.floor((gone[:, 0] - cen[0] - G['origin'][0]) / G['cell']).astype(int)
j = np.floor((gone[:, 1] - cen[1] - G['origin'][1]) / G['cell']).astype(int)
ok = (i >= 0) & (j >= 0) & (i < G['w']) & (j < G['h'])
i, j, z = i[ok], j[ok], gone[ok, 2]
gz = gcm[j, i]
rel = np.where(gz != -32768, z - (gz / 100.0 + cen[2]), np.nan)
sel = (rel > 0.2) & (rel < 2.0)
cells = np.zeros_like(obs, bool)
cells[j[sel], i[sel]] = True
cells = ndimage.binary_dilation(cells)
print(f'웹 데모 장애물 칸 {int((obs.astype(bool) & cells).sum())} 개 비움')
obs[cells] = 0
with open(os.path.join(demo, 'grid.bin'), 'wb') as f:
    f.write(gcm.tobytes()); f.write(obs.tobytes())
meta['version'] = time.strftime('%Y%m%d%H%M%S')
json.dump(meta, open(os.path.join(demo, 'meta.json'), 'w'))

# 메운 상자(gs_fill.npz)도 같은 자리면 비움
fz = dict(np.load(os.path.join(iso, 'gs_fill.npz')))
fi = np.floor((gone[:, 0] - fz['lo'][0]) / float(fz['cell'])).astype(int)
fj = np.floor((gone[:, 1] - fz['lo'][1]) / float(fz['cell'])).astype(int)
ok = (fi >= 0) & (fj >= 0) & (fi < fz['mask'].shape[1]) & (fj < fz['mask'].shape[0])
fc = np.zeros_like(fz['mask'], bool); fc[fj[ok], fi[ok]] = True
fc = ndimage.binary_dilation(fc)
nb = int((fz['mask'] & fc).sum())
if nb:
    fz['mask'] = fz['mask'] & ~fc
    np.savez(os.path.join(iso, 'gs_fill.npz'), **fz)
print(f'메운 상자 {nb} 개 비움' + (' -> isaac_fill_collision.py 다시 실행' if nb else ''))

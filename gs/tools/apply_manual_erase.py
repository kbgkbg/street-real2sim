"""Blender 에서 손으로 지운 충돌 메시를 Isaac Sim 장면과 웹 데모에 반영한다.

자동 처리(remove_dynamic.py, 3DGS 로 거르기)가 못 지운 유령(떠난 차 등)은 collision.ply 를 Blender 로 열어
면을 직접 지웠다 (Import Stanford PLY -> 편집 모드에서 면 선택 -> X Faces -> Export PLY, Selected Only).
이 스크립트는
- 지우기 전 메시(collision.usda)와 Blender 가 내보낸 PLY 를 비교해 지운 삼각형을 찾고 (삼각형 중심 비교)
- 원래 파일을 manual_backup/ 에 두고 collision.usda / collision.ply 를 새 메시로 바꾸고
- 웹 데모 충돌 격자: 지운 곳 1.6 m 안의 장애물 칸 중, 이제 메시에 로봇 몸통 높이(바닥 위 0.25~1.6 m) 면이 없는 칸을 비운다.
  (웹 격자는 메시가 아니라 라이다 점 · 3DGS 로 만들어서, 지운 삼각형 자리만 비우면 둘레에 장애물이 남았다)
- 메운 상자(gs_fill.npz)도 같은 기준으로 비운다.
지운 삼각형 중심은 manual_erase.npy 에 쌓인다.
그 다음 isaac_fill_collision.py(상자가 바뀌었으면) -> isaac_scene.py 로 장면을 다시 합친다.

사용 (gs/.venv): python apply_manual_erase.py <isaac 폴더> <Blender 가 내보낸 ply> [웹 데모 폴더 docs/demo]
       python apply_manual_erase.py <isaac 폴더> --grid-only [웹 데모 폴더]   (메시는 그대로, 격자 · 상자만 다시)
"""
import json
import os
import shutil
import sys
import time

import numpy as np
import open3d as o3d
from scipy import ndimage
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

iso, edited = sys.argv[1], sys.argv[2]
demo = sys.argv[3] if len(sys.argv) > 3 else os.path.join(os.path.dirname(__file__), '..', '..', 'docs', 'demo')
NEAR = 1.6          # m: 지운 곳에서 이 안의 격자 칸만 다시 본다
BODY = (0.25, 1.6)  # m: 바닥 위 로봇 몸통 높이


def apply_mesh():
    from pxr import Usd, UsdGeom
    from export_isaac import write_usd
    st = Usd.Stage.Open(os.path.join(iso, 'collision.usda'))
    m = UsdGeom.Mesh(st.GetPrimAtPath('/World/LidarCollision'))
    P0 = np.asarray(m.GetPointsAttr().Get(), np.float64)
    F0 = np.asarray(m.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    c0 = P0[F0].mean(1)
    del m, st                                              # 같은 파일을 다시 써야 해서 열린 레이어를 놓음
    new = o3d.io.read_triangle_mesh(edited)
    # Blender 의 기본 큐브(원점의 2 m 상자)가 같이 내보내지면 원점에 벽이 생긴다: 꼭짓점이 모두 ±1 인 삼각형은 뺀다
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
    f_ = os.path.join(iso, 'manual_erase.npy')
    prev = np.load(f_) if os.path.exists(f_) else np.zeros((0, 3))
    np.save(f_, np.vstack([prev, gone]).astype(np.float32))
    new.compute_vertex_normals()
    o3d.io.write_triangle_mesh(os.path.join(iso, 'collision.ply'), new)
    write_usd(os.path.join(iso, 'collision.usda'), new)
    print(f'충돌 메시 바꿈 (원래 것은 {bk})')


if edited != '--grid-only':
    apply_mesh()
gone = np.load(os.path.join(iso, 'manual_erase.npy'))
mesh = o3d.io.read_triangle_mesh(os.path.join(iso, 'collision.ply'))
cm = np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].mean(1)        # 지금 메시의 삼각형 중심


def clear_near(lo, cell, ground, mask):
    """지운 곳 NEAR 안에서, 지금 메시에 몸통 높이 면이 없는 mask 칸 (비울 칸) 을 돌려준다."""
    H, W = mask.shape

    def ij(X):
        i = np.floor((X[:, 0] - lo[0]) / cell).astype(int); j = np.floor((X[:, 1] - lo[1]) / cell).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < W) & (j < H)
        return i[ok], j[ok], X[ok, 2]
    i, j, _ = ij(gone)
    near = np.zeros(mask.shape, bool); near[j, i] = True
    near = ndimage.binary_dilation(near, iterations=int(round(NEAR / cell)))
    i, j, z = ij(cm)
    inn = near[j, i]
    i, j, z = i[inn], j[inn], z[inn]
    rel = z - ground[j, i]
    b = np.isfinite(rel) & (rel > BODY[0]) & (rel < BODY[1])
    body = np.zeros(mask.shape, bool); body[j[b], i[b]] = True
    return near & mask & ~body


# 웹 데모 격자 (좌표는 meta.center 기준)
meta = json.load(open(os.path.join(demo, 'meta.json')))
G, cen = meta['grid'], np.array(meta['center'])
raw = open(os.path.join(demo, 'grid.bin'), 'rb').read()
n = G['w'] * G['h']
gcm = np.frombuffer(raw[:2 * n], np.int16).reshape(G['h'], G['w'])
obs = np.frombuffer(raw[2 * n:], np.uint8).reshape(G['h'], G['w']).copy()
gground = np.where(gcm != -32768, gcm / 100.0 + cen[2], np.nan)
clear = clear_near(np.array(G['origin']) + cen[:2], G['cell'], gground, obs.astype(bool))
print(f'웹 데모 장애물 칸 {int(clear.sum())} 개 비움 (지운 곳 {NEAR} m 안, 메시에 몸통 높이 면이 없는 칸)')
obs[clear] = 0
with open(os.path.join(demo, 'grid.bin'), 'wb') as f:
    f.write(gcm.tobytes()); f.write(obs.tobytes())
meta['version'] = time.strftime('%Y%m%d%H%M%S')
json.dump(meta, open(os.path.join(demo, 'meta.json'), 'w'))

# 메운 상자(gs_fill.npz)도 같은 기준으로
fz = dict(np.load(os.path.join(iso, 'gs_fill.npz')))
fclear = clear_near(fz['lo'], float(fz['cell']), fz['ground'], fz['mask'].astype(bool))
nb = int(fclear.sum())
if nb:
    fz['mask'] = fz['mask'] & ~fclear
    np.savez(os.path.join(iso, 'gs_fill.npz'), **fz)
print(f'메운 상자 {nb} 개 비움' + (' -> isaac_fill_collision.py 다시 실행' if nb else ''))

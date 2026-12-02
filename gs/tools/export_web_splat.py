"""Isaac Sim 용 3DGS 조각(part_<k>.usdc, 3DGRUT 표준 USD) -> 웹 데모용 .splat (antimatter15 형식, 가우시안당 32 바이트).

웹에서 1,100만 개는 무거워서 구역마다 '잘 보이는' 것만 남긴다: 중요도 = 투명도 x 가장 큰 두 축 넓이.
색은 SH 0차(DC)만 (보는 방향에 따른 색 변화는 뺌). 좌표는 웹 데모 meta.json 의 center 를 뺀 z-위 좌표.
.splat 한 개: 위치 f32x3, 크기 f32x3, 색 RGBA u8x4 (A=투명도), 회전 u8x4 (w,x,y,z -> q*128+128)

사용 (Isaac Sim python): ~/env_isaacsim/bin/python export_web_splat.py <isaac 폴더> <docs/demo> [구역당 개수]
"""
import glob
import json
import os
import sys

import numpy as np
from pxr import Usd

src, out = sys.argv[1], sys.argv[2]
keep = int(sys.argv[3]) if len(sys.argv) > 3 else 400_000
center = np.array(json.load(open(os.path.join(out, 'meta.json')))['center'])
C0 = 0.28209479177387814
files = []
for f in sorted(glob.glob(os.path.join(src, 'part_*.usdc'))):
    st = Usd.Stage.Open(f)
    p = next(x for x in st.Traverse() if x.GetTypeName() in ('ParticleField3DGaussianSplat', 'UsdVolParticleField3DGaussianSplat'))
    pos = np.asarray(p.GetAttribute('positions').Get(), np.float32)
    op = np.asarray(p.GetAttribute('opacities').Get(), np.float32)
    sc = np.asarray(p.GetAttribute('scales').Get(), np.float32)
    q = np.asarray(p.GetAttribute('orientations').Get(), np.float32)          # (x, y, z, w)
    sh = np.asarray(p.GetAttribute('radiance:sphericalHarmonicsCoefficients').Get(), np.float32).reshape(len(pos), -1, 3)
    s2 = np.sort(sc, 1)
    imp = op * s2[:, 1] * s2[:, 2]
    ok = (op > 0.1) & (sc.max(1) < 3.0)
    idx = np.nonzero(ok)[0]
    idx = idx[np.argsort(-imp[idx])[:keep]]
    n = len(idx)
    rgb = np.clip((0.5 + C0 * sh[idx, 0]) * 255, 0, 255).astype(np.uint8)
    a = np.clip(op[idx] * 255, 0, 255).astype(np.uint8)
    qq = q[idx][:, [3, 0, 1, 2]]
    qq /= np.linalg.norm(qq, axis=1, keepdims=True)
    rot = np.clip(qq * 128 + 128, 0, 255).astype(np.uint8)
    rec = np.zeros(n, dtype=[('p', '<f4', 3), ('s', '<f4', 3), ('c', 'u1', 4), ('r', 'u1', 4)])
    rec['p'] = pos[idx] - center
    rec['s'] = sc[idx]
    rec['c'] = np.c_[rgb, a]
    rec['r'] = rot
    name = os.path.basename(f).replace('.usdc', '.splat')
    rec.tofile(os.path.join(out, name))
    c = (pos[idx] - center).mean(0)
    files.append({'url': name, 'n': int(n), 'center': [round(float(c[0]), 2), round(float(c[1]), 2)]})
    print(f'{name}: {len(pos):,} -> {n:,} ({n * 32 / 1e6:.1f} MB)', flush=True)
m = json.load(open(os.path.join(out, 'meta.json')))
m['splats'] = files
json.dump(m, open(os.path.join(out, 'meta.json'), 'w'))

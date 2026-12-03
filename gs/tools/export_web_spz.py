"""Isaac Sim 용 3DGS 조각(part_<k>.usdc) -> 웹 데모 고화질 .spz (Niantic SPZ v2, gzip).

.splat(가우시안당 32 B, 색은 SH 0차만)보다 작아서, 같은 용량에 더 많이 + 보는 방향에 따른 색(SH 1차)까지 넣는다.
PC 용 고화질 판이고, 폰은 가벼운 .splat(구역당 40만 개)을 그대로 쓴다 (index.html 이 고른다).
SPZ v2 한 개: 위치 24비트 고정소수 x3, 투명도 u8, 색 u8x3 (DC), 크기 u8x3 (log), 회전 u8x3 (xyz, w>=0), SH 1차 u8x9
좌표는 웹 데모 meta.json 의 center 를 뺀 z-위 좌표 (.splat 과 같음).

사용 (Isaac Sim python): ~/env_isaacsim/bin/python export_web_spz.py <isaac 폴더> <docs/demo> [구역당 개수] [SH 차수 0|1]
"""
import glob
import gzip
import json
import os
import struct
import sys

import numpy as np
from pxr import Usd

src, out = sys.argv[1], sys.argv[2]
keep = int(sys.argv[3]) if len(sys.argv) > 3 else 900_000
shdeg = int(sys.argv[4]) if len(sys.argv) > 4 else 1
FRAC = 12                                   # 위치 소수 비트: 1/4096 m, ±2048 m
center = np.array(json.load(open(os.path.join(out, 'meta.json')))['center'])


def u8(x):
    return np.clip(np.round(x), 0, 255).astype(np.uint8)


def quant_sh(x, bucket):
    q = np.round(x * 128.0 + 128.0)
    q = np.floor((q + bucket / 2) / bucket) * bucket
    return np.clip(q, 0, 255).astype(np.uint8)


files = []
for f in sorted(glob.glob(os.path.join(src, 'part_*.usdc'))):
    st = Usd.Stage.Open(f)
    p = next(x for x in st.Traverse() if x.GetTypeName() in ('ParticleField3DGaussianSplat', 'UsdVolParticleField3DGaussianSplat'))
    pos = np.asarray(p.GetAttribute('positions').Get(), np.float64)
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
    P = pos[idx] - center
    fx = np.round(P * (1 << FRAC)).astype(np.int64) & 0xFFFFFF                # 24비트 2의 보수
    pb = np.stack([fx & 0xFF, (fx >> 8) & 0xFF, (fx >> 16) & 0xFF], -1).astype(np.uint8).reshape(n, 9)
    alpha = u8(op[idx] * 255)
    col = u8(sh[idx, 0] * (0.15 * 255) + 0.5 * 255)
    scl = u8((np.log(np.maximum(sc[idx], 1e-12)) + 10.0) * 16.0)
    qq = q[idx] / np.linalg.norm(q[idx], axis=1, keepdims=True)
    qq[qq[:, 3] < 0] *= -1
    rot = u8(qq[:, :3] * 127.5 + 127.5)
    parts = [pb.tobytes(), alpha.tobytes(), col.tobytes(), scl.tobytes(), rot.tobytes()]
    if shdeg >= 1:
        parts.append(quant_sh(sh[idx, 1:4], 8).reshape(n, 9).tobytes())        # 1차 계수 3개 x RGB (5비트)
    head = struct.pack('<IIIBBBB', 0x5053474E, 2, n, shdeg, FRAC, 0, 0)
    name = os.path.basename(f).replace('.usdc', '.spz')
    data = gzip.compress(head + b''.join(parts), compresslevel=9)
    open(os.path.join(out, name), 'wb').write(data)
    c = P.mean(0)
    files.append({'url': name, 'n': int(n), 'center': [round(float(c[0]), 2), round(float(c[1]), 2)]})
    print(f'{name}: {len(pos):,} -> {n:,} ({len(data) / 1e6:.1f} MB)', flush=True)
m = json.load(open(os.path.join(out, 'meta.json')))
m['splats_hq'] = files
json.dump(m, open(os.path.join(out, 'meta.json'), 'w'))

#!/usr/bin/env python3
"""3DGRUT(3DGRT, 레이 트레이싱)로 구역을 나눠 학습하고 Isaac Sim 장면 조각을 만든다.

gsplat 보다 Isaac Sim 에서 확실히 선명했다 (2026-12-02 구역 3: PSNR 22.4 대 19.2 dB, 가까운 차·오토바이가 안 번짐).
Isaac Sim 과 같은 레이 트레이싱으로 학습하기 때문이다.
1. 카메라 위치(수평) k-means 로 구역 (train_chunks.py 와 같은 방식, 경계 margin 안의 이웃 사진도 같이).
2. 구역마다 COLMAP 형식 (사진 링크 + sparse/0: SfM 모델에서 이 구역 사진과 30 m 안 3D 점만) -> 3DGRUT 학습.
3. 표준 3DGS USD 로 내보냄 (--no-transform: 우리 좌표 그대로) -> 자기 구역 + 투명도 0.05 초과만 남겨 part_<k>.usdc.
   (Isaac Sim 6.1 은 3DGS 프림 하나에 2000만 개면 안 그리지만, 구역별 프림 여러 개는 그린다)

사용 (시스템 python3): python3 train_chunks_3dgrut.py <데이터셋> -o <출력> [--colmap <SfM 모델 폴더>] [--chunks 8]
SfM 모델 기본: <데이터셋>/sfm/tri (sfm_refine.py 결과)
결과: <출력>/chunk_<k>/ (학습), <출력>/isaac/part_<k>.usdc
"""
import argparse
import glob
import json
import os
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R



def kmeans(x, k, iters=50, seed=0):          # train_chunks.py 와 같은 것 (구역이 똑같이 나뉘게)
    rng = np.random.default_rng(seed)
    c = x[rng.choice(len(x), k, replace=False)]
    for _ in range(iters):
        lab = np.argmin(((x[:, None] - c[None]) ** 2).sum(-1), 1)
        c = np.array([x[lab == j].mean(0) if np.any(lab == j) else c[j] for j in range(k)])
    return c, lab

GRUT = os.path.expanduser('~/livox_ws/3dgrut')
GRUT_PY = os.path.join(GRUT, '.venv/bin/python')
GS_PY = os.path.expanduser('~/livox_ws/gs/.venv/bin/python')
ISAAC_PY = os.path.expanduser('~/env_isaacsim/bin/python')


def colmap_text(model, out_dir):
    """SfM 모델(바이너리)을 텍스트로 (3DGRUT 가 읽는 형식)."""
    code = f"import pycolmap; pycolmap.Reconstruction({model!r}).write_text({out_dir!r})"
    subprocess.run([GS_PY, '-c', code], check=True, capture_output=True)


def subset(full_txt, out, names, data, radius=30.0):
    os.makedirs(os.path.join(out, 'images'), exist_ok=True)
    os.makedirs(os.path.join(out, 'sparse/0'), exist_ok=True)
    for n in names:
        d = os.path.join(out, 'images', n)
        if not os.path.exists(d):
            os.symlink(os.path.join(data, 'images', n), d)
    for f in ('cameras.txt', 'rigs.txt', 'frames.txt'):
        if os.path.exists(os.path.join(full_txt, f)):
            open(os.path.join(out, 'sparse/0', f), 'w').write(open(os.path.join(full_txt, f)).read())
    L = open(os.path.join(full_txt, 'images.txt')).read().splitlines()
    head = [l for l in L if l.startswith('#')]
    body = [l for l in L if not l.startswith('#')]
    keep, cams = [], []
    for k in range(0, len(body) - 1, 2):
        p = body[k].split()
        if p[-1] in names:
            keep += [body[k], body[k + 1]]
            q, t = np.array(list(map(float, p[1:5]))), np.array(list(map(float, p[5:8])))
            cams.append(-R.from_quat([q[1], q[2], q[3], q[0]]).as_matrix().T @ t)
    open(os.path.join(out, 'sparse/0/images.txt'), 'w').write('\n'.join(head + keep) + '\n')
    tree = cKDTree(np.array(cams))
    P = open(os.path.join(full_txt, 'points3D.txt')).read().splitlines()
    ph, pb = [l for l in P if l.startswith('#')], [l for l in P if not l.startswith('#')]
    xyz = np.array([list(map(float, l.split()[1:4])) for l in pb])
    ok = tree.query(xyz)[0] < radius
    open(os.path.join(out, 'sparse/0/points3D.txt'), 'w').write('\n'.join(ph + [l for l, o in zip(pb, ok) if o]) + '\n')
    return len(keep) // 2, int(ok.sum())


CROP = r'''
import sys, json, numpy as np
from pxr import Usd, Vt
from scipy.spatial import cKDTree
src, dst, k, centers, op_min = sys.argv[1], sys.argv[2], int(sys.argv[3]), np.array(json.loads(sys.argv[4])), float(sys.argv[5])
st = Usd.Stage.Open(src)
prim = next(p for p in st.Traverse() if p.GetTypeName() in ('ParticleField3DGaussianSplat', 'UsdVolParticleField3DGaussianSplat'))
pos = np.array(prim.GetAttribute('positions').Get())
op = np.array(prim.GetAttribute('opacities').Get())
keep = (cKDTree(centers).query(pos[:, :2])[1] == k) & (op > op_min)
for a in prim.GetAttributes():
    v = a.Get()
    if v is None or not hasattr(v, '__len__') or isinstance(v, str):
        continue
    n = len(v)
    if n == len(pos):
        a.Set(a.GetTypeName().type.pythonClass.FromNumpy(np.asarray(v)[keep]))
    elif n and n % len(pos) == 0:            # SH 계수처럼 점마다 여러 개
        m = n // len(pos)
        arr = np.asarray(v).reshape(len(pos), m, -1)[keep].reshape(-1, np.asarray(v).shape[-1])
        a.Set(a.GetTypeName().type.pythonClass.FromNumpy(arr))
p2 = pos[keep]
prim.GetAttribute('extent').Set([tuple(p2.min(0).tolist()), tuple(p2.max(0).tolist())])
st.Export(dst)
print(len(pos), int(keep.sum()))
'''


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--colmap', default=None, help='SfM 모델 (기본 <데이터셋>/sfm/tri)')
    ap.add_argument('--chunks', type=int, default=8)
    ap.add_argument('--margin', type=float, default=8.0)
    ap.add_argument('--config', default='apps/colmap_3dgrt.yaml')
    ap.add_argument('--opacity-min', type=float, default=0.05)
    args = ap.parse_args()
    data = os.path.abspath(args.data)
    out = os.path.abspath(args.out)
    model = args.colmap or os.path.join(data, 'sfm', 'tri')
    T = json.load(open(os.path.join(data, 'transforms.json')))
    frames = T['frames']
    names = np.array([os.path.basename(f['file_path']) for f in frames])
    cams = np.array([np.array(f['transform_matrix'])[:3, 3] for f in frames])
    centers, lab = kmeans(cams[:, :2], args.chunks)
    os.makedirs(os.path.join(out, 'isaac'), exist_ok=True)
    json.dump({'centers': centers.tolist()}, open(os.path.join(out, 'chunks.json'), 'w'))
    full_txt = os.path.join(out, 'colmap_text')
    if not os.path.exists(os.path.join(full_txt, 'images.txt')):
        os.makedirs(full_txt, exist_ok=True)
        colmap_text(model, full_txt)
    # slangc(3DGRT 셰이더 컴파일러)가 3DGRUT .venv/bin 에 있어서 그 경로를 앞에 둔다
    env = dict(os.environ, CUDA_HOME='/usr/local/cuda-12.8', VIRTUAL_ENV=os.path.join(GRUT, '.venv'),
               PATH=os.path.join(GRUT, '.venv/bin') + ':/usr/local/cuda-12.8/bin:' + os.environ['PATH'])
    for k in range(args.chunks):
        d = os.path.join(out, f'chunk_{k}')
        part = os.path.join(out, 'isaac', f'part_{k}.usdc')
        if os.path.exists(part):
            print(f'[chunk {k}] 이미 있음, 건너뜀', flush=True)
            continue
        core = np.nonzero(lab == k)[0]
        near = cKDTree(cams[core, :2]).query(cams[:, :2], distance_upper_bound=args.margin)[0]
        use = set(names[np.isfinite(near)].tolist())
        n_img, n_pts = subset(full_txt, os.path.join(d, 'colmap'), use, data)
        print(f'[chunk {k}] 사진 {n_img}장 (자기 구역 {len(core)}), SfM 점 {n_pts}개 -> 3DGRUT 학습', flush=True)
        cmd = [GRUT_PY, 'train.py', '--config-name', args.config, f'path={d}/colmap', f'out_dir={d}',
               f'experiment_name=chunk_{k}', 'dataset.downsample_factor=1']
        r = subprocess.run(cmd, cwd=GRUT, env=env, capture_output=True, text=True)
        open(os.path.join(d, 'train.log'), 'w').write(r.stdout + r.stderr)
        ck = sorted(glob.glob(os.path.join(d, f'chunk_{k}', '*', 'ckpt_last.pt')) +
                    glob.glob(os.path.join(d, '*', 'ckpt_last.pt')))
        if r.returncode != 0 or not ck:
            print(f'[chunk {k}] 학습 실패: {d}/train.log', flush=True)
            continue
        met = json.load(open(os.path.join(os.path.dirname(ck[-1]), 'metrics.json')))
        usd = os.path.join(d, 'export_standard.usdc')
        subprocess.run([GRUT_PY, '-m', 'threedgrut.export.scripts.export_usd', '--checkpoint', ck[-1], '--output', usd,
                        '--format', 'standard', '--no-cameras', '--no-background', '--no-transform', '--up-axis', 'z'],
                       cwd=GRUT, env=env, check=True, capture_output=True)
        c = subprocess.run([ISAAC_PY, '-c', CROP, usd, part, str(k), json.dumps(centers.tolist()), str(args.opacity_min)],
                           capture_output=True, text=True, check=True)
        tot, kept = c.stdout.strip().split()[-2:]
        print(f'[chunk {k}] PSNR {met["mean_psnr"]:.2f} dB, 가우시안 {int(tot):,} 중 자기 구역 {int(kept):,} -> {part}', flush=True)


if __name__ == '__main__':
    main()

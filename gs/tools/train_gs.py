#!/usr/bin/env python3
"""3D Gaussian Splatting 학습 (gsplat). transforms.json (OpenGL c2w, 사진별 내부 파라미터) + 시작 점구름 ply.

사용: ~/livox_ws/gs/.venv/bin/python train_gs.py <데이터셋 폴더> -o <출력 폴더> [--iters 30000]
출력: point_cloud.ply (표준 3DGS 형식, SuperSplat 등에서 열림), renders/ (검증 사진 비교), log.json
"""
import argparse
import json
import math
import os
import time

import numpy as np
import torch
import torch.nn.functional as F
from PIL import Image
from plyfile import PlyData, PlyElement
from scipy.spatial import cKDTree
from gsplat import rasterization
from gsplat.strategy import DefaultStrategy

GL_TO_CV = np.diag([1.0, -1.0, -1.0, 1.0])  # OpenGL 카메라 -> OpenCV 카메라 (gsplat 은 OpenCV)
SH_C0 = 0.28209479177387814


def load_dataset(root, device):
    with open(os.path.join(root, 'transforms.json')) as f:
        meta = json.load(f)
    frames = meta['frames']
    images, viewmats, Ks, sizes = [], [], [], []
    for fr in frames:
        img = np.asarray(Image.open(os.path.join(root, fr['file_path'])).convert('RGB'))
        images.append(torch.from_numpy(img))                       # uint8 HxWx3, CPU
        c2w_cv = np.array(fr['transform_matrix']) @ GL_TO_CV
        viewmats.append(np.linalg.inv(c2w_cv))
        Ks.append([[fr['fl_x'], 0, fr['cx']], [0, fr['fl_y'], fr['cy']], [0, 0, 1]])
        sizes.append((img.shape[1], img.shape[0]))
    viewmats = torch.tensor(np.array(viewmats), dtype=torch.float32, device=device)
    Ks = torch.tensor(np.array(Ks), dtype=torch.float32, device=device)
    ply = PlyData.read(os.path.join(root, meta.get('ply_file_path', 'points.ply')))['vertex']
    xyz = np.stack([ply['x'], ply['y'], ply['z']], 1).astype(np.float32)
    rgb = np.stack([ply['red'], ply['green'], ply['blue']], 1).astype(np.float32) / 255.0
    cams = np.array([np.linalg.inv(v.cpu().numpy())[:3, 3] for v in viewmats])
    scene_scale = float(np.linalg.norm(cams - cams.mean(0), axis=1).max()) * 1.1 + 1e-6
    return images, viewmats, Ks, sizes, xyz, rgb, scene_scale, frames


def init_gaussians(xyz, rgb, sh_degree, scene_scale, device):
    d, _ = cKDTree(xyz).query(xyz, k=4)
    dist = np.sqrt((d[:, 1:] ** 2).mean(1)).clip(1e-4, None)
    n = len(xyz)
    params = torch.nn.ParameterDict({
        'means': torch.nn.Parameter(torch.tensor(xyz, device=device)),
        'scales': torch.nn.Parameter(torch.log(torch.tensor(dist, device=device, dtype=torch.float32))[:, None].repeat(1, 3)),
        'quats': torch.nn.Parameter(torch.rand(n, 4, device=device)),
        'opacities': torch.nn.Parameter(torch.logit(torch.full((n,), 0.1, device=device))),
        'sh0': torch.nn.Parameter(((torch.tensor(rgb, device=device) - 0.5) / SH_C0)[:, None, :]),
        'shN': torch.nn.Parameter(torch.zeros(n, (sh_degree + 1) ** 2 - 1, 3, device=device)),
    })
    lrs = {'means': 1.6e-4 * scene_scale, 'scales': 5e-3, 'quats': 1e-3, 'opacities': 5e-2, 'sh0': 2.5e-3, 'shN': 2.5e-3 / 20}
    # 매 단계 모든 가우시안을 업데이트하는 Adam 이 그리기만큼 느렸다 (가우시안 490만: 그리기 24 ms, Adam 24 ms, 2026-12-02).
    # SelectiveAdam: 그 사진에 보인 가우시안만 업데이트. 없으면 fused Adam.
    try:
        from gsplat.optimizers import SelectiveAdam
        optimizers = {k: SelectiveAdam([{'params': params[k], 'lr': lr, 'name': k}], eps=1e-15, betas=(0.9, 0.999))
                      for k, lr in lrs.items()}
    except ImportError:
        optimizers = {k: torch.optim.Adam([{'params': params[k], 'lr': lr, 'name': k}], eps=1e-15, fused=True)
                      for k, lr in lrs.items()}
    return params, optimizers


def visible_mask(info, n):
    r = info['radii']
    v = r > 0
    if v.dim() == 3:          # [C, N, 2]
        v = v.all(-1)
    return v.any(0) if v.dim() == 2 else v


def ssim(a, b, window=11):
    """a, b: 1x3xHxW, 0~1."""
    c1, c2 = 0.01 ** 2, 0.03 ** 2
    g = torch.exp(-((torch.arange(window, device=a.device) - window // 2) ** 2) / (2 * 1.5 ** 2))
    g = (g / g.sum())
    k = (g[:, None] * g[None, :]).expand(3, 1, window, window)
    mu_a, mu_b = F.conv2d(a, k, padding=window // 2, groups=3), F.conv2d(b, k, padding=window // 2, groups=3)
    s_aa = F.conv2d(a * a, k, padding=window // 2, groups=3) - mu_a ** 2
    s_bb = F.conv2d(b * b, k, padding=window // 2, groups=3) - mu_b ** 2
    s_ab = F.conv2d(a * b, k, padding=window // 2, groups=3) - mu_a * mu_b
    return (((2 * mu_a * mu_b + c1) * (2 * s_ab + c2)) / ((mu_a ** 2 + mu_b ** 2 + c1) * (s_aa + s_bb + c2))).mean()


def render(params, viewmat, K, w, h, sh_degree):
    colors = torch.cat([params['sh0'], params['shN']], 1)
    out, alpha, info = rasterization(
        means=params['means'], quats=params['quats'], scales=torch.exp(params['scales']),
        opacities=torch.sigmoid(params['opacities']), colors=colors,
        viewmats=viewmat[None], Ks=K[None], width=w, height=h, sh_degree=sh_degree,
        packed=False, absgrad=False)
    return out[0].clamp(0, 1), info


def se3_exp(d):
    """(6,) [회전 벡터, 이동] -> 4x4. 학습 중 사진별 자세 보정에 쓴다."""
    w, t = d[:3], d[3:]
    th = torch.sqrt((w * w).sum() + 1e-12)
    k = w / th
    K = torch.zeros(3, 3, device=d.device)
    K[0, 1], K[0, 2], K[1, 0], K[1, 2], K[2, 0], K[2, 1] = -k[2], k[1], k[2], -k[0], -k[1], k[0]
    Rm = torch.eye(3, device=d.device) + torch.sin(th) * K + (1 - torch.cos(th)) * (K @ K)
    top = torch.cat([Rm, t[:, None]], 1)
    return torch.cat([top, torch.tensor([[0, 0, 0, 1.0]], device=d.device)], 0)


def save_ply(params, path):
    p = {k: v.detach().cpu().numpy() for k, v in params.items()}
    n = len(p['means'])
    f_dc = p['sh0'].reshape(n, 3)
    f_rest = p['shN'].transpose(0, 2, 1).reshape(n, -1)  # 3DGS 원본 순서: 채널별로 묶음
    attrs = ['x', 'y', 'z', 'nx', 'ny', 'nz'] + [f'f_dc_{i}' for i in range(3)] + [f'f_rest_{i}' for i in range(f_rest.shape[1])] \
        + ['opacity'] + [f'scale_{i}' for i in range(3)] + [f'rot_{i}' for i in range(4)]
    quats = p['quats'] / np.linalg.norm(p['quats'], axis=1, keepdims=True)
    data = np.concatenate([p['means'], np.zeros((n, 3)), f_dc, f_rest, p['opacities'][:, None], p['scales'], quats], 1)
    el = np.empty(n, dtype=[(a, 'f4') for a in attrs])
    el[:] = list(map(tuple, data.astype(np.float32)))
    PlyData([PlyElement.describe(el, 'vertex')]).write(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--iters', type=int, default=30000)
    ap.add_argument('--sh-degree', type=int, default=3)
    ap.add_argument('--test-every', type=int, default=8, help='이 간격마다 사진 한 장을 검증용으로 뺀다')
    ap.add_argument('--log-every', type=int, default=500)
    ap.add_argument('--pose-opt', action='store_true',
                    help='사진마다 자세를 조금씩 같이 고친다 (SLAM 자세가 몇 cm 어긋날 때, check_map.py 참고). 고친 자세는 poses_refined.json')
    ap.add_argument('--appearance', action='store_true', default=os.environ.get('APPEARANCE') == '1',
                    help='사진별 밝기·색 보정 (낮 촬영처럼 노출이 계속 바뀔 때). 환경변수 APPEARANCE=1')
    ap.add_argument('--sky', type=int, default=int(os.environ.get('SKY', 0)),
                    help='하늘 점 개수 (낮 촬영이면 100000 정도). 환경변수 SKY')
    ap.add_argument('--pose-lr', type=float, default=1e-4)
    args = ap.parse_args()
    device = 'cuda'
    torch.manual_seed(0)
    os.makedirs(os.path.join(args.out, 'renders'), exist_ok=True)

    images, viewmats, Ks, sizes, xyz, rgb, scene_scale, frames = load_dataset(args.data, device)
    idx = np.arange(len(images))
    test_idx = idx[::args.test_every] if args.test_every > 0 else idx[:0]
    train_idx = np.setdiff1d(idx, test_idx)
    if sum(im.numel() for im in images) < 8e9:      # 사진을 GPU 에 미리 올림 (매 단계 CPU->GPU 복사 1.4 ms 절약)
        images = [im.to(device) for im in images]
    print(f'사진 {len(images)}장 (학습 {len(train_idx)}, 검증 {len(test_idx)}), 시작 점 {len(xyz)}개, 장면 크기 {scene_scale:.2f} m', flush=True)

    if args.sky > 0:
        # 낮 사진의 밝은 하늘: 표현할 점이 없으면 카메라 바로 앞에 큰 반투명 점이 생겨 다른 시점에서 안개가 된다.
        # 장면 바깥 멀리 반구 모양으로 하늘 점을 깔아 하늘은 거기서 그리게 한다.
        cams = np.array([np.linalg.inv(v.cpu().numpy())[:3, 3] for v in viewmats])
        k = np.arange(args.sky * 2) + 0.5
        phi = np.arccos(1 - 2 * k / (args.sky * 2))
        th = np.pi * (1 + 5 ** 0.5) * k
        d = np.stack([np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)], 1)
        d = d[d[:, 2] > -0.05]                                   # 위쪽 반구 (+수평선 조금 아래)
        sky_xyz = cams.mean(0) + d * (2.0 * scene_scale)
        top = torch.stack([im[: im.shape[0] // 8].float().mean((0, 1)) for im in images[::max(1, len(images) // 50)]])
        sky_rgb = np.tile((top.mean(0) / 255.0).cpu().numpy(), (len(sky_xyz), 1))
        xyz = np.concatenate([xyz, sky_xyz.astype(np.float32)])
        rgb = np.concatenate([rgb, sky_rgb.astype(np.float32)])
        print(f'하늘 점 {len(sky_xyz)}개 추가 (반지름 {2 * scene_scale:.0f} m)', flush=True)
    params, optimizers = init_gaussians(xyz, rgb, args.sh_degree, scene_scale, device)
    strategy = DefaultStrategy(refine_stop_iter=int(args.iters * 0.5), verbose=False)
    strategy.check_sanity(params, optimizers)
    state = strategy.initialize_state(scene_scale=scene_scale)
    means_sched = torch.optim.lr_scheduler.ExponentialLR(optimizers['means'], gamma=0.01 ** (1.0 / args.iters))

    pose_delta = torch.zeros(len(images), 6, device=device, requires_grad=True)
    pose_opt = torch.optim.Adam([pose_delta], lr=args.pose_lr) if args.pose_opt else None

    # 사진별 밝기·색 보정 (낮 촬영은 아이패드가 노출·화이트밸런스를 계속 바꿔서, 같은 벽이 사진마다 다른 색으로 찍힌다)
    col_A = torch.eye(3, device=device).repeat(len(images), 1, 1).requires_grad_(True)
    col_b = torch.zeros(len(images), 3, device=device, requires_grad=True)
    col_opt = torch.optim.Adam([col_A, col_b], lr=1e-3) if args.appearance else None

    def cam(i):
        if pose_opt is None:
            return viewmats[i]
        return se3_exp(pose_delta[i]) @ viewmats[i]

    rng = np.random.default_rng(0)
    t0 = time.time()
    log = []
    for step in range(args.iters):
        i = int(rng.choice(train_idx))
        w, h = sizes[i]
        gt = images[i].to(device, non_blocking=True).float() / 255.0
        sh = min(step // 1000, args.sh_degree)
        img, info = render(params, cam(i), Ks[i], w, h, sh)
        strategy.step_pre_backward(params, optimizers, state, step, info)
        if col_opt is not None:
            img = img @ col_A[i].T + col_b[i]
        a, b = img.permute(2, 0, 1)[None], gt.permute(2, 0, 1)[None]
        loss = 0.8 * (img - gt).abs().mean() + 0.2 * (1 - ssim(a, b))
        loss.backward()
        vis = visible_mask(info, len(params['means']))
        for opt in optimizers.values():
            if type(opt).__name__ == 'SelectiveAdam':
                opt.step(vis)
            else:
                opt.step()
            opt.zero_grad(set_to_none=True)
        if pose_opt is not None and step >= 500:   # 처음엔 장면이 대충 잡힐 때까지 자세는 그대로
            pose_opt.step()
        if pose_opt is not None:
            pose_opt.zero_grad(set_to_none=True)
        if col_opt is not None:
            col_opt.step()
            col_opt.zero_grad(set_to_none=True)
        means_sched.step()
        strategy.step_post_backward(params, optimizers, state, step, info, packed=False)
        if step % args.log_every == 0 or step == args.iters - 1:
            entry = {'step': step, 'loss': float(loss), 'gaussians': len(params['means']), 'sec': round(time.time() - t0, 1)}
            log.append(entry)
            print(entry, flush=True)

    # 검증
    psnrs, psnrs_cc = [], []
    with torch.no_grad():
        for k, i in enumerate(test_idx):
            w, h = sizes[i]
            img, _ = render(params, viewmats[i], Ks[i], w, h, args.sh_degree)
            gt = images[i].to(device).float() / 255.0
            psnrs.append(float(-10 * torch.log10(((img - gt) ** 2).mean())))
            # 노출이 바뀌는 사진: 렌더의 밝기·색을 그 사진에 맞춘 뒤(3x3 + 오프셋, 최소제곱) 비교한 PSNR 도 낸다
            X = torch.cat([img.reshape(-1, 3), torch.ones(w * h, 1, device=device)], 1)
            M = torch.linalg.lstsq(X, gt.reshape(-1, 3)).solution
            img = (X @ M).reshape(h, w, 3).clamp(0, 1)
            psnrs_cc.append(float(-10 * torch.log10(((img - gt) ** 2).mean())))
            if k < 6:
                both = torch.cat([gt, img], 1).cpu().numpy()
                Image.fromarray((both * 255).astype(np.uint8)).save(os.path.join(args.out, 'renders', f'{i:04d}_gt_vs_render.jpg'))
    save_ply(params, os.path.join(args.out, 'point_cloud.ply'))
    if pose_opt is not None:
        # 검증 사진은 학습에 안 써서 보정이 없다 (검증 PSNR 은 원래 자세 기준)
        with torch.no_grad():
            refined = []
            for i, fr in enumerate(frames):
                v = cam(i).cpu().numpy()
                c2w = np.linalg.inv(v) @ np.diag([1, -1, -1, 1.0])     # OpenCV -> OpenGL (transforms.json 과 같은 형식)
                d = pose_delta[i].cpu().numpy()
                refined.append({'file_path': fr['file_path'], 'transform_matrix': c2w.tolist(),
                                'delta_deg': float(np.degrees(np.linalg.norm(d[:3]))), 'delta_m': float(np.linalg.norm(d[3:]))})
        with open(os.path.join(args.out, 'poses_refined.json'), 'w') as f:
            json.dump(refined, f, indent=1)
        dm = [r['delta_m'] for i, r in enumerate(refined) if i in set(train_idx.tolist())]
        print(f'자세 보정: 이동 중앙값 {100 * np.median(dm):.1f} cm, 최대 {100 * np.max(dm):.1f} cm')
    summary = {'iters': args.iters, 'gaussians': len(params['means']), 'minutes': round((time.time() - t0) / 60, 1),
               'test_psnr': round(float(np.mean(psnrs)), 2) if psnrs else None,
               'test_psnr_color_corrected': round(float(np.mean(psnrs_cc)), 2) if psnrs_cc else None, 'log': log}
    with open(os.path.join(args.out, 'log.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    print(f'완료: 가우시안 {summary["gaussians"]}개, 검증 PSNR {summary["test_psnr"]} dB '
          f'(밝기·색 맞춘 뒤 {summary["test_psnr_color_corrected"]} dB), {summary["minutes"]}분 -> {args.out}')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""아이패드 촬영 세션 + 라이다 rosbag + FAST-LIO 맵 -> 3DGS 학습용 데이터셋 (nerfstudio transforms.json 형식).

- 사진마다 자세 = FAST-LIO 자세(사진 시각 + offset 에서 보간) x T_body_cam  (calib_sync.py 결과 sync.json)
- 흔들린 사진 제외: 라이다 IMU 회전 속도 x 노출 시간 x 초점거리 = 번짐 픽셀 수
- 시작 점구름: FAST-LIO 맵 PCD 를 복셀로 줄이고, 사진에 투영해 색을 입힌다

사용: python3 export_dataset.py <rosbag> <세션> <맵.pcd> -o <출력 폴더> [--downscale 2]
출력: images/*.jpg, transforms.json (OpenGL c2w, 사진별 내부 파라미터), points.ply
"""
import argparse
import json
import os

import numpy as np
from PIL import Image

import calib_sync as cs


def read_pcd_xyz(path):
    """FAST-LIO 가 쓰는 binary PCD (float 필드) 에서 xyz 만."""
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline().decode('ascii', 'replace').strip()
            key, _, val = line.partition(' ')
            header[key] = val.split()
            if key == 'DATA':
                break
        fields, sizes, types = header['FIELDS'], list(map(int, header['SIZE'])), header['TYPE']
        n = int(header['POINTS'][0])
        if header['DATA'][0] != 'binary' or set(types) != {'F'} or set(sizes) != {4}:
            raise ValueError(f'지원하지 않는 PCD 형식: DATA={header["DATA"]} TYPE={types} SIZE={sizes}')
        data = np.frombuffer(f.read(n * 4 * len(fields)), dtype=np.float32).reshape(n, len(fields))
    idx = [fields.index(k) for k in 'xyz']
    xyz = data[:, idx].astype(np.float64)
    return xyz[np.isfinite(xyz).all(1)]


def voxel_down(xyz, size, max_points):
    keys = np.floor(xyz / size).astype(np.int64)
    _, first = np.unique(keys, axis=0, return_index=True)
    out = xyz[np.sort(first)]
    if len(out) > max_points:
        out = out[np.random.default_rng(0).choice(len(out), max_points, replace=False)]
    return out


def colorize(xyz, frames, images, max_depth=15.0):
    """사진에 투영해서 색을 찾는다. 가린 물체는 고려하지 않는다 (초기값이라 충분하다). 못 찾은 점은 회색."""
    rgb = np.full((len(xyz), 3), 128, np.uint8)
    best = np.full(len(xyz), np.inf)
    for fr, img in zip(frames, images):
        c2w = np.array(fr['transform_matrix'])
        w2c = np.linalg.inv(c2w)
        pc = xyz @ w2c[:3, :3].T + w2c[:3, 3]
        z = -pc[:, 2]                                   # OpenGL: 카메라는 -z 를 본다
        ok = (z > 0.3) & (z < max_depth) & (z < best)
        u = fr['fl_x'] * pc[:, 0] / np.maximum(z, 1e-6) + fr['cx']
        v = -fr['fl_y'] * pc[:, 1] / np.maximum(z, 1e-6) + fr['cy']
        ok &= (u >= 0) & (u < fr['w'] - 1) & (v >= 0) & (v < fr['h'] - 1)
        ii = np.nonzero(ok)[0]
        rgb[ii] = img[v[ii].astype(int), u[ii].astype(int)]
        best[ii] = z[ii]
    return rgb


def write_ply(path, xyz, rgb):
    with open(path, 'wb') as f:
        f.write((f'ply\nformat binary_little_endian 1.0\nelement vertex {len(xyz)}\n'
                 'property float x\nproperty float y\nproperty float z\n'
                 'property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode())
        rec = np.zeros(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('g', 'u1'), ('b', 'u1')])
        rec['x'], rec['y'], rec['z'] = xyz.T
        rec['r'], rec['g'], rec['b'] = rgb.T
        f.write(rec.tobytes())


def gravity_rotation(bag):
    """FAST-LIO 세계 좌표의 '위' 방향 = IMU 가속도를 자세로 세계에 옮겨 평균한 방향. 이것을 +z 로 돌리는 회전 (4x4).
    가속도가 없으면 (합성 시험 등) 회전하지 않는다."""
    G = np.eye(4)
    if 'imu_a' not in bag or not len(bag['imu_a']):
        return G
    q = np.stack([np.interp(bag['imu_t'], bag['odom_t'], bag['odom_q'][:, i]) for i in range(4)], 1)
    ok = (bag['imu_t'] >= bag['odom_t'][0]) & (bag['imu_t'] <= bag['odom_t'][-1])
    up = cs.Rotation.from_quat(q[ok]).apply(bag['imu_a'][ok]).sum(0)
    up /= np.linalg.norm(up)
    axis = np.cross(up, [0, 0, 1.0])
    sn = np.linalg.norm(axis)
    if sn > 1e-9:
        G[:3, :3] = cs.Rotation.from_rotvec(axis / sn * np.arctan2(sn, up[2])).as_matrix()
    return G


def select_frames(frames, cam_t, offset, X, bag, max_blur_px):
    """자세가 있고 번짐이 적은 사진만 고르고 c2w 를 붙인다."""
    t_l = cam_t + offset
    P = cs.interp_poses(t_l, bag['odom_t'], bag['odom_p'], bag['odom_q'])
    wmag = np.linalg.norm(bag['imu_w'], axis=1)
    chosen, dropped = [], {'no_pose': 0, 'blur': 0}
    for fr, tl, p in zip(frames, t_l, P):
        if np.isnan(p[0, 0]):
            dropped['no_pose'] += 1
            continue
        K = np.array(fr['K']).reshape(3, 3)
        w = np.interp(tl, bag['imu_t'], wmag)
        blur = w * fr.get('exposure', 0.01) * K[0, 0]
        if blur > max_blur_px:
            dropped['blur'] += 1
            continue
        chosen.append((fr, p @ X, K, blur))
    return chosen, dropped


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('session')
    ap.add_argument('pcd')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--sync', default=None, help='기본: <세션>/sync.json')
    ap.add_argument('--downscale', type=int, default=2, help='사진 축소 배수 (1920x1440 -> 960x720)')
    ap.add_argument('--max-blur-px', type=float, default=8.0, help='원본 해상도 기준 허용 번짐 (픽셀). 걸으며 1/60초 노출이면 중앙값이 5 px 안팎')
    ap.add_argument('--crop-bottom', type=float, default=float(os.environ.get('CROP_BOTTOM', 0)),
                    help='사진 아래쪽을 이 비율만큼 잘라 냄 (장비가 찍힐 때, 예: 0.18). 환경변수 CROP_BOTTOM')
    ap.add_argument('--voxel', type=float, default=0.03, help='시작 점구름 복셀 크기 (m)')
    ap.add_argument('--max-points', type=int, default=500_000)
    args = ap.parse_args()

    with open(args.sync or os.path.join(args.session, 'sync.json')) as f:
        sync = json.load(f)
    export(cs.load_bag(args.bag), cs.load_ipad(args.session), sync, args.session, args.pcd, args.out,
           args.downscale, args.max_blur_px, args.voxel, args.max_points,
           source={'bag': os.path.abspath(args.bag), 'session': os.path.abspath(args.session), 'pcd': os.path.abspath(args.pcd)},
           crop_bottom=args.crop_bottom)


def export(bag, ipad, sync, session_dir, pcd, out, downscale=2, max_blur_px=1.5, voxel=0.03, max_points=500_000, source=None,
           crop_bottom=0.0):
    X = np.array(sync['T_body_cam'])
    chosen, dropped = select_frames(ipad['frames'], ipad['cam_t'], sync['offset'], X, bag, max_blur_px)
    G = gravity_rotation(bag)   # 결과를 중력 기준 z-위로 세운다 (Isaac Sim 등)
    print(f'중력 정렬: {np.degrees(np.arccos(np.clip(G[2, 2], -1, 1))):.1f}도 회전')
    chosen = [(fr, G @ c2w, K, blur) for fr, c2w, K, blur in chosen]
    print(f'사진 {len(ipad["frames"])}장 중 {len(chosen)}장 사용 (자세 없음 {dropped["no_pose"]}, 번짐 {dropped["blur"]})')
    if not chosen:
        raise SystemExit('쓸 수 있는 사진이 없음')

    os.makedirs(os.path.join(out, 'images'), exist_ok=True)
    s = downscale
    out_frames, small = [], []
    for fr, c2w, K, blur in chosen:
        img = Image.open(os.path.join(session_dir, fr['file'])).convert('RGB')
        w, h = img.width // s, img.height // s
        img = img.resize((w, h), Image.LANCZOS)
        if crop_bottom > 0:          # 아래쪽에 찍힌 장비(상자 등)를 잘라 낸다. 위·왼쪽은 그대로라 cx, cy 는 안 바뀐다
            h = int(round(h * (1 - crop_bottom)))
            img = img.crop((0, 0, w, h))
        name = os.path.basename(fr['file'])
        img.save(os.path.join(out, 'images', name), quality=95)
        # 축소하면 픽셀 중심 위치가 바뀐다: c' = (c + 0.5) / s - 0.5
        out_frames.append({
            'file_path': f'images/{name}', 'transform_matrix': c2w.tolist(),
            'fl_x': K[0, 0] / s, 'fl_y': K[1, 1] / s, 'cx': (K[0, 2] + 0.5) / s - 0.5, 'cy': (K[1, 2] + 0.5) / s - 0.5,
            'w': w, 'h': h, 't': fr['t'], 'blur_px': round(float(blur), 2),
        })
        small.append(np.asarray(img))

    xyz = voxel_down(read_pcd_xyz(pcd) @ G[:3, :3].T, voxel, max_points)
    step = max(1, len(out_frames) // 60)  # 색 입히기는 사진 60장 정도면 충분
    rgb = colorize(xyz, out_frames[::step], small[::step])
    write_ply(os.path.join(out, 'points.ply'), xyz, rgb)

    with open(os.path.join(out, 'transforms.json'), 'w') as f:
        json.dump({'camera_model': 'PINHOLE', 'ply_file_path': 'points.ply', 'frames': out_frames,
                   'source': dict(source or {}, sync=sync), 'gravity_align': G.tolist()}, f, indent=1, ensure_ascii=False)
    print(f'시작 점 {len(xyz)}개, -> {out}')
    return out_frames


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""사진끼리 같은 점을 찾아 맞춰서(SfM) 데이터셋의 사진 자세를 다듬는다. pycolmap(GPU) 사용.

라이다 SLAM 이 망가져 ARKit 자세로 만든 데이터셋처럼, 자세가 사진끼리 1~2 m 씩 안 맞을 때 쓴다.
1. features: 사진마다 SIFT 특징점 (GPU)
2. match:    짝 = 시간상 가까운 사진(sequential) + 지금 자세로 위치가 가까운 사진(spatial, 다른 바퀴끼리도)
3. refine:   지금 자세로 3D 점을 만들고(triangulate) 번들 조정으로 자세를 다듬기를 몇 번 반복.
             자세 사전값(지금 위치)에 약하게 묶어 전체가 흘러가지 않게 한다.
결과: <데이터셋>/transforms_sfm.json (원래 transforms.json 은 transforms_before_sfm.json 으로 남김)

사용 (gs/.venv): python sfm_refine.py <gs/data/<세션>> [--step features|match|refine|all]
"""
import argparse
import json
import os
import shutil
import time

import numpy as np
import pycolmap

GL_TO_CV = np.diag([1.0, -1.0, -1.0, 1.0])   # nerfstudio/OpenGL 카메라 <-> COLMAP/OpenCV 카메라


def load(data):
    T = json.load(open(os.path.join(data, 'transforms.json')))
    return T, T['frames']


def features(data, work):
    T, fr = load(data)
    f = fr[0]
    db = os.path.join(work, 'database.db')
    done = False
    if os.path.exists(db):
        with pycolmap.Database.open(db) as d:
            done = d.num_images() == len(fr) and d.num_keypoints() > 0
    if not done and os.path.exists(db):
        os.remove(db)
    reader = pycolmap.ImageReaderOptions()
    reader.camera_model = 'PINHOLE'
    reader.camera_params = f"{f['fl_x']},{f['fl_y']},{f['cx']},{f['cy']}"
    ext = pycolmap.FeatureExtractionOptions()
    ext.use_gpu = True
    ext.sift.max_num_features = 4096
    names = [os.path.relpath(os.path.join(data, x['file_path']), os.path.join(data, 'images')) for x in fr]
    if not done:
        pycolmap.extract_features(db, os.path.join(data, 'images'), image_names=names,
                                  camera_mode=pycolmap.CameraMode.SINGLE, reader_options=reader, extraction_options=ext)
    # 지금 자세의 위치를 사전값으로 (spatial 짝 찾기, 번들 조정에서 씀)
    pos = {os.path.basename(x['file_path']): np.array(x['transform_matrix'])[:3, 3] for x in fr}
    with pycolmap.Database.open(db) as d:
        d.clear_pose_priors()
        for im in d.read_all_images():
            p = pycolmap.PosePrior()
            p.corr_data_id = im.data_id
            p.position = pos[os.path.basename(im.name)]
            p.coordinate_system = pycolmap.PosePriorCoordinateSystem.CARTESIAN
            p.position_covariance = np.eye(3) * 1.0 ** 2
            d.write_pose_prior(p)
    print(f'[sfm] 특징점: 사진 {len(names)}장', flush=True)


def match(work):
    db = os.path.join(work, 'database.db')
    mo = pycolmap.FeatureMatchingOptions()
    mo.use_gpu = True
    seq = pycolmap.SequentialPairingOptions()
    seq.overlap = 12
    seq.quadratic_overlap = False
    pycolmap.match_sequential(db, matching_options=mo, pairing_options=seq)
    print('[sfm] 시간상 이웃 짝 끝', flush=True)
    sp = pycolmap.SpatialPairingOptions()
    sp.max_num_neighbors = 25
    sp.max_distance = 8.0
    sp.ignore_z = False
    pycolmap.match_spatial(db, matching_options=mo, pairing_options=sp)
    with pycolmap.Database.open(db) as d:
        n = d.num_verified_image_pairs()
    print(f'[sfm] 위치상 이웃 짝 끝: 검증된 짝 {n}개', flush=True)


def build_reconstruction(data, db):
    T, fr = load(data)
    rec = pycolmap.Reconstruction()
    with pycolmap.Database.open(db) as d:
        cams = d.read_all_cameras()
        images = d.read_all_images()
    for c in cams:
        rec.add_camera_with_trivial_rig(c)
    c2w = {os.path.basename(x['file_path']): np.array(x['transform_matrix']) @ GL_TO_CV for x in fr}
    for im in images:
        M = np.linalg.inv(c2w[os.path.basename(im.name)])
        img = pycolmap.Image(name=im.name, camera_id=im.camera_id, image_id=im.image_id,
                             keypoints=np.zeros((0, 2)))
        rec.add_image_with_trivial_frame(img, pycolmap.Rigid3d(pycolmap.Rotation3d(M[:3, :3]), M[:3, 3]))
    return rec


def refine(data, work, rounds=3):
    db = os.path.join(work, 'database.db')
    rec = build_reconstruction(data, db)
    prior = {im.name: np.array(im.projection_center()) for im in rec.images.values()}
    out = os.path.join(work, 'tri')
    os.makedirs(out, exist_ok=True)
    tri_opts = pycolmap.IncrementalPipelineOptions()
    tri_opts.ba_use_gpu = os.environ.get('SFM_BA_GPU', '1') == '1'   # 기본 GPU (아래 번들 조정 설명)
    tri_opts.ba_refine_focal_length = False
    tri_opts.ba_refine_principal_point = False
    tri_opts.ba_refine_extra_params = False
    for r in range(rounds):
        rec = pycolmap.triangulate_points(rec, db, os.path.join(data, 'images'), out, clear_points=(r == 0), options=tri_opts)
        before = rec.compute_mean_reprojection_error()
        opts = pycolmap.BundleAdjustmentOptions()
        opts.refine_focal_length = False
        opts.refine_principal_point = False
        opts.refine_extra_params = False
        # GPU 번들 조정(직접 빌드한 Ceres + cuDSS, tools/build_colmap_gpu.sh). 사진 2741장 반복 20회 비교 (2026-12-02, GPU 단독):
        #   GPU 직접 분해 237초 / CPU 직접 분해 2480초 (결과 같음) / CPU 반복 근사 227초 (오차가 덜 줄어듦)
        # -> 기본 GPU. 3DGS 학습과 GPU 를 같이 쓰면 몇 배 느려지니 피할 것. CPU 로: SFM_BA_GPU=0
        opts.ceres.use_gpu = os.environ.get('SFM_BA_GPU', '1') == '1'
        opts.ceres.min_num_images_gpu_solver = 50
        t_ba = time.time()
        pycolmap.bundle_adjustment(rec, opts)
        how = f'{time.time() - t_ba:.0f}초'
        rec.update_point_3d_errors()
        bad = [pid for pid, pt in rec.points3D.items() if pt.error > 4.0 or pt.track.length() < 2]
        for pid in bad:
            rec.delete_point3D(pid)
        print(f'[sfm] 번들 조정 {how}, 오차 큰 점 {len(bad)}개 뺌', flush=True)
        after = rec.compute_mean_reprojection_error()
        print(f'[sfm] {r + 1}회: 3D 점 {rec.num_points3D()}개, 재투영 오차 {before:.2f} -> {after:.2f} px', flush=True)
    # 번들 조정은 전체가 조금 떠다닐 수 있어 원래 위치에 Sim3 로 다시 맞춘다
    names = list(prior)
    src = np.array([rec.find_image_with_name(n).projection_center() for n in names])
    dst = np.array([prior[n] for n in names])
    sim = pycolmap.estimate_sim3d(src, dst)
    rec.transform(sim)
    moved = np.linalg.norm(np.array([rec.find_image_with_name(n).projection_center() for n in names]) - dst, axis=1)
    print(f'[sfm] 자세 이동량: 중앙 {np.median(moved):.2f} m, 90% {np.percentile(moved, 90):.2f} m, 최대 {moved.max():.2f} m', flush=True)
    rec.write(out)
    return rec


def global_sfm(data, work):
    """지금 자세를 믿지 않고 짝 맞춘 결과만으로 자세를 처음부터 푼다 (GLOMAP). 그다음 지금 위치에 Sim3 로 맞춘다.
    두 바퀴가 1~2 m 어긋나 고정 자세 삼각측량으로는 바퀴끼리 이어지지 않을 때 쓴다."""
    db = os.path.join(work, 'database.db')
    out = os.path.join(work, 'global')
    os.makedirs(out, exist_ok=True)
    if os.path.exists(os.path.join(out, '0', 'images.bin')):     # 이미 풀어 둔 것이 있으면 다시 쓰기
        recs = {0: pycolmap.Reconstruction(os.path.join(out, '0'))}
    else:
        opts = pycolmap.GlobalPipelineOptions()
        opts.image_path = os.path.join(data, 'images')
        recs = pycolmap.global_mapping(db, os.path.join(data, 'images'), out, options=opts)
    if not recs:
        raise SystemExit('[sfm] global mapping 실패: 모델 없음')
    rec = max(recs.values(), key=lambda r: r.num_reg_images())
    print(f'[sfm] global: 모델 {len(recs)}개, 가장 큰 모델 사진 {rec.num_reg_images()}장, 3D 점 {rec.num_points3D()}개, '
          f'재투영 오차 {rec.compute_mean_reprojection_error():.2f} px', flush=True)
    T, fr = load(data)
    prior = {os.path.relpath(os.path.join(data, x['file_path']), os.path.join(data, 'images')): np.array(x['transform_matrix'])[:3, 3] for x in fr}
    names = [im.name for im in rec.images.values() if im.has_pose and im.name in prior]
    src = np.array([rec.find_image_with_name(n).projection_center() for n in names])
    dst = np.array([prior[n] for n in names])
    sim = pycolmap.estimate_sim3d(src, dst)        # SfM 은 축척이 임의라 Sim3 (축척 포함)
    rec.transform(sim)
    d = np.linalg.norm(np.array([rec.find_image_with_name(n).projection_center() for n in names]) - dst, axis=1)
    print(f'[sfm] ARKit 위치와 차이: 중앙 {np.median(d):.2f} m, 90% {np.percentile(d, 90):.2f} m, 최대 {d.max():.2f} m (축척 {sim.scale:.3f})', flush=True)
    os.makedirs(os.path.join(out, 'aligned'), exist_ok=True)
    rec.write(os.path.join(out, 'aligned'))
    return rec


def write_transforms(data, rec):
    T, fr = load(data)
    keep = []
    for x in fr:
        im = rec.find_image_with_name(os.path.relpath(os.path.join(data, x['file_path']), os.path.join(data, 'images')))
        if im is None or not im.has_pose or im.num_points3D < 30:
            continue
        M = np.eye(4)
        M[:3, :] = im.cam_from_world().matrix()
        x = dict(x)
        x['transform_matrix'] = (np.linalg.inv(M) @ GL_TO_CV).tolist()
        keep.append(x)
    T2 = dict(T)
    T2['frames'] = keep
    T2['sfm'] = {'note': 'gs/tools/sfm_refine.py 로 자세를 다듬음', 'points3D': rec.num_points3D()}
    if not os.path.exists(os.path.join(data, 'transforms_before_sfm.json')):
        shutil.copy(os.path.join(data, 'transforms.json'), os.path.join(data, 'transforms_before_sfm.json'))
    with open(os.path.join(data, 'transforms_sfm.json'), 'w') as f:
        json.dump(T2, f, indent=1, ensure_ascii=False)
    print(f'[sfm] 사진 {len(fr)}장 중 {len(keep)}장 자세 다듬음 -> transforms_sfm.json', flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('data')
    ap.add_argument('--step', default='all', choices=['features', 'match', 'refine', 'global', 'all'])
    args = ap.parse_args()
    work = os.path.join(args.data, 'sfm')
    os.makedirs(work, exist_ok=True)
    t0 = time.time()
    if args.step in ('features', 'all'):
        features(args.data, work)
    if args.step in ('match', 'all'):
        match(work)
    if args.step in ('refine', 'all'):
        rec = refine(args.data, work)
        write_transforms(args.data, rec)
    if args.step == 'global':
        rec = global_sfm(args.data, work)
        write_transforms(args.data, rec)
    print(f'[sfm] 끝 ({(time.time() - t0) / 60:.1f}분)', flush=True)


if __name__ == '__main__':
    main()

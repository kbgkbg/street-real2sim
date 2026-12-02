#!/usr/bin/env python3
"""현장 녹화 하나 -> Isaac Sim 장면까지 한 번에 (2026-12-02 낮 촬영에서 검증한 순서).

  1 pc2      라이다 녹화를 PointCloud2 로 (GLIM 입력)                  tools/livox_to_pc2.py
  2 glim     GLIM 으로 궤적 (FAST-LIO 가 미끄러져도 두 바퀴가 cm 로 맞음)   ros2 run glim_ros glim_rosbag
  3 bag      rosbag IMU + GLIM 궤적 -> glim_bag.npz
  4 map      GLIM 궤적으로 라이다 점을 쌓은 맵 (3DGS 시작 점, 충돌 메시)    *GLIM 과 같은 좌표여야 함 (1.9 m 어긋났던 실수)*
  5 sync     사진-라이다 시간 맞추기 + 카메라-라이다 회전 (위치는 실측 CAM_T)  gs/tools/calib_sync.py
  6 dataset  사진 + 자세 + 시작 점 (아래 상자 잘라 냄 CROP_BOTTOM)           gs/tools/export_dataset.py
  7 sfm      사진끼리 맞춰 자세 다듬기 (특징점·짝 GPU, 번들 조정 GPU)         gs/tools/sfm_refine.py
  8 train    구역으로 나눠 3DGS. 기본 3DGRUT(레이 트레이싱, Isaac Sim 에서 더 선명)  gs/tools/train_chunks_3dgrut.py
             TRAINER=gsplat 이면 gsplat (SelectiveAdam, 하늘 점, 사진별 밝기 보정)     gs/tools/train_chunks.py
  9 isaac    충돌 메시 + 구역별 3DGS 프림 + 조명 -> scene_parts.usdc         gs/tools/export_isaac.py, isaac_scene.py

사용 (source ~/livox_ws/env.sh 후 시스템 python3):
  python3 pipeline.py <rosbag 구간 폴더> <아이패드 세션 폴더> [--from sfm] [--only train]
결과: gs/data/<세션>/, gs/runs/<세션>/ (point_cloud.ply, isaac/scene_parts.usdc)
단계마다 결과가 있으면 건너뛴다 (--from 으로 그 단계부터 강제로 다시).
환경변수: CAM_T="0.05 0.062 -0.105" (카메라 위치, 라이다 IMU 기준 m), CROP_BOTTOM=0.16, CHUNK_PHOTOS=350, TRAINER=3dgrut|gsplat
"""
import argparse
import json
import os
import shutil
import subprocess
import sys
import textwrap
import time

import numpy as np

WS = os.path.expanduser('~/livox_ws')
GS = os.path.join(WS, 'gs')
VENV = os.path.join(GS, '.venv/bin/python')
ISAAC_PY = os.path.expanduser('~/env_isaacsim/bin/python')
STEPS = ['pc2', 'glim', 'bag', 'map', 'sync', 'dataset', 'sfm', 'train', 'isaac']
sys.path.insert(0, os.path.join(GS, 'tools'))


def run(cmd, log, env=None):
    print('   $', ' '.join(cmd if isinstance(cmd, list) else [cmd])[:160], flush=True)
    with open(log, 'a') as f:
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=env, shell=isinstance(cmd, str),
                           stdin=subprocess.DEVNULL)
    if r.returncode != 0:
        sys.exit(f'실패 (로그: {log})')


def gpu_env():
    return dict(os.environ, PATH=f'{GS}/.venv/bin:/usr/local/cuda-12.8/bin:' + os.environ['PATH'],
                TORCH_CUDA_ARCH_LIST='12.0', CUDA_HOME='/usr/local/cuda-12.8')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('session')
    ap.add_argument('--from', dest='from_step', choices=STEPS, default=None, help='이 단계부터 다시')
    ap.add_argument('--only', choices=STEPS, default=None, help='이 단계만')
    ap.add_argument('--iters', type=int, default=30000)
    args = ap.parse_args()
    bag = os.path.abspath(args.bag.rstrip('/'))
    ses = os.path.abspath(args.session.rstrip('/'))
    name = os.path.basename(ses)
    seg = os.path.basename(bag)
    data = os.path.join(GS, 'data', name)
    runs = os.path.join(GS, 'runs', name)
    os.makedirs(data, exist_ok=True)
    os.makedirs(runs, exist_ok=True)
    log = os.path.join(runs, 'pipeline.log')
    cam_t = os.environ.get('CAM_T', '0.05 0.062 -0.105').split()
    crop = os.environ.get('CROP_BOTTOM', '0.16')
    pc2 = bag + '_pc2'
    dump = os.path.join(WS, 'logs/glim', seg)
    gbag = os.path.join(data, 'glim_bag.npz')
    gmap = os.path.join(data, 'glim_map.pcd')
    sync = os.path.join(ses, 'sync_glim.json')

    def want(step, done_file):
        if args.only:
            return step == args.only
        if args.from_step and STEPS.index(step) >= STEPS.index(args.from_step):
            return True
        return not os.path.exists(done_file)

    t0 = time.time()
    print(f'[pipeline] {seg} + {name} -> {runs}', flush=True)

    if want('pc2', os.path.join(pc2, 'metadata.yaml')):
        print('[1/9] 라이다 녹화 -> PointCloud2', flush=True)
        shutil.rmtree(pc2, ignore_errors=True)
        run(['python3', os.path.join(WS, 'tools/livox_to_pc2.py'), bag, '-o', pc2], log)

    if want('glim', os.path.join(dump, 'traj_imu.txt')):
        print('[2/9] GLIM', flush=True)
        shutil.rmtree(dump, ignore_errors=True)
        run(['ros2', 'run', 'glim_ros', 'glim_rosbag', pc2, '--ros-args', '-p', f'config_path:={WS}/glim_config',
             '-p', 'auto_quit:=true', '-p', f'dump_path:={dump}'], log)

    if want('bag', gbag):
        print('[3/9] IMU + GLIM 궤적 -> glim_bag.npz', flush=True)
        import calib_sync as cs
        b = cs.load_bag(bag)
        a = np.loadtxt(os.path.join(dump, 'traj_imu.txt'))
        b['odom_t'], b['odom_p'], b['odom_q'] = a[:, 0], a[:, 1:4], a[:, 4:8]
        np.savez(gbag, **b)

    if want('map', gmap):
        print('[4/9] GLIM 궤적으로 라이다 맵', flush=True)
        from check_map import load_scans, to_world, voxel
        from loop_close import write_pcd
        b = dict(np.load(gbag))
        sc = [s for s in load_scans(bag, 3) if b['odom_t'][0] <= s[0][0] and s[0][-1] <= b['odom_t'][-1]]
        tt, pp = to_world(sc, b)
        pp, _ = voxel(pp, tt, 0.05)
        write_pcd(gmap, pp)
        print(f'   점 {len(pp):,}', flush=True)

    if want('sync', sync):
        print('[5/9] 사진-라이다 시간 맞추기', flush=True)
        run(['python3', os.path.join(GS, 'tools/calib_sync.py'), gbag, ses, '-o', sync, '--cam-t'] + cam_t, log)

    if want('dataset', os.path.join(data, 'transforms.json')):
        print('[6/9] 3DGS 데이터셋', flush=True)
        run(['python3', os.path.join(GS, 'tools/export_dataset.py'), gbag, ses, gmap, '-o', data, '--sync', sync,
             '--crop-bottom', crop], log)
        for f in ('transforms_sfm.json', 'transforms_before_sfm.json'):
            if os.path.exists(os.path.join(data, f)):
                os.remove(os.path.join(data, f))

    if want('sfm', os.path.join(data, 'transforms_sfm.json')):
        print('[7/9] 사진끼리 맞춰 자세 다듬기 (SfM)', flush=True)
        shutil.rmtree(os.path.join(data, 'sfm'), ignore_errors=True)
        if os.path.exists(os.path.join(data, 'transforms_before_sfm.json')):
            shutil.copy(os.path.join(data, 'transforms_before_sfm.json'), os.path.join(data, 'transforms.json'))
        run([VENV, os.path.join(GS, 'tools/sfm_refine.py'), data, '--step', 'all'], log, gpu_env())
        T = json.load(open(os.path.join(data, 'transforms_sfm.json')))
        json.dump(T, open(os.path.join(data, 'transforms.json'), 'w'), indent=1, ensure_ascii=False)

    trainer = os.environ.get('TRAINER', '3dgrut')
    train_done = os.path.join(runs, 'isaac', 'part_0.usdc') if trainer == '3dgrut' else os.path.join(runs, 'point_cloud.ply')
    if want('train', train_done):
        n = len(json.load(open(os.path.join(data, 'transforms.json')))['frames'])
        k = max(1, round(n / int(os.environ.get('CHUNK_PHOTOS', 350))))
        print(f'[8/9] 3DGS 학습 ({trainer}): 사진 {n}장, 구역 {k}개', flush=True)
        if trainer == '3dgrut':
            run(['python3', '-u', os.path.join(GS, 'tools/train_chunks_3dgrut.py'), data, '-o', runs, '--chunks', str(k)], log)
        else:
            run([VENV, '-u', os.path.join(GS, 'tools/train_chunks.py'), data, '-o', runs, '--chunks', str(k),
                 '--iters', str(args.iters), '--', '--pose-opt', '--sky', '100000', '--appearance'], log, gpu_env())

    if want('isaac', os.path.join(runs, 'isaac', 'scene_parts.usdc')):
        print('[9/9] Isaac Sim 장면', flush=True)
        iso = os.path.join(runs, 'isaac')
        os.makedirs(iso, exist_ok=True)
        run([VENV, os.path.join(GS, 'tools/export_isaac.py'), '--from-dataset', data, '-o', iso], log, gpu_env())
        if trainer != '3dgrut':      # gsplat: 구역별로 자기 구역 가우시안만, 투명도 0.05 초과만 part_<k>.ply (3DGRUT 는 train 단계가 part_<k>.usdc 를 만듦)
            code = f'''
    import json, numpy as np
    from plyfile import PlyData, PlyElement
    from scipy.spatial import cKDTree
    R={runs!r}
    C=np.array(json.load(open(R+'/chunks.json'))['centers']); tree=cKDTree(C)
    for k in range(len(C)):
        v=PlyData.read(f'{{R}}/chunk_{{k}}/run/point_cloud.ply')['vertex'].data
        ok=(tree.query(np.stack([v['x'],v['y']],1))[1]==k)&(1/(1+np.exp(-v['opacity']))>0.05)
        names=[n for n in v.dtype.names if not n.startswith('f_rest_')]
        w=np.empty(ok.sum(),dtype=[(n,v.dtype[n]) for n in names])
        for n in names: w[n]=v[n][ok]
        PlyData([PlyElement.describe(w,'vertex')]).write(f'{{R}}/isaac/part_{{k}}.ply')
    '''
            run([VENV, '-c', textwrap.dedent(code)], log)
        parts = 'part_*.usdc' if trainer == '3dgrut' else 'part_*.ply'
        run([ISAAC_PY, os.path.join(GS, 'tools/isaac_scene.py'), runs, os.path.join(iso, parts), 'scene_parts.usdc'], log)
    print(f'[pipeline] 끝 ({(time.time() - t0) / 60:.0f}분) -> {runs}/isaac/scene_parts.usdc', flush=True)


if __name__ == '__main__':
    main()

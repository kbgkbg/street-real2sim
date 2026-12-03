#!/usr/bin/env python3
"""디지털 트윈 검증: 실제 라이다 스캔 vs 트윈(Isaac Sim 충돌 기하)에서 같은 레이를 쏜 가상 라이다.

실제 녹화의 라이다 점마다, 그 순간의 센서 위치(GLIM 궤적)에서 같은 방향으로 Isaac Sim 장면의 충돌 기하
(라이다 메시 + 빈 곳 상자 + 바닥)에 레이를 쏴서, 가상 거리와 실제 거리를 레이 하나하나 비교한다.
= "로봇이 그 자리에서 트윈 안의 라이다로 본 세상이 실제와 얼마나 같은가".

1단계 rays  (시스템 python3, source env.sh): 녹화에서 스캔을 골라 레이(원점, 방향, 실제 거리)를 rays.npz 로
2단계 cast  (Isaac Sim python): 충돌 기하만 담은 장면에서 PhysX 로 레이 -> 가상 거리, sim.npz
3단계 report (gs/.venv): 거리 차 통계 + 그림

  python3 lidar_twin_check.py rays   <녹화> <glim_bag.npz> <출력 폴더> [--scans 40] [--points 4000]
  ~/env_isaacsim/bin/python lidar_twin_check.py cast <isaac 폴더> <출력 폴더>
  gs/.venv/bin/python lidar_twin_check.py report <출력 폴더>
  python3 lidar_twin_check.py figure <출력 폴더> [스캔 번호]   (그림, 시스템 matplotlib)

주의: 충돌 메시는 같은 녹화로 만든 것이라 '독립된 검증'이 아니라 트윈이 실제 측정을 얼마나 잘 재현하는지(메시 · 줄이기 · 메우기의
손실)를 잰다. 다른 날 다시 찍은 녹화로 rays 를 만들면 독립 검증이 된다.
"""
import os
import sys

import numpy as np

mode = sys.argv[1]

if mode == 'rays':
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument('mode'); ap.add_argument('bag'); ap.add_argument('glim_bag'); ap.add_argument('out')
    ap.add_argument('--scans', type=int, default=40)
    ap.add_argument('--points', type=int, default=4000)
    a = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import calib_sync as cs
    from check_map import T_IMU_LIDAR, load_scans
    b = dict(np.load(a.glim_bag))
    scans = [s for s in load_scans(a.bag, 1) if b['odom_t'][0] <= s[0][0] and s[0][-1] <= b['odom_t'][-1]]
    pick = np.linspace(0, len(scans) - 1, a.scans).astype(int)
    rng = np.random.default_rng(0)
    O, D, R, S, T = [], [], [], [], []
    for k, i in enumerate(pick):
        t, p = scans[i]
        sel = rng.choice(len(p), min(a.points, len(p)), replace=False)
        t, p = t[sel], p[sel]
        P = cs.interp_poses(t, b['odom_t'], b['odom_p'], b['odom_q'])
        ok = ~np.isnan(P[:, 0, 0])
        t, p, P = t[ok], p[ok], P[ok]
        o = np.einsum('nij,j->ni', P[:, :3, :3], T_IMU_LIDAR) + P[:, :3, 3]          # 라이다 원점 (월드)
        w = np.einsum('nij,nj->ni', P[:, :3, :3], p + T_IMU_LIDAR) + P[:, :3, 3]      # 실제 점 (월드)
        r = np.linalg.norm(w - o, axis=1)
        O.append(o); D.append((w - o) / r[:, None]); R.append(r); S.append(np.full(len(r), k)); T.append(t)
    os.makedirs(a.out, exist_ok=True)
    np.savez(os.path.join(a.out, 'rays.npz'), o=np.vstack(O), d=np.vstack(D), r=np.concatenate(R), scan=np.concatenate(S), t=np.concatenate(T))
    print(f'스캔 {len(pick)}개, 레이 {sum(len(r) for r in R):,} -> {a.out}/rays.npz')

elif mode == 'cast':
    iso, out = os.path.abspath(sys.argv[2]), os.path.abspath(sys.argv[3])
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    import carb
    import omni.timeline
    import omni.usd
    from omni.physx import get_physx_scene_query_interface
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    # 3DGS 는 빼고 충돌 기하만 (레이는 충돌만 본다, 2.7 GB 장면을 안 열어도 됨)
    path = os.path.join(out, '_collision_only.usda')
    st = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
    for f in ('collision.usda', 'collision_3dgs.usda'):
        if os.path.exists(os.path.join(iso, f)):
            st.GetRootLayer().subLayerPaths.append(os.path.join(iso, f))
    sc = UsdPhysics.Scene.Define(st, '/PhysicsScene'); sc.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); sc.CreateGravityMagnitudeAttr(9.81)
    st.GetRootLayer().Save()
    ctx = omni.usd.get_context(); ctx.open_stage(path)
    while ctx.get_stage_loading_status()[2] > 0:
        app.update()
    omni.timeline.get_timeline_interface().play()
    for _ in range(20):
        app.update()
    sq = get_physx_scene_query_interface()
    z = np.load(os.path.join(out, 'rays.npz'))
    o, d, r = z['o'], z['d'], z['r']
    sim = np.full(len(r), np.nan)
    who = np.zeros(len(r), np.int8)        # 0 없음, 1 라이다 메시, 2 메운 상자/바닥
    for i in range(len(r)):
        h = sq.raycast_closest(carb.Float3(*o[i].tolist()), carb.Float3(*d[i].tolist()), float(r[i]) + 5.0)
        if h['hit']:
            sim[i] = h['distance']
            who[i] = 1 if 'Lidar' in h['collision'] else 2
    np.savez(os.path.join(out, 'sim.npz'), sim=sim, who=who)
    print(f'레이 {len(r):,}, 맞음 {np.isfinite(sim).sum():,}', flush=True)
    app.close()

elif mode == 'report':
    out = sys.argv[2]
    z, s = np.load(os.path.join(out, 'rays.npz')), np.load(os.path.join(out, 'sim.npz'))
    r, sim, who = z['r'], s['sim'], s['who']
    hit = np.isfinite(sim)
    e = sim[hit] - r[hit]
    ae = np.abs(e)
    lines = [
        f'레이 {len(r):,} (스캔 {len(np.unique(z["scan"]))}개)',
        f'트윈에서 맞은 레이 {hit.mean() * 100:.1f}% (못 맞은 것: 트윈에 그 방향 기하가 없음)',
        f'거리 차 |가상 - 실제| 중앙값 {np.median(ae) * 100:.1f} cm, 75% {np.percentile(ae, 75) * 100:.1f} cm, 90% {np.percentile(ae, 90) * 100:.1f} cm',
        f'5 cm 안 {np.mean(ae < 0.05) * 100:.1f}%, 10 cm 안 {np.mean(ae < 0.10) * 100:.1f}%, 50 cm 넘게 틀림 {np.mean(ae > 0.5) * 100:.1f}%',
        f'가상이 더 짧음(트윈에 없는 게 가로막음) {np.mean(e < -0.5) * 100:.1f}%, 더 김(트윈에 구멍) {np.mean(e > 0.5) * 100:.1f}%',
        f'맞은 기하: 라이다 메시 {np.mean(who[hit] == 1) * 100:.0f}%, 메운 상자 · 바닥 {np.mean(who[hit] == 2) * 100:.0f}%',
    ]
    for rng_lo, rng_hi in ((0, 5), (5, 10), (10, 20), (20, 100)):
        m = hit & (r >= rng_lo) & (r < rng_hi)
        if m.sum():
            lines.append(f'  거리 {rng_lo}~{rng_hi} m: 레이 {m.sum():,}, 중앙값 {np.median(np.abs(sim[m] - r[m])) * 100:.1f} cm')
    print('\n'.join(lines))
    open(os.path.join(out, 'report.txt'), 'w').write('\n'.join(lines) + '\n')
    np.save(os.path.join(out, 'err.npy'), np.where(hit, sim - r, np.nan))

if mode == 'figure':
    # 그림: 왼쪽 스캔 하나를 위에서 (실제 점 회색, 트윈 가상 점을 오차로 색칠), 오른쪽 오차 분포
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    matplotlib.rcParams['font.family'] = 'NanumGothic'   # 한글 (시스템 python3 의 matplotlib 사용)
    matplotlib.rcParams['axes.unicode_minus'] = False
    out = sys.argv[2]; k = int(sys.argv[3]) if len(sys.argv) > 3 else 20
    z, s = np.load(os.path.join(out, 'rays.npz')), np.load(os.path.join(out, 'sim.npz'))
    o, d, r, sim, sc = z['o'], z['d'], z['r'], s['sim'], z['scan']
    m = (sc == k)
    real = o[m] + d[m] * r[m, None]
    hm = m & np.isfinite(sim)
    virt = o[hm] + d[hm] * sim[hm, None]
    err = np.abs(sim[hm] - r[hm])
    fig, ax = plt.subplots(1, 2, figsize=(14, 6.2), gridspec_kw={'width_ratios': [1.25, 1]})
    c0 = o[m].mean(0)
    h1 = ax[0].scatter(real[:, 0] - c0[0], real[:, 1] - c0[1], s=3, c='#b8bec6', label='실제 라이다 점')
    sc_ = ax[0].scatter(virt[:, 0] - c0[0], virt[:, 1] - c0[1], s=3, c=np.clip(err * 100, 0, 30), cmap='viridis_r', label='트윈 가상 라이다 점 (같은 레이)')
    ax[0].plot(0, 0, 'r^', ms=9); ax[0].annotate('센서', (0, 0), (6, 6), textcoords='offset points', color='r')
    lim = np.percentile(np.abs(real[:, :2] - c0[:2]), 97) * 1.1
    ax[0].set_aspect('equal'); ax[0].set_xlim(-lim, lim); ax[0].set_ylim(-lim, lim)
    ax[0].set_title(f'스캔 하나 (위에서, m): 가상 점 색 = 실제와 거리 차'); ax[0].legend(handles=[h1, sc_], loc='lower left', markerscale=4, fontsize=9)
    plt.colorbar(sc_, ax=ax[0], label='|가상 - 실제| (cm)', shrink=0.8)
    e = (sim - r)[np.isfinite(sim)] * 100
    ax[1].hist(np.clip(e, -60, 60), bins=121, color='#3b7dd8')
    ax[1].set_xlabel('가상 거리 - 실제 거리 (cm, ±60 에서 자름)'); ax[1].set_ylabel('레이 수')
    ae = np.abs(e)
    ax[1].set_title(f'레이 {len(r):,}개: 중앙값 {np.median(ae):.1f} cm, 10 cm 안 {np.mean(ae < 10) * 100:.0f}%')
    for a_ in ax:
        a_.grid(alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(out, 'twin_check.png'), dpi=110)
    print(os.path.join(out, 'twin_check.png'))

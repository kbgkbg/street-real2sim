#!/usr/bin/env python3
"""루프 보정: 걷다가 이미 지나간 곳을 다시 지나가면(어디서든) 그 두 장면을 맞춰서, 쌓인 오차를 경로 전체에 나눠 편다.

FAST-LIO 는 loop closure 가 없어서 오래 걸으면 오차가 쌓인다 (특히 높이: 동네 한 바퀴 218 m 에 +6 m).
출발점으로 돌아올 필요는 없다. 경로가 자기 자신과 겹치는 곳(교차로를 다시 지나감, 왕복, 한 바퀴)이면 다 쓴다.
한 번도 겹치지 않는 경로는 루프로는 못 고친다. 대신 아이패드 기압계 고도(앱 v5, relay_daemon 이 logs/altitude/ 에 저장)가
있으면 20 m 마다 높이 차를 기압계에 맞춘다. 둘 다 없으면 그대로 둔다.

1. 2 m 마다 키프레임: 앞뒤 2초 스캔을 모아 작은 지역 맵을 만든다.
2. 루프 후보: 경로로는 25 m 넘게 떨어졌는데 수평 위치는 6 m 안인 키프레임 쌍.
   높이는 믿지 않는다 (바로 그게 쌓이는 오차라서). 같은 높이/원래 높이 두 가지에서 ICP 를 시작해 본다.
3. ICP 가 잘 맞은 쌍만 루프로 쓴다 (겹침 60% 이상, 면 거리 중앙값 8 cm 이하).
4. 자세 그래프 최적화: 이웃 키프레임 사이는 FAST-LIO 움직임, 루프는 ICP 결과. 틀린 루프는 robust loss 로 약하게.
5. 모든 /Odometry 자세에 보정을 시간으로 보간해서 적용 -> bag.npz, 맵을 다시 쌓아 map.pcd.

사용 (ROS 환경의 시스템 python3):
  python3 loop_close.py <rosbag 폴더> -o <출력 폴더>
  다음: make_3dgs.sh <출력>/bag.npz <아이패드 세션> <출력>/map.pcd
"""
import argparse
import os
import sys
import time

import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as R, Slerp

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_sync as cs  # noqa: E402
from check_map import load_scans, misalignment, to_world, voxel  # noqa: E402

KF_STEP = 2.0        # m
KF_WINDOW = 2.0      # 초 (앞뒤)
LOOP_MIN_PATH = 25.0  # m: 경로로 이만큼은 떨어져야 '다시 온 것'
LOOP_MAX_XY = 6.0     # m
MIN_FIT = 0.6
MAX_MED = 0.08


# ---------------------------------------------------------------- 기하

def se3(rotvec, t):
    T = np.eye(4)
    T[:3, :3] = R.from_rotvec(rotvec).as_matrix()
    T[:3, 3] = t
    return T


def inv(T):
    Ti = np.eye(4)
    Ti[:3, :3] = T[:3, :3].T
    Ti[:3, 3] = -T[:3, :3].T @ T[:3, 3]
    return Ti


def log(T):
    return np.r_[R.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]


def gravity_up(bag):
    """FAST-LIO 세계 좌표에서 위쪽: 세계로 돌린 가속도 평균."""
    P = cs.interp_poses(bag['imu_t'], bag['odom_t'], bag['odom_p'], bag['odom_q'])
    ok = ~np.isnan(P[:, 0, 0])
    up = np.einsum('nij,nj->i', P[ok, :3, :3], bag['imu_a'][ok])
    return up / np.linalg.norm(up)


def normals(pts, k=10):
    _, j = cKDTree(pts).query(pts, k=k)
    nb = pts[j] - pts[j].mean(1, keepdims=True)
    w, v = np.linalg.eigh(np.einsum('nki,nkj->nij', nb, nb))
    return v[:, :, 0], w[:, 0] / np.maximum(w.sum(1), 1e-12)


def icp_plane(tgt, tgt_n, tree, src, T, iters=25, max_d=1.0):
    """점-면 ICP (6 자유도, 가우스-뉴턴). 반환 (T, 겹침 비율, 면 거리 중앙값)."""
    T = T.copy()
    for _ in range(iters):
        p = src @ T[:3, :3].T + T[:3, 3]
        d, j = tree.query(p, distance_upper_bound=max_d)
        ok = np.isfinite(d)
        if ok.sum() < 50:
            return T, 0.0, 1.0
        a, n, q = p[ok], tgt_n[j[ok]], tgt[j[ok]]
        r = np.einsum('ni,ni->n', a - q, n)
        J = np.c_[np.cross(a, n), n]
        w = 1.0 / np.maximum(1.0, np.abs(r) / 0.05)           # Huber
        H = (J * w[:, None]).T @ J + 1e-6 * np.eye(6)
        x = -np.linalg.solve(H, (J * w[:, None]).T @ r)
        T = se3(x[:3], x[3:]) @ T
        max_d = max(0.25, max_d * 0.75)
        if np.linalg.norm(x) < 1e-5:
            break
    p = src @ T[:3, :3].T + T[:3, 3]
    d, j = tree.query(p, distance_upper_bound=0.3)
    ok = np.isfinite(d)
    if ok.sum() < 50:
        return T, 0.0, 1.0
    r = np.abs(np.einsum('ni,ni->n', p[ok] - tgt[j[ok]], tgt_n[j[ok]]))
    return T, float(ok.mean()), float(np.median(r))


# ---------------------------------------------------------------- 키프레임

def keyframes(bag, scans):
    t, p = bag['odom_t'], bag['odom_p']
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]
    idx = [0]
    for i in range(1, len(t)):
        if s[i] - s[idx[-1]] >= KF_STEP:
            idx.append(i)
    kf_t = t[idx]
    kf_T = cs.interp_poses(kf_t, t, bag['odom_p'], bag['odom_q'])
    scan_t = np.array([sc[0][len(sc[0]) // 2] for sc in scans])
    clouds = []
    for k, (tk, Tk) in enumerate(zip(kf_t, kf_T)):
        near = [scans[i] for i in np.nonzero(np.abs(scan_t - tk) < KF_WINDOW)[0]]
        if not near:
            clouds.append(np.zeros((0, 3)))
            continue
        _, w = to_world(near, bag)
        loc = (w - Tk[:3, 3]) @ Tk[:3, :3]                    # 키프레임 body 좌표
        loc = loc[np.linalg.norm(loc, axis=1) < 30]
        clouds.append(voxel(loc, np.zeros(len(loc)), 0.15)[0])
    return kf_t, kf_T, s[idx], clouds


def find_loops(kf_T, kf_s, clouds, up, log_fn=print):
    pos = kf_T[:, :3, 3]
    horiz = pos - np.outer(pos @ up, up)
    tree = cKDTree(horiz)
    pairs = set()
    for j in range(len(pos)):
        for i in tree.query_ball_point(horiz[j], LOOP_MAX_XY):
            if i < j and kf_s[j] - kf_s[i] > LOOP_MIN_PATH:
                pairs.add((i, j))
    # 같은 장소 근처 쌍이 수백 개 나오므로, j 마다 수평으로 가장 가까운 i 하나만
    best = {}
    for i, j in pairs:
        dd = np.linalg.norm(horiz[i] - horiz[j])
        if j not in best or dd < best[j][1]:
            best[j] = (i, dd)
    cand = sorted((i, j) for j, (i, _) in best.items())
    if len(cand) > 300:                                   # 너무 많으면 고르게 줄인다
        cand = cand[::int(np.ceil(len(cand) / 300))]
    log_fn(f'[loop] 키프레임 {len(pos)}개, 루프 후보 {len(cand)}개 (수평 {LOOP_MAX_XY:.0f} m 안, 경로 {LOOP_MIN_PATH:.0f} m 넘게 떨어짐)')
    loops = []
    cache = {}
    for i, j in cand:
        if len(clouds[i]) < 300 or len(clouds[j]) < 300:
            continue
        if i not in cache:
            n, curv = normals(clouds[i])
            cache[i] = (clouds[i], n, cKDTree(clouds[i]))
        tgt, tn, tt = cache[i]
        Tij = inv(kf_T[i]) @ kf_T[j]                          # FAST-LIO 가 말하는 j 의 i 기준 자세
        # 높이 오차를 의심하므로 '세계 위쪽 성분'을 없앤 시작점도 해 본다
        dz = (kf_T[j][:3, 3] - kf_T[i][:3, 3]) @ up
        flat = Tij.copy()
        flat[:3, 3] -= kf_T[i][:3, :3].T @ (dz * up)
        best_r = None
        for T0 in (flat, Tij):
            T, fit, med = icp_plane(tgt, tn, tt, clouds[j], T0)
            if best_r is None or fit - 5 * med > best_r[1] - 5 * best_r[2]:
                best_r = (T, fit, med)
        T, fit, med = best_r
        if fit >= MIN_FIT and med <= MAX_MED:
            corr = log(inv(Tij) @ T)
            loops.append((i, j, T, fit, med))
            log_fn(f'  루프 {i:4d}-{j:4d}: 겹침 {100 * fit:.0f}%, 면 거리 {100 * med:.1f} cm, '
                   f'FAST-LIO 대비 이동 {np.linalg.norm(corr[3:]):.2f} m, 회전 {np.degrees(np.linalg.norm(corr[:3])):.1f}도')
    return loops


# ---------------------------------------------------------------- 기압 고도

ALT_SPAN = 10        # 키프레임 몇 개 떨어진 쌍끼리 높이 차를 맞출지 (2 m x 10 = 20 m)
ALT_SIGMA = 0.3      # m: 20 m 사이 기압 고도 차의 불확실성 (손 높이 흔들림, 바람 포함)


def load_altitude(alt_dir, wall_lo, wall_hi):
    """relay_daemon 이 남긴 logs/altitude/YYYYMMDD.csv 에서 [wall_lo, wall_hi] 범위.
    반환: (wall, alt, session) 배열. 앱이 중계를 다시 시작하면 상대 고도가 0 부터 다시 시작하므로 session 으로 나눈다."""
    import glob
    rows = []
    for f in sorted(glob.glob(os.path.join(alt_dir, '*.csv'))):
        try:
            a = np.loadtxt(f, delimiter=',', skiprows=1, ndmin=2)
        except ValueError:
            continue
        if len(a):
            rows.append(a)
    if not rows:
        return None
    a = np.vstack(rows)
    a = a[(a[:, 0] >= wall_lo - 5) & (a[:, 0] <= wall_hi + 5)]
    if len(a) < 10:
        return None
    a = a[np.argsort(a[:, 0])]
    up = a[:, 1]
    brk = np.r_[False, (np.diff(up) < 0) | (np.diff(up) > 10) | (np.diff(a[:, 0]) > 10)]
    return a[:, 0], a[:, 2], np.cumsum(brk)


def altitude_edges(kf_t, bag, alt):
    """같은 세션 안에서 ALT_SPAN 떨어진 키프레임 쌍마다 (i, j, 기압 고도 차)."""
    if alt is None:
        return []
    wall, h, ses = alt
    off = float(np.median(bag['imu_recv'] - bag['imu_t']))       # 라이다 시계 -> 벽시계
    kw = kf_t + off
    k_alt = np.full(len(kw), np.nan)
    k_ses = np.full(len(kw), -1)
    for sid in np.unique(ses):
        m = ses == sid
        w, hh = wall[m], h[m]
        inside = (kw >= w[0]) & (kw <= w[-1])
        near = np.abs(w[np.clip(np.searchsorted(w, kw), 0, len(w) - 1)] - kw) < 3
        ok = inside & near
        k_alt[ok] = np.interp(kw[ok], w, hh)
        k_ses[ok] = sid
    edges = []
    for i in range(len(kw) - ALT_SPAN):
        j = i + ALT_SPAN
        if k_ses[i] >= 0 and k_ses[i] == k_ses[j]:
            edges.append((i, j, k_alt[j] - k_alt[i]))
    return edges


# ---------------------------------------------------------------- 자세 그래프

def optimize(kf_T, kf_s, loops, alt_edges=(), up=None):
    n = len(kf_T)
    edges = []
    for k in range(n - 1):
        dist = max(kf_s[k + 1] - kf_s[k], 0.1)
        # FAST-LIO 움직임: 2 m 당 이동 2 cm, 회전 0.3도 정도의 불확실성
        edges.append((k, k + 1, inv(kf_T[k]) @ kf_T[k + 1], np.r_[[np.radians(0.15) * dist] * 3, [0.01 * dist] * 3], False))
    for i, j, T, fit, med in loops:
        edges.append((i, j, T, np.r_[[np.radians(0.5)] * 3, [0.05] * 3], True))
    x0 = np.concatenate([log(T) for T in kf_T[1:]])

    def poses(x):
        out = [kf_T[0]]
        for k in range(n - 1):
            v = x[6 * k:6 * k + 6]
            out.append(se3(v[:3], v[3:]))
        return out

    def resid(x):
        P = poses(x)
        r = []
        for i, j, Z, sig, _ in edges:
            r.append(log(inv(Z) @ inv(P[i]) @ P[j]) / sig)
        if alt_edges:
            r.append(np.array([((P[j][:3, 3] - P[i][:3, 3]) @ up - dh) / ALT_SIGMA for i, j, dh in alt_edges]))
        return np.concatenate(r)

    S = lil_matrix((6 * len(edges) + len(alt_edges), 6 * (n - 1)), dtype=int)
    for e, (i, j, *_r) in enumerate(edges):
        for k in (i, j):
            if k > 0:
                S[6 * e:6 * e + 6, 6 * (k - 1):6 * k] = 1
    for e, (i, j, _dh) in enumerate(alt_edges):
        for k in (i, j):
            if k > 0:
                S[6 * len(edges) + e, 6 * (k - 1) + 3:6 * k] = 1
    # 루프만 robust 하게: least_squares 의 loss 는 전체에 걸리므로, 루프 잔차를 미리 보고 많이 벗어난 루프는 뺀다
    res = least_squares(resid, x0, jac_sparsity=S, method='trf', loss='soft_l1', f_scale=3.0, max_nfev=50, x_scale='jac')
    P = poses(res.x)
    kept = []
    for e, (i, j, Z, sig, is_loop) in enumerate(edges):
        if is_loop:
            r = log(inv(Z) @ inv(P[i]) @ P[j]) / sig
            kept.append(float(np.linalg.norm(r)))
    return np.array(P), kept


def apply_correction(bag, kf_t, kf_T_old, kf_T_new):
    C = np.array([kf_T_new[k] @ inv(kf_T_old[k]) for k in range(len(kf_t))])
    t = np.clip(bag['odom_t'], kf_t[0], kf_t[-1])
    Cr = Slerp(kf_t, R.from_matrix(C[:, :3, :3]))(t)
    Ct = np.stack([np.interp(t, kf_t, C[:, k, 3]) for k in range(3)], 1)
    Rold = R.from_quat(bag['odom_q'])
    out = dict(bag)
    out['odom_q'] = (Cr * Rold).as_quat()
    out['odom_p'] = Cr.apply(bag['odom_p']) + Ct
    return out


def tidy(bag):
    """자세·IMU 를 시각 순으로, 같은 시각 중복은 하나만 (셀룰러로 순서가 바뀐 IMU 때문에 FAST-LIO 도 가끔 같은 시각을 낸다)."""
    out = dict(bag)
    for pre, keys in (('odom', ('odom_t', 'odom_p', 'odom_q')), ('imu', ('imu_t', 'imu_recv', 'imu_w', 'imu_a'))):
        t = bag[keys[0]]
        o = np.argsort(t, kind='stable')
        keep = np.r_[True, np.diff(t[o]) > 1e-6]
        for k in keys:
            if k in bag:
                out[k] = bag[k][o][keep]
    # 발산(초속 5 m 넘게 튐: 걸어서는 안 나옴)이나 5초 넘는 끊김이 있으면 그 1초 전까지만 쓴다
    t, q = out['odom_t'], out['odom_p']
    v = np.linalg.norm(np.diff(q, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)
    bad = np.nonzero((v > 5.0) | (np.diff(t) > 5.0))[0]
    if len(bad):
        t_cut = t[bad[0]] - (1.0 if v[bad[0]] > 5.0 else -0.05)
        print(f'[loop] {t_cut - t[0]:.0f}초 뒤는 버림 ({"발산" if v[bad[0]] > 5.0 else "긴 끊김"})')
        for pre, keys in (('odom', ('odom_t', 'odom_p', 'odom_q')), ('imu', ('imu_t', 'imu_recv', 'imu_w', 'imu_a'))):
            keep = out[keys[0]] < t_cut
            for k in keys:
                if k in out:
                    out[k] = out[k][keep]
    return out


def write_pcd(path, pts):
    with open(path, 'wb') as f:
        f.write(('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                 f'WIDTH {len(pts)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(pts)}\nDATA binary\n').encode())
        f.write(pts.astype(np.float32).tobytes())


def height_closure(bag, up, loops, kf_T):
    """루프 쌍의 높이 어긋남 (보정 전/후 비교용): 같은 장소인데 높이가 얼마나 다른가."""
    out = []
    for i, j, T, *_ in loops:
        world_j = kf_T[i] @ T                                 # ICP 가 말하는 j 의 진짜 자세 (i 기준)
        out.append(float((kf_T[j][:3, 3] - world_j[:3, 3]) @ up))
    return np.array(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--every', type=int, default=2, help='스캔 N 개 중 하나 (키프레임용)')
    ap.add_argument('--start', type=float, default=0, help='시험용: 앞 N 초 버림')
    ap.add_argument('--until', type=float, default=None, help='시험용: N 초까지만')
    ap.add_argument('--odom', default=None, help='자세를 이 bag.npz 에서 (예: arkit_odom.py 결과). 스캔은 rosbag 에서')
    ap.add_argument('--alt-dir', default=os.path.expanduser('~/livox_ws/logs/altitude'), help='relay_daemon 기압 고도 CSV 폴더')
    ap.add_argument('--no-loops', action='store_true', help='시험용: 루프는 안 쓰고 기압 고도만')
    ap.add_argument('--no-alt', action='store_true', help='기압 고도 안 씀')
    ap.add_argument('--no-map', action='store_true', help='map.pcd 다시 쌓기 생략')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    t0 = time.time()
    bag = tidy(cs.load_bag(args.odom if args.odom else args.bag))   # --odom: 자세만 다른 곳(arkit_odom.py)에서
    if args.start or args.until:
        t0b = bag['odom_t'][0]
        lo, hi = t0b + args.start, t0b + (args.until if args.until else 1e9)
        for keys in (('odom_t', 'odom_p', 'odom_q'), ('imu_t', 'imu_recv', 'imu_w', 'imu_a')):
            keep = (bag[keys[0]] >= lo) & (bag[keys[0]] <= hi)
            for k in keys:
                bag[k] = bag[k][keep]
    scans = [sc for sc in load_scans(args.bag, args.every) if bag['odom_t'][0] <= sc[0][0] and sc[0][-1] <= bag['odom_t'][-1]]
    up = gravity_up(bag)
    print(f'[loop] 자세 {len(bag["odom_t"])}개, 스캔 {len(scans)}개 ({time.time() - t0:.0f}초)')
    kf_t, kf_T, kf_s, clouds = keyframes(bag, scans)
    loops = [] if args.no_loops else find_loops(kf_T, kf_s, clouds, up)
    alt_edges = []
    if not args.no_alt:
        off = float(np.median(bag['imu_recv'] - bag['imu_t']))
        alt = load_altitude(args.alt_dir, kf_t[0] + off, kf_t[-1] + off)
        alt_edges = altitude_edges(kf_t, bag, alt)
        if alt_edges:
            dh_slam = np.array([(kf_T[j][:3, 3] - kf_T[i][:3, 3]) @ up for i, j, _ in alt_edges])
            dh_bar = np.array([d for *_ij, d in alt_edges])
            print(f'[loop] 기압 고도: {len(alt_edges)}개 구간 ({ALT_SPAN * KF_STEP:.0f} m 간격). '
                  f'FAST-LIO 와 차이 중앙 {np.median(np.abs(dh_slam - dh_bar)):.2f} m')
        else:
            print('[loop] 기압 고도 없음 (앱 v5 부터 기록)')
    if not loops and not alt_edges:
        print('[loop] 루프 0개: 같은 곳을 다시 지나간 구간이 없어서 고칠 근거가 없음. 그대로 저장.')
        new_bag = bag
    else:
        if not loops:
            print('[loop] 루프 0개: 기압 고도만으로 높이를 고침')
        before = height_closure(bag, up, loops, kf_T)
        kf_new, loop_res = optimize(kf_T, kf_s, loops, alt_edges, up)
        after = height_closure(bag, up, loops, kf_new)
        bad = sum(r > 10 for r in loop_res)
        if loops:
            print(f'[loop] 루프 {len(loops)}개 사용{f", 그중 {bad}개는 다른 루프와 안 맞아 약하게 반영" if bad else ""}')
            print(f'[loop] 같은 장소 높이 차: 보정 전 중앙 {np.median(np.abs(before)):.2f} m (최대 {np.abs(before).max():.2f}) '
                  f'-> 보정 후 {np.median(np.abs(after)):.2f} m (최대 {np.abs(after).max():.2f})')
        new_bag = apply_correction(bag, kf_t, kf_T, kf_new)
        d = new_bag['odom_p'] - bag['odom_p']
        print(f'[loop] 자세 수정량: 높이 최대 {np.abs(d @ up).max():.2f} m, 전체 최대 {np.linalg.norm(d, axis=1).max():.2f} m')
    np.savez(os.path.join(args.out, 'bag.npz'), **new_bag)
    if not args.no_map:
        sc = [x for x in load_scans(args.bag, 3) if bag['odom_t'][0] <= x[0][0] and x[0][-1] <= bag['odom_t'][-1]]
        tt, pp = to_world(sc, new_bag)
        for name, b in (('보정 전', bag), ('보정 후', new_bag)):
            t2, p2 = to_world(sc[::2], b)
            _, med, p90 = misalignment(t2, p2)
            if med is not None:
                print(f'[loop] 맵 어긋남 {name}: 중앙 {100 * med:.1f} cm, 90% {100 * p90:.1f} cm')
        pp, _ = voxel(pp, tt, 0.03)
        write_pcd(os.path.join(args.out, 'map.pcd'), pp)
    print(f'[loop] 완료 ({time.time() - t0:.0f}초) -> {args.out}/bag.npz' + ('' if args.no_map else ', map.pcd'))


if __name__ == '__main__':
    main()

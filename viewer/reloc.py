"""이어 찍기용 위치 찾기: 새로 시작한 FAST-LIO 의 처음 몇 초 스캔을 기존 맵에 맞춘다.

두 좌표계 모두 중력 정렬(z-위)이 되어 있으므로 찾을 것은 수평 위치, 높이, 방향(yaw)뿐이다.
1. 후보: 기존 경로 위 점(약 1 m 간격) x yaw 10도 간격. 각 후보에서 새 스캔 점이 기존 맵과 0.3 m 안에 몇 % 겹치는지 센다.
2. 점수 높은 후보 몇 개를 ICP 로 다듬고, 가장 잘 맞는 것을 고른다.
"""
import numpy as np
from scipy.spatial import cKDTree


def voxel(points, size):
    k = np.floor(points / size).astype(np.int64)
    _, i = np.unique(k, axis=0, return_index=True)
    return points[np.sort(i)]


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def feature_points(pts, k=12, planar=0.02):
    """평평한 면(바닥, 벽)이 아닌 점: 모서리, 물체, 창틀. 골목은 벽·바닥만 보면 180도 뒤집어도 맞으므로
    위치가 맞는지는 이런 점으로 판단한다."""
    if len(pts) < k + 1:
        return pts
    _, j = cKDTree(pts).query(pts, k=k)
    nb = pts[j] - pts[j].mean(1, keepdims=True)
    ev = np.linalg.eigvalsh(np.einsum('nki,nkj->nij', nb, nb))      # 오름차순
    curv = ev[:, 0] / np.maximum(ev.sum(1), 1e-12)
    return pts[curv > planar]


def icp(tree, ref, src, T, iters=30, max_d=1.0):
    """점-점 ICP (회전 전체 + 이동). T: 초기 4x4. 반환 (T, 0.2 m 안에 겹친 비율)."""
    T = T.copy()
    for it in range(iters):
        p = src @ T[:3, :3].T + T[:3, 3]
        d, j = tree.query(p, distance_upper_bound=max_d)
        ok = np.isfinite(d)
        if ok.sum() < 30:
            return T, 0.0
        a, b = p[ok], ref[j[ok]]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
        Rd = Vt.T @ D @ U.T
        step = np.eye(4)
        step[:3, :3], step[:3, 3] = Rd, cb - Rd @ ca
        T = step @ T
        max_d = max(0.3, max_d * 0.8)
    return T, score(tree, src, T)


def score(tree, pts, T, thr=0.2):
    d, _ = tree.query(pts @ T[:3, :3].T + T[:3, 3])
    return float(np.mean(d < thr))


def relocalize(map_pts, path_pts, scan_pts, candidates_step=1.0, yaw_step_deg=10, n_eval=800, top=6, seed=0):
    """map_pts: 기존 맵 (N,3). path_pts: 기존 경로 (M,3), 후보 위치. scan_pts: 새 좌표계 스캔 (원점 = 지금 라이다 위치).
    반환 dict(T=4x4 새->기존, fitness=0~1, coarse=후보 점수)."""
    rng = np.random.default_rng(seed)
    ref = voxel(map_pts, 0.1)
    tree = cKDTree(ref)
    src = voxel(scan_pts[np.linalg.norm(scan_pts[:, :2], axis=1) < 40], 0.2)
    if len(src) < 100:
        return {'T': None, 'fitness': 0.0, 'reason': f'스캔 점이 너무 적음 ({len(src)})'}
    feat = feature_points(src)
    if len(feat) < 150:          # 특징이 너무 적으면 전체 점으로
        feat = src
    ev = feat[rng.choice(len(feat), min(n_eval, len(feat)), replace=False)]
    cand = voxel(np.asarray(path_pts, float), candidates_step) if len(path_pts) else np.zeros((1, 3))
    yaws = np.radians(np.arange(0, 360, yaw_step_deg))
    rot = np.stack([ev @ yaw_matrix(y).T for y in yaws])           # (Y, n, 3)
    scores = np.zeros((len(cand), len(yaws)))
    for ci, c in enumerate(cand):
        d, _ = tree.query((rot + c).reshape(-1, 3), distance_upper_bound=0.3)
        scores[ci] = np.isfinite(d).reshape(len(yaws), -1).mean(1)
    order = np.argsort(scores, axis=None)[::-1][:top]
    results = []
    for flat in order:
        ci, yi = np.unravel_index(flat, scores.shape)
        T0 = np.eye(4)
        T0[:3, :3], T0[:3, 3] = yaw_matrix(yaws[yi]), cand[ci]
        T, _ = icp(tree, ref, src, T0)                     # 맞추기는 전체 점으로 (수렴이 좋다)
        results.append((T, score(tree, feat, T)))          # 점수는 특징 점으로
    results.sort(key=lambda r: -r[1])
    T, fit = results[0]
    # 애매함 검사: 비슷한 골목이 반복되면 다른 자리도 잘 맞는다. 2 m 또는 20도 넘게 떨어진 2등과의 차이를 본다.
    second = 0.0
    for T2, f2 in results[1:]:
        dyaw = np.degrees(np.arccos(np.clip((np.trace(T[:3, :3].T @ T2[:3, :3]) - 1) / 2, -1, 1)))
        if np.linalg.norm(T[:3, 3] - T2[:3, 3]) > 2.0 or dyaw > 20:
            second = f2
            break
    return {'T': T, 'fitness': fit, 'second': second, 'coarse': float(scores.max())}

#!/usr/bin/env python3
"""GLIM(또는 FAST-LIO) 맵을 아이패드 GPS 로 실제 위치(위도/경도)와 북쪽에 맞춘다.

라이다 맵은 cm 단위로 정확하지만 지구 위 어디에 어느 방향으로 놓였는지는 모른다. 아이패드 GPS 는 수 m 오차지만
수백 개를 평균하면 맵 전체의 위치(약 1~2 m)와 방향(약 1도 안)을 정할 수 있다.
1. GPS(벽시계)를 라이다 시계로 바꿔 같은 시각의 맵 위치와 짝짓는다 (녹화의 IMU 수신 시각으로 시계 차이를 구함).
2. 위도/경도를 동(E)/북(N) 미터로 바꾸고, 수평 회전 + 이동을 가중 최소제곱으로 맞춘다 (정확도 나쁜 점, 튀는 점은 약하게).
3. 결과: geo.json (맵 -> 동/북/위 변환, 맵 원점의 위도/경도, 맞춤 오차), track.kml (Google Earth 로 확인)

입력 GPS: relay_daemon 이 남긴 ~/livox_ws/logs/gps/*.csv 또는 촬영 세션의 gps.csv
사용: python3 gps_align.py <bag.npz 또는 rosbag> [--traj traj_imu.txt] [--gps-dir ~/livox_ws/logs/gps] -o <출력 폴더>
"""
import argparse
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_sync as cs  # noqa: E402

R_EARTH = 6378137.0


def load_gps(paths):
    rows = []
    for p in paths:
        with open(p) as f:
            head = f.readline().strip().split(',')
            for line in f:
                v = line.strip().split(',')
                if len(v) == len(head):
                    rows.append(dict(zip(head, map(float, v))))
    if not rows:
        return None
    wall = np.array([r['wall'] for r in rows])
    o = np.argsort(wall)
    g = {k: np.array([r[k] for r in rows])[o] for k in ('wall', 'lat', 'lon', 'h_acc')}
    g['alt'] = np.array([r.get('alt_ellipsoid', r.get('alt_msl', 0.0)) for r in rows])[o]
    keep = np.r_[True, np.diff(g['wall']) > 1e-3]
    return {k: v[keep] for k, v in g.items()}


def to_enu(lat, lon, lat0, lon0):
    e = np.radians(lon - lon0) * R_EARTH * np.cos(np.radians(lat0))
    n = np.radians(lat - lat0) * R_EARTH
    return np.c_[e, n]


def from_enu(e, n, lat0, lon0):
    return lat0 + np.degrees(n / R_EARTH), lon0 + np.degrees(e / (R_EARTH * np.cos(np.radians(lat0))))


def fit_2d(src, dst, w, iters=10, huber=5.0):
    """dst ~= R(yaw) src + t, 가중치 w, Huber 로 튀는 점 약하게. 반환 (yaw, t, 잔차)."""
    ww = w.copy()
    for _ in range(iters):
        ws = ww / ww.sum()
        cs_, cd = ws @ src, ws @ dst
        a, b = src - cs_, dst - cd
        H = (a * ws[:, None]).T @ b
        yaw = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        Rm = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
        t = cd - Rm @ cs_
        r = np.linalg.norm(src @ Rm.T + t - dst, axis=1)
        ww = w * np.where(r < huber, 1.0, huber / np.maximum(r, 1e-9))
    return yaw, t, r


def write_kml(path, lat, lon, name):
    coords = ' '.join(f'{b:.8f},{a:.8f},0' for a, b in zip(lat, lon))
    with open(path, 'w') as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document>'
                f'<Placemark><name>{name}</name><Style><LineStyle><color>ff00ffff</color><width>3</width></LineStyle></Style>'
                f'<LineString><tessellate>1</tessellate><coordinates>{coords}</coordinates></LineString></Placemark>'
                '</Document></kml>\n')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag', help='rosbag 또는 bag.npz (IMU 수신 시각으로 라이다 시계 <-> 벽시계)')
    ap.add_argument('--traj', default=None, help='GLIM traj_imu.txt (없으면 bag 의 /Odometry)')
    ap.add_argument('--gps', nargs='*', default=None, help='GPS CSV 파일들 (기본: --gps-dir 의 *.csv)')
    ap.add_argument('--gps-dir', default=os.path.expanduser('~/livox_ws/logs/gps'))
    ap.add_argument('--max-acc', type=float, default=15.0, help='수평 정확도가 이보다 나쁜 GPS 점은 버림 (m)')
    ap.add_argument('-o', '--out', required=True)
    args = ap.parse_args()
    bag = cs.load_bag(args.bag)
    off = float(np.median(bag['imu_recv'] - bag['imu_t']))          # 라이다 시계 + off = 벽시계
    if args.traj:
        a = np.loadtxt(args.traj)
        t, p = a[:, 0], a[:, 1:4]
    else:
        t, p = bag['odom_t'], bag['odom_p']
    gps = load_gps(args.gps if args.gps else sorted(glob.glob(os.path.join(args.gps_dir, '*.csv'))))
    if gps is None:
        sys.exit('GPS 기록 없음 (앱 v6 부터 기록)')
    tl = gps['wall'] - off
    ok = (tl >= t[0]) & (tl <= t[-1]) & (gps['h_acc'] > 0) & (gps['h_acc'] <= args.max_acc)
    if ok.sum() < 10:
        sys.exit(f'맵 시간대에 쓸 만한 GPS 점이 {ok.sum()}개뿐')
    src = np.stack([np.interp(tl[ok], t, p[:, k]) for k in range(2)], 1)
    lat0, lon0 = float(np.mean(gps['lat'][ok])), float(np.mean(gps['lon'][ok]))
    dst = to_enu(gps['lat'][ok], gps['lon'][ok], lat0, lon0)
    w = 1.0 / gps['h_acc'][ok] ** 2
    yaw, tt, r = fit_2d(src, dst, w)
    path_len = np.linalg.norm(np.diff(src, axis=0), axis=1).sum()
    # 불확실성: GPS 오차는 천천히 흘러서 점끼리 독립이 아니다 -> 60초 덩어리째 다시 뽑아(block bootstrap) 흩어짐을 본다
    rng = np.random.default_rng(0)
    blocks = np.array_split(np.arange(len(src)), max(2, len(src) // 60))
    yaws, ts_ = [], []
    for _ in range(200):
        pick = np.concatenate([blocks[i] for i in rng.integers(0, len(blocks), len(blocks))])
        y, tb, _ = fit_2d(src[pick], dst[pick], w[pick])
        yaws.append(np.degrees(np.angle(np.exp(1j * (y - yaw)))))
        ts_.append(tb)
    yaw_sigma = float(np.std(yaws))
    pos_sigma = float(np.sqrt(np.trace(np.cov(np.array(ts_).T))))
    origin_lat, origin_lon = from_enu(tt[0], tt[1], lat0, lon0)
    z_off = float(np.median(gps['alt'][ok] - np.interp(tl[ok], t, p[:, 2])))
    os.makedirs(args.out, exist_ok=True)
    T = np.eye(4)
    T[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
    T[:2, 3] = tt
    res = {
        'note': 'map(GLIM/FAST-LIO 세계) -> ENU(동,북,위; 원점 enu_origin). 맵 x 축이 동쪽에서 반시계로 yaw_deg 돈 방향',
        'enu_origin': {'lat': lat0, 'lon': lon0},
        'T_enu_map': T.tolist(), 'yaw_deg': float(np.degrees(yaw)), 'yaw_sigma_deg': yaw_sigma, 'origin_sigma_m': pos_sigma,
        'map_origin': {'lat': float(origin_lat), 'lon': float(origin_lon), 'alt_ellipsoid_approx': z_off},
        'gps_points': int(ok.sum()), 'residual_m': {'median': float(np.median(r)), 'p90': float(np.percentile(r, 90))},
        'clock_offset_s': off, 'path_m': float(path_len),
    }
    with open(os.path.join(args.out, 'geo.json'), 'w') as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
    e = p[:, :2] @ T[:2, :2].T + tt
    la, lo = from_enu(e[:, 0], e[:, 1], lat0, lon0)
    write_kml(os.path.join(args.out, 'track.kml'), la[::10], lo[::10], 'lidar track (GPS aligned)')
    print(f'GPS {ok.sum()}점 (정확도 중앙 {np.median(gps["h_acc"][ok]):.1f} m), 경로 {path_len:.0f} m')
    print(f'맵 방향: x 축이 동쪽에서 {np.degrees(yaw):.2f}도 (±{yaw_sigma:.2f}도), 맵 원점 {origin_lat:.7f}, {origin_lon:.7f} (±{pos_sigma:.1f} m)')
    print(f'맞춘 뒤 GPS 와 차이: 중앙 {np.median(r):.1f} m, 90% {np.percentile(r, 90):.1f} m -> {args.out}/geo.json, track.kml')


if __name__ == '__main__':
    main()

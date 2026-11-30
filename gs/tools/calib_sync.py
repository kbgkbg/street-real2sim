#!/usr/bin/env python3
"""아이패드 촬영 세션과 라이다 rosbag 맞추기: 시간 차이 + 카메라-라이다 외부 파라미터.

1. 시간 차이 (t_lidar = t_ipad + offset)
   - 대략: 아이패드 meta.json 의 (벽시계, uptime) 짝과 rosbag 의 (수신 벽시계, 라이다 시각) 차이
   - 정밀: 두 IMU 의 회전 속도 크기 |w| 를 상호상관 (회전 크기는 두 기기의 방향 차이와 무관)
2. 외부 파라미터 X = T_body_cam (FAST-LIO body(라이다 IMU) 좌표에서 본 ARKit 카메라)
   - ARKit 카메라 자세 C(t) 와 FAST-LIO 자세 P(t) 의 상대 운동으로 hand-eye (B X = X A) 풀이
   - ARKit 카메라 좌표계는 x 오른쪽, y 위, 카메라는 -z 를 봄 (OpenGL/nerfstudio 와 같음)

사용: python3 calib_sync.py <rosbag 폴더> <아이패드 세션 폴더> [-o sync.json]
ROS 환경(rosbag2_py)과 scipy 가 필요하다 (source ~/livox_ws/env.sh 후 시스템 python3).
"""
import argparse
import json
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp


# ---------------------------------------------------------------- 불러오기

def load_bag(bag_dir):
    """/livox/imu, /Odometry 를 읽는다. 시각은 초 (라이다 시계), recv 는 rosbag 수신 벽시계.
    .npz 를 주면 merge_segments.py 가 여러 구간을 합쳐 둔 것을 읽는다."""
    if str(bag_dir).endswith('.npz'):
        with np.load(bag_dir) as z:
            return {k: z[k] for k in z.files}
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/livox/imu', '/Odometry']))
    imu_t, imu_recv, imu_w, imu_a, od_t, od_p, od_q = [], [], [], [], [], [], []
    while reader.has_next():
        topic, data, recv_ns = reader.read_next()
        if topic == '/livox/imu':
            m = deserialize_message(data, Imu)
            imu_t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            imu_recv.append(recv_ns * 1e-9)
            w = m.angular_velocity
            imu_w.append([w.x, w.y, w.z])
            a = m.linear_acceleration
            imu_a.append([a.x, a.y, a.z])
        else:
            m = deserialize_message(data, Odometry)
            od_t.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            od_p.append([p.x, p.y, p.z])
            od_q.append([q.x, q.y, q.z, q.w])
    out = {
        'imu_t': np.array(imu_t), 'imu_recv': np.array(imu_recv), 'imu_w': np.array(imu_w), 'imu_a': np.array(imu_a),
        'odom_t': np.array(od_t), 'odom_p': np.array(od_p), 'odom_q': np.array(od_q),
    }
    # 셀룰러로 순서가 바뀐 IMU 때문에 시각이 뒤섞이거나 같은 시각이 두 번 나올 수 있다: 시각 순, 중복 제거
    for keys in (('imu_t', 'imu_recv', 'imu_w', 'imu_a'), ('odom_t', 'odom_p', 'odom_q')):
        t = out[keys[0]]
        if len(t) < 2:
            continue
        o = np.argsort(t, kind='stable')
        keep = np.r_[True, np.diff(t[o]) > 1e-6]
        for k in keys:
            out[k] = out[k][o][keep]
    return out


def load_ipad(session_dir):
    with open(os.path.join(session_dir, 'meta.json')) as f:
        meta = json.load(f)
    imu = np.loadtxt(os.path.join(session_dir, 'imu.csv'), delimiter=',', skiprows=1, ndmin=2)
    frames = []
    with open(os.path.join(session_dir, 'frames.jsonl')) as f:
        for line in f:
            if line.strip():
                frames.append(json.loads(line))
    return {
        'meta': meta, 'imu_t': imu[:, 0], 'imu_w': imu[:, 1:4], 'frames': frames,
        'cam_t': np.array([fr['t'] for fr in frames]),
        'cam_T': np.array([np.array(fr['T_world_cam']).reshape(4, 4) for fr in frames]),
    }


# ---------------------------------------------------------------- 시간 맞추기

def coarse_offset(bag, ipad_meta):
    """벽시계로 대략 맞춘 offset. 라이다->수신 지연의 바닥값(5% 분위)을 쓴다."""
    lidar_to_wall = np.percentile(bag['imu_recv'] - bag['imu_t'], 5)
    a = ipad_meta['start']
    ipad_to_wall = a['wall'] - a['uptime']
    return ipad_to_wall - lidar_to_wall


def refine_offset(t_l, w_l, t_i, w_i, coarse, search=3.0, rate=200.0):
    """|w| 상호상관으로 offset 을 다듬는다. (offset, 상관 최댓값, 겹친 구간 초) 반환."""
    m_l, m_i = np.linalg.norm(w_l, axis=1), np.linalg.norm(w_i, axis=1)
    lo, hi = max(t_l[0], t_i[0] + coarse - search), min(t_l[-1], t_i[-1] + coarse + search)
    if hi - lo < 2 * search + 5:
        raise ValueError(f'두 IMU 가 겹치는 시간이 너무 짧음 ({hi - lo:.1f}초). 대략 시간차 {coarse:.2f}초가 틀렸을 수 있음')
    grid = np.arange(lo + search, hi - search, 1.0 / rate)
    a = np.interp(grid, t_l, m_l)
    a = (a - a.mean()) / (a.std() + 1e-9)
    lags = np.arange(-search, search, 1.0 / rate)
    scores = np.empty(len(lags))
    for k, lag in enumerate(lags):
        b = np.interp(grid - coarse - lag, t_i, m_i)
        b = (b - b.mean()) / (b.std() + 1e-9)
        scores[k] = np.mean(a * b)
    k = int(np.argmax(scores))
    lag = lags[k]
    if 0 < k < len(lags) - 1:  # 포물선 보간으로 샘플 간격보다 촘촘하게
        y0, y1, y2 = scores[k - 1:k + 2]
        den = y0 - 2 * y1 + y2
        if den < 0:
            lag += 0.5 * (y0 - y2) / den / rate
    return coarse + lag, float(scores[k]), float(grid[-1] - grid[0])


def gyro_rotation(t_l, w_l, t_i, w_i, offset, min_rate=0.3):
    """시간 맞춘 두 IMU 회전 속도로 R (w_lidar = R w_ipad) 을 Kabsch 로 구한다."""
    wi = np.stack([np.interp(t_l - offset, t_i, w_i[:, k]) for k in range(3)], axis=1)
    ok = (t_l - offset > t_i[0]) & (t_l - offset < t_i[-1]) & (np.linalg.norm(w_l, axis=1) > min_rate)
    if ok.sum() < 50:
        return None, None
    R = kabsch(wi[ok], w_l[ok])
    res = np.linalg.norm(w_l[ok] - wi[ok] @ R.T, axis=1)
    return R, float(np.median(res))


def kabsch(src, dst, weights=None):
    """dst ~= R src 인 회전 R."""
    w = np.ones(len(src)) if weights is None else weights
    H = (src * w[:, None]).T @ dst
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    return Vt.T @ D @ U.T


# ---------------------------------------------------------------- 자세 보간, hand-eye

def interp_poses(t_query, t, p, q):
    """FAST-LIO 자세를 t_query 에서 보간한 4x4 배열. 범위 밖은 NaN."""
    ok = (t_query >= t[0]) & (t_query <= t[-1])
    out = np.full((len(t_query), 4, 4), np.nan)
    if not ok.any():
        return out
    slerp = Slerp(t, Rotation.from_quat(q))
    tq = t_query[ok]
    out[ok] = np.eye(4)
    out[ok, :3, :3] = slerp(tq).as_matrix()
    out[ok, :3, 3] = np.stack([np.interp(tq, t, p[:, k]) for k in range(3)], axis=1)
    return out


def hand_eye(C, P, step=3, min_angle=np.radians(5)):
    """C: ARKit 카메라 자세들, P: 같은 시각 FAST-LIO body 자세들 (둘 다 4x4, 같은 길이).
    C = W P X 를 만족하는 X = T_body_cam 를 구한다. 상대 운동 A = C_i^-1 C_j, B = P_i^-1 P_j 이면 B X = X A.
    """
    A, B = [], []
    n = len(C)
    for i in range(n):
        for j in (i + step, i + 2 * step):
            if j >= n:
                continue
            a = np.linalg.inv(C[i]) @ C[j]
            b = np.linalg.inv(P[i]) @ P[j]
            if np.linalg.norm(Rotation.from_matrix(b[:3, :3]).as_rotvec()) >= min_angle:
                A.append(a)
                B.append(b)
    if len(A) < 10:
        raise ValueError(f'회전이 충분한 상대 운동이 {len(A)}쌍뿐. 촬영 때 여러 방향으로 돌려야 함')
    A, B = np.array(A), np.array(B)
    ra = Rotation.from_matrix(A[:, :3, :3]).as_rotvec()
    rb = Rotation.from_matrix(B[:, :3, :3]).as_rotvec()
    # 회전축: rb = R_X ra
    Rx = kabsch(ra, rb, weights=np.linalg.norm(rb, axis=1))
    # 평행이동: (R_B - I) t_X = R_X t_A - t_B
    M = (B[:, :3, :3] - np.eye(3)).reshape(-1, 3)
    v = (A[:, :3, 3] @ Rx.T - B[:, :3, 3]).reshape(-1)
    tx, *_ = np.linalg.lstsq(M.reshape(-1, 3), v, rcond=None)
    X = np.eye(4)
    X[:3, :3], X[:3, 3] = Rx, tx
    rot_err = np.degrees(np.linalg.norm(rb - ra @ Rx.T, axis=1))
    return X, {'pairs': len(A), 'rot_err_deg_median': float(np.median(rot_err)),
               'trans_resid_m_median': float(np.median(np.abs(M @ tx - v)))}


# ---------------------------------------------------------------- 실행

def run(bag, ipad, cam_t=None):
    coarse = coarse_offset(bag, ipad['meta'])
    offset, peak, span = refine_offset(bag['imu_t'], bag['imu_w'], ipad['imu_t'], ipad['imu_w'], coarse)
    R_imu, gyro_res = gyro_rotation(bag['imu_t'], bag['imu_w'], ipad['imu_t'], ipad['imu_w'], offset)
    P = interp_poses(ipad['cam_t'] + offset, bag['odom_t'], bag['odom_p'], bag['odom_q'])
    ok = ~np.isnan(P[:, 0, 0])
    tracking_ok = np.array([fr.get('tracking') == 'normal' for fr in ipad['frames']])
    use = ok & tracking_ok
    X, he = hand_eye(ipad['cam_T'][use], P[use])
    he['hand_eye_t'] = X[:3, 3].tolist()
    if cam_t is not None:
        # 거의 곧게 걷기만 하면 움직임으로 위치(이동 성분)를 풀 단서가 부족하다: 실측값으로 바꾸고 회전만 hand-eye 결과를 쓴다
        X[:3, 3] = cam_t
        he['t_source'] = '실측 (--cam-t)'
    return {
        'offset': offset, 'coarse_offset': coarse, 'xcorr_peak': peak, 'xcorr_span_s': span,
        'R_lidarimu_ipadimu': None if R_imu is None else R_imu.tolist(), 'gyro_resid_rad_s': gyro_res,
        'T_body_cam': X.tolist(), 'hand_eye': he,
        'frames_total': len(ipad['frames']), 'frames_with_pose': int(ok.sum()), 'frames_used_for_hand_eye': int(use.sum()),
        'note': 't_lidar = t_ipad + offset. T_body_cam: FAST-LIO body 좌표의 ARKit 카메라 (OpenGL: -z 를 봄)',
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bag')
    ap.add_argument('session')
    ap.add_argument('-o', '--out', default=None, help='기본: <세션>/sync.json')
    ap.add_argument('--cam-t', type=float, nargs=3, default=None, metavar=('X', 'Y', 'Z'),
                    help='카메라 위치 실측값 (FAST-LIO body=라이다 IMU 좌표, m). 없으면 환경변수 CAM_T, 그것도 없으면 hand-eye 값')
    args = ap.parse_args()
    if args.cam_t is None and os.environ.get('CAM_T'):
        args.cam_t = [float(v) for v in os.environ['CAM_T'].split()]
    bag, ipad = load_bag(args.bag), load_ipad(args.session)
    print(f'rosbag: IMU {len(bag["imu_t"])}개, 자세 {len(bag["odom_t"])}개 / 아이패드: IMU {len(ipad["imu_t"])}개, 사진 {len(ipad["frames"])}장')
    res = run(bag, ipad, None if args.cam_t is None else np.array(args.cam_t, float))
    out = args.out or os.path.join(args.session, 'sync.json')
    with open(out, 'w') as f:
        json.dump(res, f, indent=2, ensure_ascii=False)
    t = np.array(res['T_body_cam'])
    print(f'시간차 {res["offset"]:.4f}초 (벽시계 추정 {res["coarse_offset"]:.3f}, 상관 {res["xcorr_peak"]:.3f}, {res["xcorr_span_s"]:.0f}초 구간)')
    print(f'카메라 위치 (body 기준) {np.round(t[:3, 3], 3)} m{" (실측값)" if "t_source" in res["hand_eye"] else ""}, '
          f'hand-eye 위치 {np.round(res["hand_eye"]["hand_eye_t"], 3)}, 회전 오차 중앙값 {res["hand_eye"]["rot_err_deg_median"]:.2f}도')
    if res['xcorr_peak'] < 0.6:
        print('경고: IMU 상관이 낮음. 촬영 시작 때 기기를 여러 방향으로 흔들었는지 확인', file=sys.stderr)
    print(f'-> {out}')


if __name__ == '__main__':
    main()

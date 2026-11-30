"""calib_sync 합성 데이터 시험: 정답 시간차/외부 파라미터를 되찾는지."""
import numpy as np
from scipy.spatial.transform import Rotation as R
import calib_sync as cs

rng = np.random.default_rng(1)
T_END, OFFSET, CLOCK_ERR = 90.0, 12345.678, 0.4
# 라이다 body 궤적: 여러 주파수 회전 + 걷기
def rotvec(t):
    return np.stack([0.6*np.sin(0.7*t)+0.3*np.sin(2.3*t+1), 0.5*np.sin(0.5*t+2)+0.2*np.sin(3.1*t), 1.2*np.sin(0.2*t)+0.3*np.sin(1.7*t+0.5)], -1)
def pos(t):
    return np.stack([0.8*t*0.1+np.sin(0.3*t), np.cos(0.25*t)*2, 0.1*np.sin(1.1*t)], -1)
def pose(t):
    T = np.repeat(np.eye(4)[None], len(t), 0); T[:, :3, :3] = R.from_rotvec(rotvec(t)).as_matrix(); T[:, :3, 3] = pos(t); return T
def omega_body(t, h=1e-4):
    Ra, Rb = R.from_rotvec(rotvec(t-h)), R.from_rotvec(rotvec(t+h))
    return (Ra.inv()*Rb).as_rotvec()/(2*h)

t_l = np.arange(0, T_END, 1/200); w_l = omega_body(t_l) + rng.normal(0, 0.01, (len(t_l), 3))
L2W = 1.7e9
recv = t_l + L2W + 0.03 + np.abs(rng.normal(0, 0.01, len(t_l)))
t_o = np.arange(0, T_END, 0.1); To = pose(t_o)
bag = {'imu_t': t_l, 'imu_recv': recv, 'imu_w': w_l, 'odom_t': t_o, 'odom_p': To[:, :3, 3], 'odom_q': R.from_matrix(To[:, :3, :3]).as_quat()}

R_BI = R.from_euler('xyz', [90, 0, 180], degrees=True).as_matrix()
t_i_l = np.arange(5, T_END-5, 1/100)                 # 라이다 시계로 본 아이패드 IMU 시각
w_i = omega_body(t_i_l) @ R_BI + rng.normal(0, 0.01, (len(t_i_l), 3))   # = R_BI^T w_B
X = np.eye(4); X[:3, :3] = R.from_euler('xyz', [-90, 2, 91], degrees=True).as_matrix(); X[:3, 3] = [0.05, -0.12, 0.08]
W = np.eye(4); W[:3, :3] = R.from_euler('z', 37, degrees=True).as_matrix(); W[:3, 3] = [3, -1, 0.5]
t_c_l = np.arange(6, T_END-6, 0.3)
C = W @ pose(t_c_l) @ X
C[:, :3, 3] += rng.normal(0, 0.005, (len(C), 3))
ipad = {'meta': {'start': {'uptime': 100.0, 'wall': 100.0 + (L2W + OFFSET + CLOCK_ERR)}},
        'imu_t': t_i_l - OFFSET, 'imu_w': w_i,
        'frames': [{'tracking': 'normal'}]*len(t_c_l), 'cam_t': t_c_l - OFFSET, 'cam_T': C}
# ipad 시각 = 라이다 시각 - OFFSET 이므로 t_lidar = t_ipad + OFFSET
res = cs.run(bag, ipad)
Xe = np.array(res['T_body_cam'])
dang = np.degrees(np.linalg.norm(R.from_matrix(Xe[:3, :3].T @ X[:3, :3]).as_rotvec()))
print(f"offset 오차 {1000*(res['offset']-OFFSET):.2f} ms (대략 추정 오차 {1000*(res['coarse_offset']-OFFSET):.0f} ms), 상관 {res['xcorr_peak']:.3f}")
print(f"X 회전 오차 {dang:.3f}도, 위치 오차 {1000*np.linalg.norm(Xe[:3,3]-X[:3,3]):.1f} mm, 쌍 {res['hand_eye']['pairs']}")
Ri = np.array(res['R_lidarimu_ipadimu']); print(f"IMU 회전 오차 {np.degrees(np.linalg.norm(R.from_matrix(Ri.T@R_BI).as_rotvec())):.3f}도")
assert abs(res['offset']-OFFSET) < 0.005 and dang < 0.5 and np.linalg.norm(Xe[:3,3]-X[:3,3]) < 0.02
print('OK')

#!/usr/bin/env python3
"""현장용 맵 서버: FAST-LIO 출력을 복셀로 줄여 HTTP 로 내보낸다 (아이패드 앱의 맵 탭이 본다).

- /cloud_registered (월드 좌표 스캔)를 받아 RES 크기 복셀 격자에 누적한다. 복셀마다 점 하나.
- /Odometry 로 현재 위치와 지나온 경로를 기록한다.
- HTTP (기본 0.0.0.0:8080)
    GET /                       뷰어 페이지 (index.html)
    GET /map?since=V            버전 V 이후 새로 생긴 복셀. int16 복셀 인덱스 xyz (6바이트/점)
                                헤더 X-Map-Version, X-Map-Res, X-Map-Total
    GET /state?path_since=N     현재 자세, 경로 추가분, 통계 (JSON)
"""
import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np

from reloc import relocalize
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, PointCloud2
from scipy.spatial.transform import Rotation as R
from sensor_msgs_py import point_cloud2

HERE = os.path.dirname(os.path.abspath(__file__))
KEY_OFF = 1 << 15  # int16 인덱스를 양수로 옮겨서 키 하나로 묶는다
PATH_STEP = 0.2    # 경로는 이만큼 움직일 때마다 한 점
DIVERGE_SPEED = 15.0  # m/s. 들고 걷는데 이보다 빠르면 SLAM 이 발산한 것


class MapStore:
    def __init__(self, res):
        self.res = res
        self.lock = threading.Lock()
        self.keys = set()
        self.chunks = []   # (version, int16 Nx3)
        self.version = 0
        self.total = 0
        self.pose = None   # [x, y, z, qx, qy, qz, qw]
        self.path = []     # [[x, y, z], ...]
        self.scans = 0
        self.last_scan_wall = None
        self.last_new = 0
        self.gravity_tilt_deg = None   # None: 아직 중력 방향을 재는 중
        self.epoch = int(time.time() * 1000) % 1_000_000_000   # 맵을 비울 때마다 바뀜 (뷰어가 보고 지운다)
        self.diverged = False          # 비정상 속도 = SLAM 발산
        self.resetting = False         # '새 맵' 요청 받음, run_field.sh 가 FAST-LIO 를 다시 띄우는 중
        self._last_pose_t = None
        self.hist = []                 # (시각, 맵 버전, 경로 길이): 발산 직전으로 되돌릴 때 쓴다
        self.div_t = None              # 발산을 처음 감지한 시각
        self.reloc_status = None       # 이어 찍기 상태 문구

    def add_scan(self, xyz):
        idx = np.floor(xyz / self.res).astype(np.int64)
        ok = np.all(np.abs(idx) < KEY_OFF - 1, axis=1)
        idx = idx[ok]
        keys = ((idx[:, 0] + KEY_OFF) << 32) | ((idx[:, 1] + KEY_OFF) << 16) | (idx[:, 2] + KEY_OFF)
        uniq, first = np.unique(keys, return_index=True)
        with self.lock:
            new_rows = [i for k, i in zip(uniq.tolist(), first.tolist()) if k not in self.keys]
            self.keys.update(keys[new_rows].tolist())
            self.scans += 1
            self.last_scan_wall = time.time()
            self.last_new = len(new_rows)
            if new_rows:
                self.version += 1
                self.chunks.append((self.version, idx[new_rows].astype(np.int16)))
                self.total += len(new_rows)

    def clear(self, keep=False):
        """keep=False: 전부 비움 (새 맵). keep=True: 이어 찍기 - 발산했으면 발산 1초 전 상태로 되돌리고 나머지는 남긴다."""
        with self.lock:
            if keep:
                if self.div_t is not None:
                    good = [h for h in self.hist if h[0] < self.div_t - 1.0]
                    ver, plen = (good[-1][1], good[-1][2]) if good else (0, 0)
                    self.chunks = [c for c in self.chunks if c[0] <= ver]
                    self.path = self.path[:plen]
                    self.keys = set()
                    for _, idx in self.chunks:
                        i = idx.astype(np.int64)
                        self.keys.update((((i[:, 0] + KEY_OFF) << 32) | ((i[:, 1] + KEY_OFF) << 16) | (i[:, 2] + KEY_OFF)).tolist())
                    self.total = sum(len(c) for _, c in self.chunks)
            else:
                self.keys = set()
                self.chunks = []
                self.total = 0
                self.path = []
            self.pose = None
            self.hist = []
            self.div_t = None
            self.reloc_status = None
            self.scans = 0
            self.last_scan_wall = None
            self.last_new = 0
            self.gravity_tilt_deg = None
            self.epoch += 1
            self.diverged = False
            self.resetting = False
            self._last_pose_t = None

    def set_pose(self, p, q):
        with self.lock:
            now = time.time()
            if self.pose is not None and self._last_pose_t is not None and now - self._last_pose_t > 0.05:
                speed = np.linalg.norm(np.subtract(p, self.pose[:3])) / (now - self._last_pose_t)
                if speed > DIVERGE_SPEED and not self.diverged:
                    self.diverged, self.div_t = True, now
            self._last_pose_t = now
            self.hist.append((now, self.version, len(self.path)))
            if len(self.hist) > 20000:
                self.hist = self.hist[-10000:]
            self.pose = [*p, *q]
            if not self.path or np.linalg.norm(np.subtract(p, self.path[-1])) >= PATH_STEP:
                self.path.append([round(v, 3) for v in p])

    def map_points(self):
        with self.lock:
            if not self.chunks:
                return np.zeros((0, 3)), np.array(self.path, float).reshape(-1, 3)
            idx = np.concatenate([c for _, c in self.chunks]).astype(np.float64)
            return (idx + 0.5) * self.res, np.array(self.path, float).reshape(-1, 3)

    def map_since(self, since):
        with self.lock:
            parts = [c for v, c in self.chunks if v > since]
            version, total = self.version, self.total
        data = np.concatenate(parts).tobytes() if parts else b''
        return data, version, total

    def state(self, path_since):
        with self.lock:
            return {
                'wall': time.time(),
                'pose': self.pose,
                'path': self.path[path_since:],
                'path_len': len(self.path),
                'scans': self.scans,
                'scan_age': None if self.last_scan_wall is None else round(time.time() - self.last_scan_wall, 2),
                'new_voxels_last_scan': self.last_new,
                'total': self.total,
                'version': self.version,
                'res': self.res,
                'gravity_tilt_deg': self.gravity_tilt_deg,
                'epoch': self.epoch,
                'diverged': self.diverged,
                'resetting': self.resetting,
                'reloc_status': self.reloc_status,
            }


def gravity_rotation(up):
    """세계 좌표에서 잰 '위' 방향(가속도 평균)을 +z 로 돌리는 최소 회전."""
    up = np.asarray(up, float) / np.linalg.norm(up)
    axis = np.cross(up, [0, 0, 1.0])
    s, c = np.linalg.norm(axis), up[2]
    if s < 1e-9:
        return R.identity() if c > 0 else R.from_rotvec([np.pi, 0, 0])
    return R.from_rotvec(axis / s * np.arctan2(s, c))


class MapNode(Node):
    """FAST-LIO 맵은 라이다가 켜질 때 자세 기준이라 기울어 있을 수 있다 (라이다 윗면이 앞을 보게 달면 90도 누움).
    처음 GRAV_SAMPLES 개 IMU 가속도를 FAST-LIO 자세로 세계 좌표에 옮겨 평균하면 '위' 방향이 나온다.
    움직이는 중이어도 평균하면 가속도는 상쇄되고 중력만 남는다. 정해질 때까지 스캔과 자세는 잠시 모아 둔다."""
    GRAV_SAMPLES = 600      # 200 Hz 로 3초
    GRAV_TIMEOUT = 8.0      # IMU 가 안 오면 이 시간 뒤 회전 없이 진행

    RELOC_SCANS = 20        # 2초 분량 스캔을 모아서 맞춘다
    RELOC_MIN_FIT = 0.5     # 새 스캔 점의 이 비율 이상이 기존 맵과 0.2 m 안에 겹쳐야 받아들인다
    RELOC_MARGIN = 0.15     # 다른 자리(2등)보다 이만큼 더 잘 맞아야 받아들인다 (반복되는 골목 대비)
    RELOC_MAX_SCANS = 80    # 못 찾으면 스캔을 계속 쌓아 최대 8초 분량으로 맞춘다 (걸을수록 특징이 늘어남)

    def __init__(self, store, align=True, seg_log=None, segment=None):
        self.seg_log = seg_log
        self.segment = segment     # 지금 구간 이름 (bags/<이름>, maps/<이름>.pcd)
        super().__init__('field_map_server')
        self.store = store
        self.align = align
        self.reset_state()
        self.create_subscription(PointCloud2, CLOUD_TOPIC, self.on_cloud, 10)
        self.create_subscription(Odometry, ODOM_TOPIC, self.on_odom, 10)
        self.create_subscription(Imu, '/livox/imu', self.on_imu, 200)

    def reset_state(self, resume=False):
        self.T = np.eye(4)        # 새 구간 좌표 -> 기존 맵 좌표 (이어 찍기)
        self.reloc = None
        if resume:
            m, path = self.store.map_points()
            self.reloc = {'map': m, 'path': path, 'buf': [], 'busy': False, 'result': None, 'tries': 0}
            self.store.reloc_status = '위치 찾는 중… 이미 찍은 곳에서 천천히 둘러보세요'
        self.rot = None if self.align else R.identity()
        self.q_last = None
        self.acc_sum, self.acc_n = np.zeros(3), 0
        self.pending = []
        self.t0 = None   # 첫 자세를 받은 시각 (IMU 가 안 올 때 기다리는 기준)

    def on_imu(self, msg):
        if self.rot is not None or self.q_last is None:
            return
        a = msg.linear_acceleration
        self.acc_sum += R.from_quat(self.q_last).apply([a.x, a.y, a.z])
        self.acc_n += 1
        if self.acc_n >= self.GRAV_SAMPLES:
            self.fix(gravity_rotation(self.acc_sum))

    def log_segment(self, **kw):
        if self.seg_log:
            with open(self.seg_log, 'a') as f:
                f.write(json.dumps(dict(wall=time.time(), segment=self.segment, epoch=self.store.epoch, **kw)) + '\n')

    def fix(self, rot):
        self.rot = rot
        # 구간마다 맵 좌표 = T @ rot @ FAST-LIO 좌표. 3DGS 에서 구간을 합칠 때 merge_segments.py 가 이 기록을 쓴다
        self.log_segment(kind='gravity', gravity_rot=rot.as_matrix().tolist(), resume=self.reloc is not None)
        tilt = np.degrees(np.linalg.norm(rot.as_rotvec()))
        self.get_logger().info(f'중력 정렬: 맵을 {tilt:.1f}도 돌려서 세움')
        self.store.gravity_tilt_deg = round(float(tilt), 1)
        for kind, data in self.pending:
            self.apply(kind, data)
        self.pending = []

    def apply(self, kind, data):
        if self.reloc is not None:
            self.check_reloc()
        if kind == 'cloud':
            pts = self.rot.apply(data)
            if self.reloc is not None:
                self.reloc['buf'].append(pts)
                self.start_reloc()
            else:
                self.store.add_scan(pts @ self.T[:3, :3].T + self.T[:3, 3])
        elif self.reloc is None:
            p, q = data
            Rt = R.from_matrix(self.T[:3, :3])
            self.store.set_pose((self.T[:3, :3] @ self.rot.apply(p) + self.T[:3, 3]).tolist(),
                                (Rt * self.rot * R.from_quat(q)).as_quat().tolist())

    def start_reloc(self):
        r = self.reloc
        if r['busy'] or len(r['buf']) < max(self.RELOC_SCANS, r.get('next_at', 0)):
            return
        r['busy'] = True
        scan = np.vstack(r['buf'][-self.RELOC_MAX_SCANS:])

        def work():
            try:
                r['result'] = relocalize(r['map'], r['path'], scan)
            except Exception as e:  # noqa: BLE001
                r['result'] = {'T': None, 'fitness': 0.0, 'reason': str(e)}
        threading.Thread(target=work, daemon=True).start()

    def check_reloc(self):
        r = self.reloc
        res = r['result']
        if res is None:
            return
        r['result'], r['busy'] = None, False
        r['tries'] += 1
        fit = res['fitness']
        second = res.get('second', 0.0)
        if res['T'] is not None and fit >= self.RELOC_MIN_FIT and fit - second >= self.RELOC_MARGIN:
            self.T = res['T']
            buf = r['buf']
            self.reloc = None
            self.store.reloc_status = f'위치 찾음 (일치 {fit:.0%}), 이어서 매핑'
            self.get_logger().info(f'이어 찍기: 위치 찾음, 일치 {fit:.2f}, 시도 {r["tries"]}')
            for pts in buf:
                self.store.add_scan(pts @ self.T[:3, :3].T + self.T[:3, 3])
            self.log_segment(kind='resume', fitness=fit, T_old_from_new_gravity=self.T.tolist(),
                             gravity_rot=self.rot.as_matrix().tolist())
        else:
            if res.get('reason'):
                why = res['reason']
            elif fit >= self.RELOC_MIN_FIT:
                why = f'비슷한 곳이 여러 군데 (일치 {fit:.0%} vs {second:.0%})'
            else:
                why = f'일치 {fit:.0%}'
            self.store.reloc_status = f'아직 못 찾음 ({why}, {r["tries"]}번째) - 천천히 걸으며 둘러보세요'
            # 새 구간 FAST-LIO 맵은 그 자체로 정확하니 스캔을 버리지 않고 쌓아 둔다 (최대 RELOC_MAX_SCANS 개)
            r['buf'] = r['buf'][-self.RELOC_MAX_SCANS:]
            r['next_at'] = len(r['buf']) + self.RELOC_SCANS // 2

    def push(self, kind, data):
        if self.t0 is None:
            self.t0 = time.time()
        if self.rot is None and time.time() - self.t0 > self.GRAV_TIMEOUT and self.acc_n == 0:
            self.get_logger().warn('/livox/imu 가 없어 중력 정렬 없이 진행')
            self.fix(R.identity())
        if self.rot is None:
            self.pending.append((kind, data))
        else:
            self.apply(kind, data)

    def on_cloud(self, msg):
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        if len(xyz):
            self.push('cloud', xyz.astype(np.float64))

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.q_last = [q.x, q.y, q.z, q.w]
        self.push('pose', ([p.x, p.y, p.z], self.q_last))


def make_handler(store, node_ref, reset_file):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, body, ctype, headers=None):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Expose-Headers', 'X-Map-Version, X-Map-Res, X-Map-Total, X-Map-Epoch')
            for k, v in (headers or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            url = urlparse(self.path)
            try:
                if url.path in ('/reset', '/resume'):   # 뷰어 '새 맵' / '이어 찍기' -> run_field.sh 에 요청
                    if not reset_file:
                        return self.send(503, 'run_field.sh 로 실행할 때만 됩니다'.encode(), 'text/plain; charset=utf-8')
                    with open(reset_file, 'w') as f:
                        f.write('resume' if url.path == '/resume' else 'new')
                    store.resetting = True
                    self.send(200, b'ok', 'text/plain')
                elif url.path == '/clear':    # run_field.sh 가 옛 FAST-LIO 를 끈 뒤 부른다
                    qs = parse_qs(url.query)
                    resume = qs.get('mode', [''])[0] == 'resume'
                    if node_ref and qs.get('segment'):
                        node_ref[0].segment = qs['segment'][0]
                    store.clear(keep=resume)
                    if node_ref:
                        node_ref[0].reset_state(resume=resume)
                    self.send(200, b'ok', 'text/plain')
                else:
                    self.send(404, b'not found', 'text/plain')
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            url = urlparse(self.path)
            q = parse_qs(url.query)
            try:
                if url.path in ('/', '/index.html'):
                    with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                        self.send(200, f.read(), 'text/html; charset=utf-8')
                elif url.path == '/map':
                    data, version, total = store.map_since(int(q.get('since', ['0'])[0]))
                    self.send(200, data, 'application/octet-stream',
                              {'X-Map-Version': str(version), 'X-Map-Res': str(store.res), 'X-Map-Total': str(total), 'X-Map-Epoch': str(store.epoch)})
                elif url.path == '/state':
                    body = json.dumps(store.state(int(q.get('path_since', ['0'])[0]))).encode()
                    self.send(200, body, 'application/json')
                else:
                    self.send(404, b'not found', 'text/plain')
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


CLOUD_TOPIC, ODOM_TOPIC = '/cloud_registered', '/Odometry'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--res', type=float, default=0.15, help='복셀 크기 (m)')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--reset-file', default=None, help="'새 맵' 요청을 쓸 파일 (run_field.sh 가 지켜봄)")
    ap.add_argument('--segment', default=None, help='첫 구간 이름 (run_field.sh 가 넘김)')
    ap.add_argument('--cloud-topic', default='/cloud_registered', help='월드 좌표 스캔 (GLIM: /glim_ros/aligned_points_corrected)')
    ap.add_argument('--odom-topic', default='/Odometry', help='자세 (GLIM: /glim_ros/odom_corrected)')
    ap.add_argument('--no-gravity', action='store_true', help='중력 정렬 끄기 (FAST-LIO 좌표 그대로)')
    args, ros_args = ap.parse_known_args()
    global CLOUD_TOPIC, ODOM_TOPIC
    CLOUD_TOPIC, ODOM_TOPIC = args.cloud_topic, args.odom_topic

    store = MapStore(args.res)
    node_ref = []
    server = ThreadingHTTPServer((args.host, args.port), make_handler(store, node_ref, args.reset_file))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f'[map] http://{args.host}:{args.port}/ 복셀 {args.res} m', flush=True)

    rclpy.init(args=ros_args)
    seg_log = os.path.join(os.path.dirname(args.reset_file), 'segments.jsonl') if args.reset_file else None
    node = MapNode(store, align=not args.no_gravity, seg_log=seg_log, segment=args.segment)
    node_ref.append(node)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

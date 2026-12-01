#!/usr/bin/env python3
"""오프라인 시험: 골목을 걷다가 SLAM 이 확 튀었을 때, 되돌리기 + 이어 찍기로 다시 잡히는지.

합성 골목(폭 4 m, 길이 60 m, 양쪽 벽에 창문·문·기둥·화분 등 불규칙한 물체)을 걷는다.
1. 0 -> 30 m 를 걸으며 맵을 쌓는다 (FAST-LIO 출력 흉내: 세계 좌표 스캔 + 자세).
2. 30 m 에서 SLAM 이 튄다: 자세가 초속 수백 m 로 날아가고 틀어진 스캔이 3초 동안 쌓인다.
3. 사용자가 12 m 지점으로 되돌아와서 '이어 찍기'. 새 FAST-LIO 좌표계는 그 자리, 그 방향(뒤돌아봄)이 원점.
4. 새 좌표계로 스캔을 넣으며 위치를 찾는지, 찾은 뒤 맵이 정답 위치에 이어지는지 본다.
사용: source env.sh; python3 test_resume.py
"""
import os
import sys
import time

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_server as ms  # noqa: E402


class Clock:  # 맵 서버가 보는 시각을 시험이 정한다
    t = 1000.0

    def time(self):
        return self.t


def make_alley(rng, length=60.0, width=4.0):
    pts = []

    def box(c, size, n):
        pts.append(c + (rng.random((n, 3)) - 0.5) * size)
    for x in np.arange(-5, length, 0.1):                     # 바닥, 양쪽 벽
        pts.append(np.c_[np.full(40, x), rng.uniform(-width / 2, width / 2, 40), np.zeros(40)])
        for side in (-1, 1):
            pts.append(np.c_[np.full(30, x), np.full(30, side * width / 2), rng.uniform(0, 6, 30)])
    for _ in range(90):                                       # 불규칙한 물체 (창틀, 기둥, 화분, 에어컨 실외기...)
        side = rng.choice([-1, 1])
        x = rng.uniform(-5, length)
        size = rng.uniform([0.2, 0.2, 0.2], [1.5, 0.8, 2.0])
        c = np.array([x, side * (width / 2 - size[1] / 2), rng.uniform(0, 5)])
        box(c, size, 400)
    return np.vstack(pts)


def scan(alley, T_world_body, rng, rmax=25.0, n=6000):
    """라이다 위치에서 rmax 안의 점 (가림은 무시). body 좌표에서 정면 38도 원뿔은 안 보임 (앞으로 눕혀 단 Mid-360)."""
    p = alley[np.linalg.norm(alley - T_world_body[:3, 3], axis=1) < rmax]
    body = (p - T_world_body[:3, 3]) @ T_world_body[:3, :3]
    ang = np.degrees(np.arccos(np.clip(body[:, 0] / np.linalg.norm(body, axis=1), -1, 1)))
    p = p[(ang > 38) & (ang < 97)]
    return p[rng.choice(len(p), min(n, len(p)), replace=False)] + rng.normal(0, 0.02, (min(n, len(p)), 3))


def pose(x, y, yaw):
    T = np.eye(4)
    T[:3, :3] = R.from_euler('z', yaw).as_matrix()
    T[:3, 3] = [x, y, 1.3]
    return T


def main():
    rng = np.random.default_rng(7)
    clock = Clock()
    ms.time = clock                       # map_server 의 time.time() 을 가짜 시계로
    alley = make_alley(rng)
    rclpy.init()
    store = ms.MapStore(0.15)
    node = ms.MapNode(store, align=False)

    def feed(T_fastlio, cloud_fastlio):
        clock.t += 0.1
        node.push('cloud', cloud_fastlio)
        node.push('pose', (T_fastlio[:3, 3].tolist(), R.from_matrix(T_fastlio[:3, :3]).as_quat().tolist()))

    # 1. 0 -> 30 m 정상 매핑 (FAST-LIO 좌표 = 세계 좌표)
    for x in np.arange(0, 30, 0.1):
        T = pose(x, 0.3 * np.sin(x / 5), 0.05 * np.sin(x / 3))
        feed(T, scan(alley, T, rng))
    good_total = store.total
    print(f'1. 30 m 매핑: 복셀 {store.total}, 경로 {len(store.path)}점')

    # 2. 튐: 3초 동안 자세가 날아가고 스캔도 틀어진 좌표로 쌓임
    T = pose(30, 0, 0)
    for k in range(30):
        Tbad = T.copy()
        Tbad[:3, 3] += [k * 30.0, -k * 20.0, k * 10.0]
        Tbad[:3, :3] = R.from_euler('xyz', [k * 0.2, k * 0.1, k * 0.3]).as_matrix()
        feed(Tbad, scan(alley, T, rng) @ Tbad[:3, :3].T + Tbad[:3, 3] - T[:3, 3])
    print(f'2. 튐: 발산 감지 {store.diverged}, 복셀 {store.total} (+{store.total - good_total} 쓰레기)')
    assert store.diverged

    # 3. 12 m 지점으로 돌아와 뒤돌아본 채 '이어 찍기'
    store.clear(keep=True)
    node.reset_state(resume=True)
    far = np.linalg.norm(ms.np.array(store.map_points()[0]), axis=1).max()
    print(f'3. 되돌린 뒤: 복셀 {store.total}, 경로 {len(store.path)}점, 맵에서 가장 먼 점 {far:.0f} m (튄 쓰레기 남았는지)')
    assert far < 70

    T_start = pose(12.0, 0.6, np.radians(170))               # 새 FAST-LIO 원점 = 여기 (세계 기준 정답)
    found_at = None
    for k in range(120):                                     # 천천히 걸으며 둘러봄 (12 m -> 6 m, 고개 좌우)
        T_world = pose(12.0 - k * 0.05, 0.6 - 0.002 * k, np.radians(170 + 25 * np.sin(k / 8)))
        T_new = np.linalg.inv(T_start) @ T_world                # 새 FAST-LIO 좌표의 자세
        cloud_new = (scan(alley, T_world, rng) - T_start[:3, 3]) @ T_start[:3, :3]
        feed(T_new, cloud_new)
        for _ in range(100):                                 # 위치 찾기 스레드 기다림 (실제로는 계속 스캔이 들어옴)
            if not (node.reloc and node.reloc['busy']):
                break
            time.sleep(0.05)
        if node.reloc is None and found_at is None:
            found_at = k
    print(f'4. 상태: {store.reloc_status} (스캔 {found_at}개째에 찾음)')
    assert found_at is not None
    E = np.linalg.inv(T_start) @ node.T
    err_p = np.linalg.norm(E[:3, 3])
    err_r = np.degrees(np.linalg.norm(R.from_matrix(E[:3, :3]).as_rotvec()))
    pose_now = np.array(store.pose[:3])
    print(f'   찾은 변환 오차: 위치 {100 * err_p:.1f} cm, 회전 {err_r:.2f}도. 현재 위치 {pose_now.round(2)} (정답 {T_world[:3, 3].round(2)})')
    assert err_p < 0.1 and err_r < 1.0
    print('OK')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

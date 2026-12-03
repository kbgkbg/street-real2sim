#!/usr/bin/env python3
"""README 시스템 구성도 그림 (docs/img/system.png). 시스템 python3 의 matplotlib + 나눔 글꼴.

사용: python3 tools/draw_system_diagram.py
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch  # noqa: E402

matplotlib.rcParams['font.family'] = 'NanumBarunGothic'
INK, SUB = '#1f2a33', '#5b6770'
FIELD = ('#eaf2fc', '#3b7dd8')     # 현장
HOME = ('#e9f6ee', '#2e9d5b')      # 집 실시간
OFF = ('#fdf1e5', '#e07b24')       # 집 녹화 후

fig = plt.figure(figsize=(16, 9.2), dpi=110)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 100); ax.set_ylim(0, 57.5); ax.axis('off')


def group(x0, y0, x1, y1, col, title):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle='round,pad=0,rounding_size=1.6',
                                fc=col[0], ec=col[1], lw=1.6, alpha=0.9))
    ax.text(x0 + 1.4, y1 - 1.6, title, color=col[1], fontsize=15, fontweight='bold', va='top')


def box(x0, y0, x1, y1, col, title, lines=(), size=13):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle='round,pad=0,rounding_size=1.0',
                                fc='white', ec=col[1], lw=1.4))
    cx = (x0 + x1) / 2
    if lines:
        ax.text(cx, y1 - 1.5, title, ha='center', va='top', fontsize=size, fontweight='bold', color=INK)
        ax.text(cx, y1 - 1.5 - 2.9, '\n'.join(lines), ha='center', va='top', fontsize=size - 2.5, color=SUB, linespacing=1.55)
    else:
        ax.text(cx, (y0 + y1) / 2, title, ha='center', va='center', fontsize=size, fontweight='bold', color=INK, linespacing=1.4)


def arrow(p, q, col, label=None, lpos=None, rad=0.0, ls='-', fs=11):
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle='-|>', mutation_scale=16, lw=1.6, color=col,
                                 connectionstyle=f'arc3,rad={rad}', linestyle=ls, shrinkA=2, shrinkB=2))
    if label:
        x, y = lpos or ((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + 1.2)
        ax.text(x, y, label, ha='center', va='center', fontsize=fs, color=col, fontweight='bold',
                bbox=dict(fc='white', ec='none', pad=1.2, alpha=0.85))


# ---- 현장
group(1, 23, 33, 55.5, FIELD, '현장')
box(3, 36, 12.5, 46, FIELD, 'Mid-360s\n라이다', size=13.5)
box(18, 25, 31.5, 51, FIELD, '아이패드 앱', ['LivoxRelay', '', '· 라이다 패킷 중계', '· 사진 · ARKit · IMU', '· 기압계 · GPS', '· 맵 탭 (실시간 맵)'])
arrow((12.5, 43), (18, 43), FIELD[1], '점 · IMU', (15.25, 45.3), fs=10)
arrow((18, 39), (12.5, 39), FIELD[1], '명령', (15.25, 36.8), fs=10)
ax.text(15.25, 48.5, '이더넷', ha='center', fontsize=10.5, color=SUB, fontweight='bold')

# ---- 집 (실시간)
group(39, 23, 99, 55.5, HOME, '집 워크스테이션 (실시간)')
box(41, 40, 54, 50.5, HOME, 'relay_daemon', ['가짜 라이다', '시각 다시 찍기'])
box(58.5, 40, 72, 50.5, HOME, 'livox_ros_driver2', ['수정 없음'])
box(76.5, 40, 97, 50.5, HOME, 'GLIM 실시간 SLAM', ['PointCloud2 로 바꿔 입력', 'GPU'])
box(76.5, 29, 97, 36.5, HOME, 'map_server', ['새 복셀만 전송 (점당 6 B)'])
box(58.5, 29, 72, 36.5, HOME, 'rosbag 녹화', ['원본 그대로'])
arrow((54, 45.2), (58.5, 45.2), HOME[1])
arrow((72, 45.2), (76.5, 45.2), HOME[1])
arrow((65.25, 40), (65.25, 36.5), HOME[1])
arrow((86.75, 40), (86.75, 36.5), HOME[1])
ax.text(88, 38.25, '궤적 · 맵', fontsize=10, color=HOME[1], fontweight='bold', va='center')
ax.plot([86.75, 86.75, 41], [29, 26.5, 26.5], color='#7a4fd0', lw=1.6)

# ---- 셀룰러
arrow((31.5, 46.5), (41, 46.5), '#7a4fd0', '5G + Tailscale\n원본 UDP 패킷', (36.2, 50.6), fs=10.5)
arrow((41, 42.5), (31.5, 42.5), '#7a4fd0', '제어 명령', (36.2, 40.4), fs=10)
arrow((41, 26.5), (31.5, 26.5), '#7a4fd0', '맵 뷰어', (36.2, 28.6), fs=10)

# ---- 집 (녹화 후)
group(1, 1, 99, 19.5, OFF, '')
ax.text(97.6, 17.9, '집 워크스테이션 (녹화 후, gs/tools/pipeline.py)', color=OFF[1], fontsize=15, fontweight='bold', va='top', ha='right')
steps = [('rosbag\n+ 사진', None), ('GLIM\n궤적 · 맵', None), ('사진 시간 맞추기\n(두 IMU 상관)', None),
         ('COLMAP\nSfM', None), ('3DGRUT\n구역 학습', None), ('Isaac Sim 장면\n+ 웹 데모', None)]
w, gap, x = 13.2, 2.6, 3.0
xs = []
for t, _ in steps:
    box(x, 3.5, x + w, 12.5, OFF, t, size=12.5); xs.append(x); x += w + gap
for a, b in zip(xs[:-1], xs[1:]):
    arrow((a + w, 8), (b, 8), OFF[1])
arrow((24.75, 25), (8, 12.5), OFF[1], 'USB (사진)', (13.5, 20.5), fs=10, ls='--')
arrow((62, 29), (12.5, 12.5), OFF[1], '녹화 파일', (40, 21.6), ls='--', fs=10)

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img', 'system.png')
fig.savefig(out, dpi=110, facecolor='white')
print(out)

#!/usr/bin/env python3
"""README 시스템 구성도 그림 (docs/img/system.png). 논문 그림처럼 단색 선 + 강조색 하나.

사용: python3 tools/draw_system_diagram.py   (시스템 python3 의 matplotlib + 나눔 글꼴)
"""
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch  # noqa: E402

matplotlib.rcParams['font.family'] = 'NanumSquare'
INK, SUB, LINE, PANEL = '#111418', '#55606a', '#3a4550', '#f4f6f8'
ACC = '#2563b0'          # 데이터 흐름 강조색
FB = '#c2571a'           # 아이패드로 돌아가는 맵
T, S, L = 14.5, 12, 12   # 글자 크기: 박스 이름, 박스 설명, 화살표

fig = plt.figure(figsize=(13, 5.6), dpi=150)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 160); ax.set_ylim(0, 69); ax.axis('off')


def panel(x0, y0, x1, y1, title, top=True):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle='round,pad=0,rounding_size=1.2',
                                fc=PANEL, ec='#dce2e7', lw=0.9, zorder=0))
    ax.text(x0 + 1.3, y1 - 1.3 if top else y0 + 1.2, title, fontsize=14, fontweight='bold', color=INK,
            va='top' if top else 'bottom')


def node(cx, cy, w, h, title, sub=None, bold=False):
    ax.add_patch(FancyBboxPatch((cx - w / 2, cy - h / 2), w, h, boxstyle='round,pad=0,rounding_size=0.9',
                                fc='white', ec=LINE, lw=1.8 if bold else 1.0, zorder=2))
    if sub:
        n = sub.count('\n')
        ax.text(cx, cy + 2.0 + 1.3 * n, title, ha='center', va='center', fontsize=T, fontweight='bold', color=INK, zorder=3)
        ax.text(cx, cy - 2.3 + 0.6 * n, sub, ha='center', va='center', fontsize=S, color=SUB, zorder=3, linespacing=1.3)
    else:
        ax.text(cx, cy, title, ha='center', va='center', fontsize=T, fontweight='bold', color=INK, zorder=3, linespacing=1.3)


def arr(pts, col=LINE, lw=1.4, ls='-', label=None, lxy=None):
    xs, ys = zip(*pts)
    ax.plot(xs, ys, color=col, lw=lw, ls=ls, zorder=1, solid_capstyle='butt')
    ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>,head_width=0.4,head_length=0.8',
                                                                color=col, lw=lw, shrinkA=0, shrinkB=0), zorder=1)
    if label:
        ax.text(*lxy, label, ha='center', va='center', fontsize=L, color=col, zorder=3, linespacing=1.25,
                bbox=dict(fc='white', ec='none', pad=0.5))


# ---------------- 위: 현장 + 실시간
panel(1, 29, 47.5, 68, '(a) 현장 (노트북 없이)')
panel(56, 29, 159, 68, '(b) 집 워크스테이션: 실시간')
TY, NH = 45, 13
node(8.8, TY, 14.5, NH, 'Mid-360s', '라이다\n+ IMU')
node(35, TY, 22, 17, '아이패드 앱', 'LivoxRelay\n사진 · ARKit · IMU\n기압계 · GPS')
node(68.5, TY, 23, NH, 'relay_daemon', '가짜 라이다\n시각 다시 찍기')
node(94.5, TY, 23, NH, 'livox_ros_driver2', '수정 없음')
node(120.5, TY, 23, NH, 'GLIM', '실시간 SLAM\nGPU')
node(146.5, TY, 23, NH, 'map_server', '새 복셀만\n점당 6 B')
node(94.5, 33.6, 23, 5.6, 'rosbag 녹화')
arr([(16.05, TY), (24, TY)], ACC, label='이더넷', lxy=(20, TY + 2.8))
arr([(46, TY), (57, TY)], ACC, lw=2.4, label='5G +\nTailscale', lxy=(51.5, TY + 4.4))
ax.text(51.5, TY - 4.2, '원본 UDP\n13.4 Mbps', ha='center', va='center', fontsize=11, color=SUB, linespacing=1.25)
for a, b in ((80, 83), (106, 109), (132, 135)):
    arr([(a, TY), (b, TY)], ACC)
arr([(94.5, TY - NH / 2), (94.5, 36.4)], LINE)
arr([(146.5, TY + NH / 2), (146.5, 60.5), (35, 60.5), (35, TY + 8.5)], FB, lw=1.6, ls=(0, (4, 2.5)),
    label='실시간 맵 → 아이패드 맵 탭', lxy=(94, 60.5))

# ---------------- 아래: 녹화 후
panel(1, 0.5, 159, 26.5, '(c) 집 워크스테이션: 녹화 후 (gs/tools/pipeline.py)', top=False)
BY, BW = 13.5, 22.5
steps = [('rosbag\n+ 사진', None), ('GLIM', '전체 궤적 · 맵'), ('시간 맞추기', '두 IMU 회전 상관'),
         ('COLMAP', '사진 자세 다듬기'), ('3DGRUT', '8구역 3DGS 학습'), ('Isaac Sim', '3DGS + 충돌\n+ 웹 데모')]
xs = [13.5 + k * 26.6 for k in range(len(steps))]
for k, ((t, sb), x) in enumerate(zip(steps, xs)):
    node(x, BY, BW, 12, t, sb, bold=(k == len(steps) - 1))
for a, b in zip(xs[:-1], xs[1:]):
    arr([(a + BW / 2, BY), (b - BW / 2, BY)], LINE)
arr([(94.5, 30.8), (94.5, 21.8), (xs[0] + 4, 21.8), (xs[0] + 4, BY + 6)], LINE, ls=(0, (4, 2.5)),
    label='녹화 파일', lxy=(60, 21.8))
arr([(31, TY - 8.5), (31, 24.4), (xs[0] - 4, 24.4), (xs[0] - 4, BY + 6)], LINE, ls=(0, (4, 2.5)),
    label='USB (사진)', lxy=(22, 24.4))

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img', 'system.png')
fig.savefig(out, dpi=150, facecolor='white')
print(out)

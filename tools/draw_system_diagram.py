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
INK, SUB, LINE, PANEL = '#1d232a', '#6b7680', '#3a4550', '#f5f7f9'
ACC = '#2563b0'          # 데이터 흐름 강조색
FB = '#c2571a'           # 아이패드로 돌아가는 맵

fig = plt.figure(figsize=(16, 7.2), dpi=120)
ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, 160); ax.set_ylim(0, 72); ax.axis('off')
NW, NH = 19, 10.5


def panel(x0, y0, x1, y1, tag, title):
    ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle='round,pad=0,rounding_size=1.2',
                                fc=PANEL, ec='#dfe4e8', lw=0.9, zorder=0))
    ax.text(x0 + 1.5, y1 - 1.6, tag, fontsize=12.5, fontweight='bold', color=INK, va='top')
    ax.text(x0 + 1.5 + 2.6, y1 - 1.6, title, fontsize=12.5, color=SUB, va='top')


def node(cx, cy, title, sub=None, w=NW, h=NH, bold=False):
    ax.add_patch(FancyBboxPatch((cx - w / 2, cy - h / 2), w, h, boxstyle='round,pad=0,rounding_size=0.9',
                                fc='white', ec=LINE, lw=1.6 if bold else 1.0, zorder=2))
    if sub:
        n = sub.count('\n')
        ax.text(cx, cy + 1.6 + 1.1 * n, title, ha='center', va='center', fontsize=12.5, fontweight='bold', color=INK, zorder=3)
        ax.text(cx, cy - 2.2 + 0.4 * n, sub, ha='center', va='center', fontsize=9.8, color=SUB, zorder=3, linespacing=1.4)
    else:
        ax.text(cx, cy, title, ha='center', va='center', fontsize=12.5, fontweight='bold', color=INK, zorder=3, linespacing=1.35)
    return cx, cy


def arr(pts, col=LINE, lw=1.3, ls='-', label=None, lxy=None, lcol=None, ha='center'):
    xs, ys = zip(*pts)
    ax.plot(xs[:-1] + (xs[-1],), ys, color=col, lw=lw, ls=ls, zorder=1, solid_capstyle='butt')
    ax.annotate('', xy=pts[-1], xytext=pts[-2], arrowprops=dict(arrowstyle='-|>,head_width=0.35,head_length=0.7',
                                                                color=col, lw=lw, shrinkA=0, shrinkB=0), zorder=1)
    if label:
        ax.text(*lxy, label, ha=ha, va='center', fontsize=10, color=lcol or col, zorder=3,
                bbox=dict(fc='white', ec='none', pad=0.6) if ha == 'center' else None)


# ---------------- 위: 현장 + 실시간
panel(2, 33, 51, 70, '(a)', '현장 (노트북 없이)')
panel(62, 33, 158, 70, '(b)', '집 워크스테이션: 실시간')
TY = 50
lid = node(14, TY, 'Mid-360s', '라이다 + IMU')
ipd = node(39, TY, '아이패드 앱', 'LivoxRelay\n사진 · ARKit · IMU\n기압계 · GPS', w=20, h=15)
rel = node(73, TY, 'relay_daemon', '가짜 라이다\n시각 다시 찍기', h=12)
drv = node(97, TY, 'livox_ros_driver2', '수정 없음', h=12)
glm = node(121, TY, 'GLIM', '실시간 SLAM\nGPU', h=12)
msv = node(145, TY, 'map_server', '새 복셀만\n점당 6 B', h=12)
bag = node(97, 38, 'rosbag 녹화', None, h=5.5)
H = NW / 2
arr([(lid[0] + H, TY), (ipd[0] - 10, TY)], ACC, label='이더넷', lxy=(26.75, TY + 2.4))
arr([(ipd[0] + 10, TY), (rel[0] - H, TY)], ACC, lw=2.2, label='5G + Tailscale', lxy=(56.2, TY + 2.6))
ax.text(56.2, TY - 2.6, '원본 UDP\n13.4 Mbps', ha='center', va='center', fontsize=9.3, color=SUB, linespacing=1.3)
arr([(rel[0] + H, TY), (drv[0] - H, TY)], ACC)
arr([(drv[0] + H, TY), (glm[0] - H, TY)], ACC)
arr([(glm[0] + H, TY), (msv[0] - H, TY)], ACC)
arr([(drv[0], TY - 6), (bag[0], 38 + 2.75)], LINE)
# 맵을 아이패드로 (위로 돌아감)
arr([(msv[0], TY + 6), (msv[0], 64.5), (ipd[0], 64.5), (ipd[0], TY + 7.5)], FB, lw=1.4, ls=(0, (4, 2.5)),
    label='실시간 맵 → 아이패드 맵 탭', lxy=(97, 64.5))

# ---------------- 아래: 녹화 후
ax.add_patch(FancyBboxPatch((2, 2), 156, 27, boxstyle='round,pad=0,rounding_size=1.2', fc=PANEL, ec='#dfe4e8', lw=0.9, zorder=0))
ax.text(3.5, 3.4, '(c)', fontsize=12.5, fontweight='bold', color=INK, va='bottom')
ax.text(3.5 + 2.6, 3.4, '집 워크스테이션: 녹화 후 (gs/tools/pipeline.py)', fontsize=12.5, color=SUB, va='bottom')
BY = 14.5
steps = [('rosbag\n+ 사진', None), ('GLIM', '전체 궤적 · 맵'), ('시간 맞추기', '두 IMU 회전 상관'),
         ('COLMAP', '사진 자세 다듬기'), ('3DGRUT', '8구역 3DGS 학습'), ('Isaac Sim', '3DGS + 라이다 충돌\n+ 웹 데모')]
xs = [14 + k * 26.4 for k in range(len(steps))]
for k, ((t, sb), x) in enumerate(zip(steps, xs)):
    node(x, BY, t, sb, w=20.5, h=12, bold=(k == len(steps) - 1))
for a_, b_ in zip(xs[:-1], xs[1:]):
    arr([(a_ + 10.25, BY), (b_ - 10.25, BY)], LINE)
arr([(bag[0], 38 - 2.75), (bag[0], 23.5), (xs[0] + 4, 23.5), (xs[0] + 4, BY + 6)], LINE, ls=(0, (4, 2.5)),
    label='녹화 파일', lxy=(60, 23.5))
arr([(ipd[0] - 4, TY - 7.5), (ipd[0] - 4, 26.5), (xs[0] - 4, 26.5), (xs[0] - 4, BY + 6)], LINE, ls=(0, (4, 2.5)),
    label='USB (사진)', lxy=(25, 26.5))

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'docs', 'img', 'system.png')
fig.savefig(out, dpi=120, facecolor='white')
print(out)

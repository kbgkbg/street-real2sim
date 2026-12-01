#!/usr/bin/env python3
"""점구름 맵을 3D 창으로 띄운다 (마우스: 왼쪽 드래그 회전, 휠 확대, Shift+드래그 이동). gs/.venv 의 python 으로 실행."""
import sys
import numpy as np
import open3d as o3d
pc = o3d.io.read_point_cloud(sys.argv[1] if len(sys.argv) > 1 else '/home/neil/livox_ws/maps/map_view.ply')
vis = o3d.visualization.Visualizer()
vis.create_window('라이다 맵', 1600, 1000)
vis.add_geometry(pc)
opt = vis.get_render_option()
opt.background_color = np.array([0.06, 0.07, 0.09])
opt.point_size = 2.0
ctr = vis.get_view_control()
ctr.set_up([0, 0, 1]); ctr.set_front([-0.5, -0.6, 0.65]); ctr.set_zoom(0.45)
vis.run()
vis.destroy_window()

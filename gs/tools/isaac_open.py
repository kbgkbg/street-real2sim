"""Isaac Sim 창으로 scene.usdc 를 연다: 3DGS 그리기를 켜고, 학습에 쓴 사진 하나의 자리에서 보이게 카메라를 둔다.

사용: ~/env_isaacsim/bin/python isaac_open.py <runs/<세션>> [data/<세션>]
창을 닫으면 끝난다. 시점은 마우스로 자유롭게 (오른쪽 버튼 + WASD 로 걷기).
"""
import json
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({'headless': False, 'width': 1600, 'height': 1000})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

run = os.path.abspath(sys.argv[1])
data = os.path.abspath(sys.argv[2]) if len(sys.argv) > 2 else run.replace('/runs/', '/data/')
carb.settings.get_settings().set('/rtx/geometry/gaussian/enabled', True)
omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('omni.usd.schema.usd_particle_field', True)
ctx = omni.usd.get_context()
ctx.open_stage(os.path.join(run, 'isaac', os.environ.get('SCENE', 'scene.usdc')))
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
stage = ctx.get_stage()
# 클릭하면 3DGS 전체(117만 개)가 선택돼 주황 테두리를 그리느라 렉이 심해진다: 장면은 클릭으로 선택되지 않게
for prim in stage.GetPseudoRoot().GetChildren():
    ctx.set_pickable(str(prim.GetPath()), False)
ctx.get_selection().clear_selected_prim_paths()
st = carb.settings.get_settings()
st.set('/rtx/post/dlss/execMode', 0)        # DLSS 성능 우선

tf = os.path.join(data, 'transforms.json')
if os.path.exists(tf):
    frames = json.load(open(tf))['frames']
    f = frames[len(frames) // 2]
    W = f['w']
    cam = UsdGeom.Camera.Define(stage, '/World/PhotoView')
    cam.GetHorizontalApertureAttr().Set(20.955)
    cam.GetFocalLengthAttr().Set(f['fl_x'] * 20.955 / W)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 500))
    UsdGeom.Xformable(cam).AddTransformOp().Set(Gf.Matrix4d(np.array(f['transform_matrix']).T.tolist()))
    from omni.kit.viewport.utility import get_active_viewport
    get_active_viewport().camera_path = '/World/PhotoView'

print('[isaac] 열림: 3DGS 그리기 켬. 창을 닫으면 끝', flush=True)
while app.is_running():
    app.update()
app.close()

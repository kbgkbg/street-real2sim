"""Isaac Sim 에서 scene.usdc 를 열어, 학습에 쓴 사진과 같은 자리·같은 렌즈로 렌더해서 사진과 나란히 저장한다.
3DGS 가 Isaac Sim 에서 제대로 보이는지, 좌표가 맞는지 확인용.

사용: ~/env_isaacsim/bin/python isaac_render_check.py <runs/<세션>/isaac> <data/<세션>> [사진 번호...]
결과: <isaac>/check_<번호>.jpg (왼쪽 실제 사진, 오른쪽 Isaac Sim 렌더)
"""
import json
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({'headless': True, 'width': 960, 'height': 720})

import numpy as np  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

isaac_dir, data_dir = sys.argv[1], sys.argv[2]
T = json.load(open(os.path.join(data_dir, 'transforms.json')))
frames = T['frames']
picks = [int(a) for a in sys.argv[3:]] or [len(frames) // 5, len(frames) // 2, 4 * len(frames) // 5]

mgr = omni.kit.app.get_app().get_extension_manager()
for ext in ('omni.usd.schema.usd_particle_field',):
    mgr.set_extension_enabled_immediate(ext, True)
import carb  # noqa: E402
carb.settings.get_settings().set('/rtx/geometry/gaussian/enabled', True)   # 3DGS(ParticleField) 그리기. 기본은 꺼져 있다
ctx = omni.usd.get_context()
ctx.open_stage(os.path.join(isaac_dir, os.environ.get('SCENE', 'scene.usdc')))
while ctx.get_stage_loading_status()[2] > 0:       # 큰 usdz 는 불러오는 데 시간이 걸린다
    app.update()
for _ in range(60):
    app.update()
stage = ctx.get_stage()
if os.environ.get('DEBUG_CUBE'):                    # 렌더 자체가 도는지 확인용
    from pxr import UsdLux
    UsdLux.DomeLight.Define(stage, '/World/Dome').GetIntensityAttr().Set(1000)
    c = UsdGeom.Cube.Define(stage, '/World/DebugCube')
    c.GetSizeAttr().Set(0.5)
    M0 = np.array(frames[picks[0]]['transform_matrix'])
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*(M0[:3, 3] - 3 * M0[:3, 2]).tolist()))
print('장면:', [str(p.GetPath()) for p in stage.GetPseudoRoot().GetChildren()[0].GetChildren()], flush=True)

cam = UsdGeom.Camera.Define(stage, '/World/CheckCam')
rp = None
for k in picks:
    f = frames[k]
    W, H = f['w'], f['h']
    ap = 20.955
    cam.GetHorizontalApertureAttr().Set(ap)
    cam.GetVerticalApertureAttr().Set(ap * H / W)
    cam.GetFocalLengthAttr().Set(f['fl_x'] * ap / W)
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.05, 500))
    M = np.array(f['transform_matrix'])          # c2w, OpenGL (카메라는 -z, y 위) = USD 카메라와 같은 약속
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(M.T.tolist()))   # USD 는 행 벡터 약속이라 전치
    # Replicator 렌더 결과에는 3DGS 가 빠질 수 있어서(Isaac Sim 6 안내서) 뷰포트 화면을 그대로 캡처한다
    from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
    vp = get_active_viewport()
    vp.camera_path = '/World/CheckCam'
    vp.resolution = (W, H)
    for _ in range(int(os.environ.get('SETTLE', 200))):   # RT2 는 자리 잡는 데 ~200 프레임
        app.update()
    tmp = os.path.join(isaac_dir, f'_vp_{k:04d}.png')
    cap = capture_viewport_to_file(vp, tmp)
    for _ in range(30):
        app.update()
        if os.path.exists(tmp):
            break
    rgb = np.asarray(Image.open(tmp).convert('RGB').resize((W, H)))
    os.remove(tmp)
    photo = Image.open(os.path.join(data_dir, f['file_path'])).convert('RGB')
    out = Image.new('RGB', (W * 2, H))
    out.paste(photo, (0, 0))
    out.paste(Image.fromarray(rgb.astype(np.uint8)), (W, 0))
    path = os.path.join(isaac_dir, f'check_{k:04d}.jpg')
    out.save(path, quality=85)
    print('저장', path, '렌더 평균 밝기', float(rgb.mean()), flush=True)

app.close()

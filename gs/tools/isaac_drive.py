"""Isaac Sim 골목 장면에서 로봇을 WASD 로 몰기 (웹 데모의 Isaac Sim 판).

장면(scene_parts.usdc)의 충돌 메시(라이다 메시 + 빈 곳을 메운 상자)에 PhysX 로 부딪힌다:
- 바닥: 로봇 아래로 레이를 쏴서 충돌 메시 높이를 따라감 (30 cm 넘는 턱은 못 올라감)
- 벽 · 차: 로봇 몸통 상자(0.62 x 0.44 x 0.5 m)를 PhysX overlap 으로 검사해서 겹치면 안 움직임 (벽을 따라 미끄러지기)
로봇은 물리 몸체 없이 위치만 옮기는 방식(캐릭터 컨트롤러처럼)이라 넘어지거나 튀지 않는다.

조작: W/S 앞뒤, A/D 회전, Shift 빠르게, C 위에서 보기, R 처음 자리.
카메라: I/K 각도 위아래, J/L 로봇 둘레로 돌기, U/O 가까이/멀리, V 카메라 처음대로. (뷰포트를 클릭해 둬야 키가 들어옴)
사용: ~/env_isaacsim/bin/python isaac_drive.py <runs/<세션>> [--auto]
  --auto: 창 없이 걸은 경로를 자동으로 따라가며 1초 넘게 막힌 곳을 기록 + 25 m 마다 화면 캡처 (시험용)
  환경변수(시험용): START='x,y,yaw' 시작 자리, AUTO_FRAMES 최대 프레임, AUTO_DEBUG=1 충돌 판정 출력
시작 자리는 웹 데모(docs/demo/meta.json)와 같다.
"""
import argparse
import json
import math
import os

ap = argparse.ArgumentParser()
ap.add_argument('run')
ap.add_argument('--scene', default='scene_parts.usdc')
ap.add_argument('--meta', default=os.path.join(os.path.dirname(__file__), '..', '..', 'docs', 'demo', 'meta.json'))
ap.add_argument('--auto', action='store_true')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({'headless': args.auto, 'width': 1600, 'height': 1000})

import carb  # noqa: E402
import carb.input  # noqa: E402
import numpy as np  # noqa: E402
import omni.appwindow  # noqa: E402
import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from omni.physx import get_physx_scene_query_interface  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics  # noqa: E402

carb.settings.get_settings().set('/rtx/geometry/gaussian/enabled', True)
omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate('omni.usd.schema.usd_particle_field', True)
ctx = omni.usd.get_context()
ctx.open_stage(os.path.join(os.path.abspath(args.run), 'isaac', args.scene))
while ctx.get_stage_loading_status()[2] > 0:
    app.update()
stage = ctx.get_stage()
for prim in stage.GetPseudoRoot().GetChildren():     # 클릭으로 3DGS 전체가 선택되면 렉 (주황 테두리)
    prim.SetMetadata('no_delete', True)
    for p in [prim] + list(prim.GetAllChildren()):
        p.CreateAttribute('omni:kit:selectable', Sdf.ValueTypeNames.Bool).Set(False)
carb.settings.get_settings().set('/rtx/post/dlss/execMode', 0)
if not any(p.IsA(UsdPhysics.Scene) for p in stage.Traverse()):
    sc = UsdPhysics.Scene.Define(stage, '/World/PhysicsScene')
    sc.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); sc.CreateGravityMagnitudeAttr(9.81)

# 로봇 (보이기만, 물리 없음)
def box(path, size, pos, color):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    x = UsdGeom.Xformable(c); x.AddTranslateOp().Set(Gf.Vec3d(*pos)); x.AddScaleOp().Set(Gf.Vec3f(*size))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])

def cyl(path, r, h, pos, color, axis='Z'):
    c = UsdGeom.Cylinder.Define(stage, path)
    c.CreateRadiusAttr(r); c.CreateHeightAttr(h); c.CreateAxisAttr(axis)
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*pos))
    c.CreateDisplayColorAttr([Gf.Vec3f(*color)])

robot = UsdGeom.Xform.Define(stage, '/World/Robot')
box('/World/Robot/body', (0.62, 0.44, 0.2), (0, 0, 0.2), (0.17, 0.19, 0.22))
box('/World/Robot/deck', (0.5, 0.36, 0.04), (0, 0, 0.32), (0.95, 0.95, 0.95))
cyl('/World/Robot/mast', 0.025, 0.25, (0.12, 0, 0.46), (0.6, 0.64, 0.68))
cyl('/World/Robot/lidar', 0.065, 0.065, (0.12, 0, 0.61), (0.07, 0.08, 0.09))
for k, (x, y) in enumerate([(0.2, 0.25), (0.2, -0.25), (-0.2, 0.25), (-0.2, -0.25)]):
    cyl(f'/World/Robot/wheel{k}', 0.1, 0.07, (x, y, 0.1), (0.08, 0.09, 0.1), 'Y')
rx = UsdGeom.Xformable(robot)
r_t, r_r = rx.AddTranslateOp(), rx.AddRotateZOp()

cam = UsdGeom.Camera.Define(stage, '/World/FollowCam')
cam.CreateFocalLengthAttr(14.0); cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500))
cam_x = UsdGeom.Xformable(cam).AddTransformOp()
from omni.kit.viewport.utility import get_active_viewport  # noqa: E402
vp = get_active_viewport()
vp.camera_path = '/World/FollowCam'

meta = json.load(open(args.meta))
cen = meta['center']
START = (meta['start']['x'] + cen[0], meta['start']['y'] + cen[1], meta['start']['yaw'])
if os.environ.get('START'):                          # 시험용: START='x,y,yaw' (맵 좌표)
    START = tuple(float(v) for v in os.environ['START'].split(','))

omni.timeline.get_timeline_interface().play()      # PhysX 가 충돌 메시를 읽게
for _ in range(30):
    app.update()
sq = get_physx_scene_query_interface()

def ray_z(x, y, z_hint):
    # 레이는 턱 한계(0.3 m)보다 조금 위에서 쏜다. 1.5 m 위에서 쏘면 간판 · 차양 · 나뭇가지를 바닥으로 읽었다
    h = sq.raycast_closest(carb.Float3(x, y, z_hint + 0.45), carb.Float3(0, 0, -1), 4.0)
    return h['position'][2] if h['hit'] else None

def ground_at(x, y, z_hint, yaw=None):
    # 바닥이 두 겹(울퉁불퉁한 라이다 바닥 + 스무딩한 바닥)이라, 로봇 네 모서리까지 재서 가장 높은 바닥을 쓴다.
    # 가운데만 재면 낮은 바닥에 맞춰진 몸통 상자가 옆의 높은 바닥에 걸려 '벽'으로 막혔다
    zs = [ray_z(x, y, z_hint)]
    if yaw is not None:
        c, s_ = math.cos(yaw), math.sin(yaw)
        for fx, fy in ((0.3, 0.2), (0.3, -0.2), (-0.3, 0.2), (-0.3, -0.2)):
            zs.append(ray_z(x + c * fx - s_ * fy, y + s_ * fx + c * fy, z_hint))
    zs = [z for z in zs if z is not None]
    return max(zs) if zs else None

HALF = carb.Float3(0.31, 0.22, 0.175)             # 몸통: 바닥 위 0.25~0.6 m (작은 턱 · 바닥 울퉁불퉁은 무시)
def clips(x, y, yaw, z):
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(yaw)).GetQuat()
    return sq.overlap_box(HALF, carb.Float3(x, y, z + 0.425), carb.Float4(*q.GetImaginary(), q.GetReal()), lambda h: True, True) > 0

st = {'x': START[0], 'y': START[1], 'yaw': START[2], 'v': 0.0, 'w': 0.0}
def lowest_floor(x, y):
    # 처음 자리의 바닥: 위에서부터 레이를 거듭 쏴서 가장 아래 면 (간판 · 차양 아래 바닥)
    z, last = 20.0, None
    for _ in range(20):
        h = sq.raycast_closest(carb.Float3(x, y, z), carb.Float3(0, 0, -1), 40.0)
        if not h['hit']:
            break
        last = h['position'][2]; z = last - 0.02
    return last
st['z'] = lowest_floor(st['x'], st['y']) or 0.0
keys, top = set(), [False]
def on_key(e, *a):
    n = e.input.name if hasattr(e.input, 'name') else str(e.input)
    if e.type == carb.input.KeyboardEventType.KEY_PRESS:
        keys.add(n)
        if n == 'C': top[0] = not top[0]
        if n == 'V': CAM.update(CAM0)   # 카메라 처음대로
        if n == 'R': st.update(x=START[0], y=START[1], yaw=START[2], v=0.0, z=lowest_floor(START[0], START[1]) or st['z'])
    elif e.type == carb.input.KeyboardEventType.KEY_RELEASE:
        keys.discard(n)
    return True
if not args.auto:
    inp = carb.input.acquire_input_interface()
    sub = inp.subscribe_to_keyboard_events(omni.appwindow.get_default_app_window().get_keyboard(), on_key)

blocked = [0]
CAM0 = {'pitch': 0.08, 'dist': 9.0, 'orbit': 0.0}   # 처음 시점: 낮게, 로봇 뒤 9 m (풍경이 넓게)
CAM = dict(CAM0)
DBG = [0]
def step(dt, fwd, turn, fast=False):
    vmax = 4.0 if fast else 1.8
    st['v'] += (fwd * vmax - st['v']) * min(1, dt * 4)
    if fwd < -0.1:                                     # 후진할 땐 핸들 방향을 뒤집어서 S+D = 오른쪽 뒤로 (자동차처럼)
        turn = -turn
    st['w'] += (turn * 1.7 - st['w']) * min(1, dt * 8)
    st['yaw'] += st['w'] * dt
    for nx, ny in ((st['x'] + math.cos(st['yaw']) * st['v'] * dt, st['y'] + math.sin(st['yaw']) * st['v'] * dt),):
        for cx, cy in ((nx, ny), (nx, st['y']), (st['x'], ny)):          # 막히면 축 하나씩 (벽 따라 미끄러지기)
            gz = ground_at(cx, cy, st['z'], st['yaw'])
            if os.environ.get('AUTO_DEBUG') and DBG[0] < int(os.environ.get('DBG_N', 6)):
                DBG[0] += 1
                hits = []
                if gz is not None:
                    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), math.degrees(st['yaw'])).GetQuat()
                    sq.overlap_box(HALF, carb.Float3(cx, cy, gz + 0.425), carb.Float4(*q.GetImaginary(), q.GetReal()),
                                   lambda h: hits.append(h.rigid_body or h.collision) or True, False)
                print('cand', round(cx, 2), round(cy, 2), 'z', round(st['z'], 2), 'gz', gz and round(gz, 2), 'moved', round(math.hypot(cx - st['x'], cy - st['y']), 4), 'want', round(abs(st['v']) * dt, 4), 'hits', hits[:4], flush=True)
            moved = math.hypot(cx - st['x'], cy - st['y'])
            want = abs(st['v']) * dt
            if want > 1e-4 and moved < 0.3 * want:                 # 거의 안 움직이는 '미끄러지기'는 막힌 것
                continue
            if gz is not None and abs(gz - st['z']) <= 0.3 and not clips(cx, cy, st['yaw'], gz):
                st['x'], st['y'] = cx, cy
                st['z'] += (gz - st['z']) * min(1, dt * 10)
                break
        else:
            blocked[0] += 1
            st['v'] *= -0.2
    r_t.Set(Gf.Vec3d(st['x'], st['y'], st['z'])); r_r.Set(math.degrees(st['yaw']))
    if top[0]:
        eye, at = Gf.Vec3d(st['x'], st['y'] + 0.01, st['z'] + 35), Gf.Vec3d(st['x'], st['y'], st['z'])
    else:
        # 따라가는 카메라 (웹 데모와 같은 식): I/K 높이 각도, J/L 옆으로 돌기, U/O 가까이/멀리
        if not args.auto:
            CAM['pitch'] = min(1.4, max(0.02, CAM['pitch'] + dt * 0.8 * (('I' in keys) - ('K' in keys))))
            CAM['orbit'] += dt * 1.2 * (('J' in keys) - ('L' in keys))
            CAM['dist'] = min(40.0, max(2.0, CAM['dist'] * math.exp(dt * 1.2 * (('O' in keys) - ('U' in keys)))))
        b = st['yaw'] + math.pi + CAM['orbit']
        h, r = math.sin(CAM['pitch']) * CAM['dist'], math.cos(CAM['pitch']) * CAM['dist']
        eye = Gf.Vec3d(st['x'] + math.cos(b) * r, st['y'] + math.sin(b) * r, st['z'] + 1.0 + h)
        at = Gf.Vec3d(st['x'], st['y'], st['z'] + 0.9)
    m = Gf.Matrix4d().SetLookAt(eye, at, Gf.Vec3d(0, 0, 1)).GetInverse()
    cam_x.Set(m)

if args.auto:
    # 시험: 걸은 경로(meta.path)를 따라 자동으로 몰면서 막히는 곳을 센다. 25 m 마다 화면 캡처
    from omni.kit.viewport.utility import capture_viewport_to_file
    vp.resolution = (1280, 720)
    out = os.path.join(os.path.abspath(args.run), 'isaac', 'drive')
    os.makedirs(out, exist_ok=True)
    path = [(px + cen[0], py + cen[1]) for px, py in meta['path']]
    # 한 바퀴 돌아 출발점으로 돌아온 경로라 끝점도 가깝다 -> 앞쪽 절반에서 가장 가까운 점부터
    k0 = min(range(len(path) // 2), key=lambda k: (path[k][0] - st['x']) ** 2 + (path[k][1] - st['y']) ** 2)
    dt, odo, stuck, run_blk, next_cap, log = 1 / 30, 0.0, [], 0, 0.0, []
    k = k0
    for frame in range(int(os.environ.get('AUTO_FRAMES', 9000))):
        while k < len(path) - 1 and math.hypot(path[k][0] - st['x'], path[k][1] - st['y']) < 1.5:
            k += 1
        if k >= len(path) - 1:
            break
        tx, ty = path[k]
        err = (math.atan2(ty - st['y'], tx - st['x']) - st['yaw'] + math.pi) % (2 * math.pi) - math.pi
        b0, x0, y0 = blocked[0], st['x'], st['y']
        step(dt, 1.0 if abs(err) < 0.8 else 0.2, max(-1, min(1, err * 2)))
        odo += math.hypot(st['x'] - x0, st['y'] - y0)
        if os.environ.get('AUTO_DEBUG') and frame % 30 == 0:
            print('dbg', frame, k, round(st['x'], 2), round(st['y'], 2), round(st['yaw'], 2), round(st['v'], 2), round(err, 2), (round(tx, 2), round(ty, 2)), flush=True)
        run_blk = run_blk + 1 if blocked[0] > b0 else 0
        if run_blk == 30:                                    # 1초 넘게 막힘
            stuck.append([round(st['x'], 2), round(st['y'], 2)])
            print('막힘', stuck[-1], flush=True)
            st['x'], st['y'] = tx, ty                        # 다음 지점으로 건너뛰고 계속
            st['z'] = lowest_floor(tx, ty) or st['z']
            run_blk = 0
        app.update()
        if odo >= next_cap:
            for _ in range(30):
                app.update()
            capture_viewport_to_file(vp, os.path.join(out, f'path_{int(next_cap):03d}m.png'))
            next_cap += 25
    res = {'odo_m': round(odo, 1), 'path_points': k - k0, 'k0': k0, 'k': k, 'frames': frame + 1, 'stuck': stuck, 'blocked_frames': blocked[0]}
    print(res, flush=True)
    json.dump(res, open(os.path.join(out, 'drive_log.json'), 'w'), indent=1)
    for _ in range(10):
        app.update()
    app.close()
else:
    import time
    t0 = time.time()
    while app.is_running():
        t = time.time(); dt = min(t - t0, 0.05); t0 = t
        fwd = ('W' in keys or 'UP' in keys) - ('S' in keys or 'DOWN' in keys)
        turn = ('A' in keys or 'LEFT' in keys) - ('D' in keys or 'RIGHT' in keys)
        step(dt, fwd, turn, 'LEFT_SHIFT' in keys or 'RIGHT_SHIFT' in keys)
        app.update()
    app.close()

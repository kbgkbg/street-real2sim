"""3DGS(point_cloud.ply) + 충돌 메시(collision.usda) + 하늘 조명을 Isaac Sim 용 파일 하나(scene.usdc)로 만든다.

Isaac Sim 6.1 에서 확인한 것:
- 3DGS 는 usd_convert_gsplat 으로 ParticleField3DGaussianSplat 프림이 된다 (Isaac Sim 안에 들어 있는 변환기).
- 렌더 설정 /rtx/geometry/gaussian/enabled 를 켜야 그려진다 (기본 꺼짐).
- 3DGS 도 빛을 받아야 보인다 -> DomeLight 를 넣는다.
- 3DGS 를 다른 파일에서 reference / subLayer 로 끌어오면 안 그려졌다 -> 한 파일로 합친다(flatten).

사용 (Isaac Sim 의 python): ~/env_isaacsim/bin/python isaac_scene.py <runs/<세션>> [3DGS ply] [출력 이름]
결과: <runs/<세션>>/isaac/scene.usdc
"""
import glob
import os
import subprocess
import sys

run = os.path.abspath(sys.argv[1])
isaac = os.path.join(run, 'isaac')
# 여러 파일(glob, 예: 'isaac/part_*.ply')이면 각각 별도 3DGS 프림으로 넣는다.
# Isaac Sim 6.1 은 3DGS 프림 하나에 2000만 개를 넣으니 아예 안 그려졌다 (600만 개는 됨). 구역별로 나누면 된다.
plys = sorted(glob.glob(os.path.abspath(sys.argv[2]))) if len(sys.argv) > 2 else [os.path.join(run, 'point_cloud.ply')]
out_name = sys.argv[3] if len(sys.argv) > 3 else 'scene.usdc'
conv = glob.glob(os.path.join(os.path.dirname(sys.executable), '..', 'lib', 'python3*', 'site-packages', 'isaacsim',
                              'extscache', 'omni.kit.converter.gsplat-*', 'pip_prebundle'))
if not conv:
    sys.exit('Isaac Sim 의 3DGS 변환기(omni.kit.converter.gsplat)를 못 찾음: ~/env_isaacsim/bin/python 으로 실행')
splats = []
for k, ply in enumerate(plys):
    name = 'Gaussians' if len(plys) == 1 else f'Gaussians_{k}'
    splat = os.path.join(isaac, f'_{name}.usdc')
    if ply.endswith(('.usd', '.usdc', '.usda')):      # 이미 USD 3DGS (예: 3DGRUT export_usd --format standard)
        # 3DGRUT 파일은 모두 같은 경로(/World/Gaussians/gaussians)라서 그대로 합치면 첫 파일만 남는다 -> 구역마다 경로를 바꿔 복사
        from pxr import Sdf, Usd
        src = Usd.Stage.Open(ply)
        gp = next(p for p in src.Traverse() if p.GetTypeName() in ('ParticleField3DGaussianSplat', 'UsdVolParticleField3DGaussianSplat'))
        dst = Sdf.Layer.CreateNew(splat)
        for path in ('/World', f'/World/{name}'):
            Sdf.CreatePrimInLayer(dst, path).specifier = Sdf.SpecifierDef
        dst.GetPrimAtPath('/World').typeName = 'Xform'
        dst.GetPrimAtPath(f'/World/{name}').typeName = 'Xform'
        Sdf.CopySpec(src.GetRootLayer(), gp.GetPath(), dst, f'/World/{name}/gaussians')
        dst.Save()
        splats.append(splat)
        continue
    subprocess.run([sys.executable, '-m', 'usd_convert_gsplat', '-i', ply, '-o', splat,
                    '-n', name, '--up-axis', 'Z'], check=True, env=dict(os.environ, PYTHONPATH=conv[0]))
    splats.append(splat)

from pxr import Sdf, Usd, UsdGeom, UsdLux  # noqa: E402

tmp = Usd.Stage.CreateInMemory()
UsdGeom.SetStageUpAxis(tmp, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(tmp, 1.0)
root = tmp.GetRootLayer()
root.subLayerPaths.append(os.path.join(isaac, 'collision.usda'))
if os.path.exists(os.path.join(isaac, 'collision_3dgs.usda')):     # 라이다가 못 본 곳을 3DGS 로 메운 충돌 (isaac_fill_collision.py)
    root.subLayerPaths.append(os.path.join(isaac, 'collision_3dgs.usda'))
for splat in splats:
    root.subLayerPaths.append(splat)
UsdLux.DomeLight.Define(tmp, '/Environment/Sky').GetIntensityAttr().Set(1000.0)
out = os.path.join(isaac, out_name)
tmp.Export(out)                                     # 합치기 (flatten)
s = Usd.Stage.Open(out)
s.SetDefaultPrim(s.GetPrimAtPath('/World'))
s.GetRootLayer().customLayerData = {'note': '3DGS 를 보려면 렌더 설정 /rtx/geometry/gaussian/enabled = true. 좌표: 중력 기준 z-위, 미터'}
s.GetRootLayer().Save()
for splat in splats:
    if os.path.basename(splat).startswith('_Gaussians'):
        os.remove(splat)
print('->', out, [str(p.GetPath()) for p in s.GetPseudoRoot().GetChildren()])

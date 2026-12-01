#!/usr/bin/env python3
"""라이다 맵 -> Isaac Sim 용 충돌 메시 (USD).

3DGS 는 보이기만 하고 충돌이 없어서, 로봇이 서려면 바닥·벽 메시가 따로 있어야 한다.
- 입력 점구름은 중력 정렬(z-위) 좌표여야 한다: export_dataset.py 가 만든 points.ply 와 좌표가 같다 (--from-dataset).
- Poisson 표면 재구성 -> 점에서 먼 면 제거 -> 단순화 -> USD (Mesh + PhysicsCollisionAPI, 정적 충돌체).
- 3DGS(point_cloud.ply) 와 같은 좌표라서, Isaac Sim 에서 3DGS 를 불러온 뒤 이 메시를 같은 원점에 두면 겹친다.

사용 (gs/.venv 의 python):
  python export_isaac.py --from-dataset ~/livox_ws/gs/data/<세션> -o ~/livox_ws/gs/runs/<세션>/isaac
  python export_isaac.py --pcd map.pcd --gravity-from-dataset <데이터셋> -o 출력      (FAST-LIO 맵을 직접)
출력: collision.usda (Isaac Sim 에서 열거나 참조), collision.ply (확인용)
"""
import argparse
import json
import os

import numpy as np
import open3d as o3d


def read_points(args):
    if args.from_dataset:
        pc = o3d.io.read_point_cloud(os.path.join(args.from_dataset, 'points.ply'))
        return np.asarray(pc.points)
    pc = o3d.io.read_point_cloud(args.pcd)
    xyz = np.asarray(pc.points)
    if args.gravity_from_dataset:
        with open(os.path.join(args.gravity_from_dataset, 'transforms.json')) as f:
            G = np.array(json.load(f)['gravity_align'])
        xyz = xyz @ G[:3, :3].T + G[:3, 3]
    return xyz


def build_mesh(xyz, voxel=0.05, depth=10, max_dist=0.15, target_tris=300_000):
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz)).voxel_down_sample(voxel)
    pc, _ = pc.remove_statistical_outlier(20, 2.0)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=voxel * 4, max_nn=30))
    pc.orient_normals_towards_camera_location(np.asarray(pc.points).mean(0) + [0, 0, 50])  # 대략 위를 향하게
    mesh, _ = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=depth)
    # Poisson 은 빈 곳(하늘 등)까지 막을 친다: 실제 점에서 먼 면은 지운다
    tree = o3d.geometry.KDTreeFlann(pc)
    v = np.asarray(mesh.vertices)
    far = np.array([np.sqrt(tree.search_knn_vector_3d(p, 1)[2][0]) > max_dist for p in v])
    mesh.remove_vertices_by_mask(far)
    mesh.remove_degenerate_triangles()
    mesh.remove_unreferenced_vertices()
    if len(mesh.triangles) > target_tris:
        mesh = mesh.simplify_quadric_decimation(target_tris)
    mesh.compute_vertex_normals()
    return mesh


def write_usd(path, mesh, visible=False):
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt
    stage = Usd.Stage.CreateNew(path)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(root.GetPrim())
    m = UsdGeom.Mesh.Define(stage, '/World/LidarCollision')
    v, f = np.asarray(mesh.vertices, np.float32), np.asarray(mesh.triangles, np.int32)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(f)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.reshape(-1)))
    m.CreateDisplayColorAttr([Gf.Vec3f(0.6, 0.6, 0.6)])
    lo, hi = v.min(0), v.max(0)
    m.CreateExtentAttr([Gf.Vec3f(*lo.tolist()), Gf.Vec3f(*hi.tolist())])
    if not visible:   # 3DGS 가 보이고 메시는 충돌만
        m.CreateVisibilityAttr(UsdGeom.Tokens.invisible)
    UsdPhysics.CollisionAPI.Apply(m.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(m.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.none)  # 정적 삼각형 메시
    m.GetPrim().SetCustomDataByKey('source', 'livox_ws/gs/tools/export_isaac.py')
    stage.GetRootLayer().Save()
    return lo, hi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--from-dataset', help='export_dataset.py 출력 폴더 (points.ply 사용)')
    src.add_argument('--pcd', help='FAST-LIO 맵 PCD')
    ap.add_argument('--gravity-from-dataset', help='--pcd 일 때 중력 정렬 행렬을 가져올 데이터셋')
    ap.add_argument('-o', '--out', required=True)
    ap.add_argument('--voxel', type=float, default=0.05)
    ap.add_argument('--visible', action='store_true', help='메시를 보이게 (확인용)')
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    xyz = read_points(args)
    mesh = build_mesh(xyz, args.voxel)
    o3d.io.write_triangle_mesh(os.path.join(args.out, 'collision.ply'), mesh)
    lo, hi = write_usd(os.path.join(args.out, 'collision.usda'), mesh, args.visible)
    print(f'점 {len(xyz):,} -> 삼각형 {len(mesh.triangles):,}, 범위 {np.round(lo, 1)} ~ {np.round(hi, 1)} m -> {args.out}')


if __name__ == '__main__':
    main()

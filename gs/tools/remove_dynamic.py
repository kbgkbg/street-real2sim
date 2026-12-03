"""맵에서 잠깐 있었던 것(지나간 차 · 사람, 첫 바퀴엔 있고 둘째 바퀴엔 없는 차)을 지운다.

두 바퀴 녹화를 한 맵에 쌓으면 그 사이 움직인 것이 '유령'으로 남는다. 3DGS(사진)엔 안 보이는데 충돌 메시에는 있어서
로봇이 허공에 박혔다. 레이 통과(free-space) 검사로 찾는다:
- 맵을 10 cm 칸으로 나누고, 실제 라이다 레이(lidar_twin_check.py rays 로 뽑은 수백만 개)가 칸에 '멈춘' 수(hit)와
  칸을 '뚫고 지나간' 수(pass)를 GPU 로 센다. 레이 끝 0.25 m 앞까지만 지나간 것으로 친다.
- 벽 · 그대로 있던 차는 늘 레이가 멈추고, 떠난 차 · 지나간 사람은 다른 순간의 레이가 그 자리를 뚫고 지나간다.
- 단순히 많이 뚫린 칸을 지우면 벽 표면도 지워졌다(벽을 스치는 레이가 표면 칸을 지나감). 그래서 시간을 본다:
  벽은 두 바퀴 내내 여러 30초 칸에서 맞고, 떠난 차 · 지나간 차는 잠깐(30초 칸 3개 이하)만 맞고 다른 시간대엔 뚫린다.
  잠깐만 맞았고 다른 시간대 2개 이상에서 뚫린 칸, 바닥 위 0.15 m 넘는 칸의 점을 지운다.

사용 (gs/.venv): python remove_dynamic.py <GLIM 맵.pcd> <rays.npz> <출력 pcd>
"""
import sys
import time

import numpy as np
import open3d as o3d
import torch

pcd_in, rays, pcd_out = sys.argv[1:4]
V = 0.10
dev = 'cuda'
t0 = time.time()
P = np.asarray(o3d.io.read_point_cloud(pcd_in).points)
lo = P.min(0) - 1.0
dims = np.ceil((P.max(0) + 1.0 - lo) / V).astype(np.int64)

def key_np(x):
    i = np.floor((x - lo) / V).astype(np.int64)
    return (i[:, 0] * dims[1] + i[:, 1]) * dims[2] + i[:, 2]

pk = key_np(P)
occ, pinv = np.unique(pk, return_inverse=True)                  # 점이 있는 칸
occ_t = torch.from_numpy(occ).to(dev)
# 칸마다 바닥 위 높이: 0.2 m 기둥(xy)마다 5% 높이를 바닥으로
xy = np.floor((P[:, :2] - lo[:2]) / 0.2).astype(np.int64)
ck = xy[:, 0] * (dims[1] + 1) + xy[:, 1]
o_ = np.lexsort((P[:, 2], ck)); ks, zs = ck[o_], P[o_, 2]
st = np.r_[0, np.nonzero(np.diff(ks))[0] + 1]; cnt = np.diff(np.r_[st, len(ks)])
gmap = dict(zip(ks[st].tolist(), zs[st + (cnt * 0.05).astype(int)].tolist()))
ground = np.array([gmap[k] for k in ck])
print(f'맵 점 {len(P):,}, 칸 {len(occ):,}, 준비 {time.time() - t0:.0f}s', flush=True)

z = np.load(rays)
o_all, d_all, r_all, t_all = z['o'], z['d'], z['r'], z['t']
BIN = 30.0                                                         # 30 초 칸
tb_all = ((t_all - t_all.min()) // BIN).astype(np.int64)
NB = int(tb_all.max()) + 1
lo_t = torch.tensor(lo, device=dev); dims_t = torch.tensor(dims, device=dev)

def keys_t(x):
    i = torch.floor((x - lo_t) / V).long()
    ok = (i >= 0).all(1) & (i < dims_t).all(1)
    return (i[:, 0] * dims_t[1] + i[:, 1]) * dims_t[2] + i[:, 2], ok

def occ_index(k):
    j = torch.searchsorted(occ_t, k).clamp(max=len(occ) - 1)
    m = occ_t[j] == k
    return j, m

hit_pairs, pass_pairs = [], []
pass_n = torch.zeros(len(occ), dtype=torch.int64, device=dev)
STEP, B = 0.05, 40000
for s in range(0, len(r_all), B):
    o = torch.from_numpy(o_all[s:s + B]).float().to(dev)
    d = torch.from_numpy(d_all[s:s + B]).float().to(dev)
    r = torch.from_numpy(r_all[s:s + B]).float().to(dev)
    tb = torch.from_numpy(tb_all[s:s + B]).to(dev)
    k, ok = keys_t(o + d * r[:, None])
    j, m = occ_index(k[ok])
    hit_pairs.append(torch.unique(j[m] * NB + tb[ok][m]))
    n = int(torch.ceil((r.max() - 0.25) / STEP).item())
    for c in range(0, n, 200):
        t = 0.3 + STEP * torch.arange(c, min(n, c + 200), device=dev).float()
        valid = t[None, :] < (r[:, None] - 0.25)
        pts = (o[:, None, :] + d[:, None, :] * t[None, :, None])[valid]
        tbs = tb[:, None].expand(-1, len(t))[valid]
        kk, okk = keys_t(pts)
        j, m = occ_index(kk[okk])
        jj, tt = j[m], tbs[okk][m]
        pass_n.index_add_(0, jj, torch.ones_like(jj))
        pass_pairs.append(torch.unique(jj * NB + tt))
    if len(pass_pairs) > 50:
        pass_pairs = [torch.unique(torch.cat(pass_pairs))]
    if (s // B) % 25 == 0:
        print(f'  레이 {min(s + B, len(r_all)):,}/{len(r_all):,} {time.time() - t0:.0f}s', flush=True)

hp = torch.unique(torch.cat(hit_pairs)); pp = torch.unique(torch.cat(pass_pairs))
hit_bins = torch.bincount(hp // NB, minlength=len(occ))                       # 몇 개의 30초 칸에서 맞았나
pp_out = pp[~torch.isin(pp, hp)]                                               # 맞은 시간대 말고 다른 시간대에 뚫림
pass_other_bins = torch.bincount(pp_out // NB, minlength=len(occ))
hit_bins, pass_other_bins, pass_n = hit_bins.cpu().numpy(), pass_other_bins.cpu().numpy(), pass_n.cpu().numpy()
# 유령: 잠깐만(30초 칸 3개 이하) 맞았고, 다른 시간대 2개 이상에서 레이가 뚫고 지나감
dyn_cell = (hit_bins >= 1) & (hit_bins <= 3) & (pass_other_bins >= 2) & (pass_n >= 5)
dyn = dyn_cell[pinv] & (P[:, 2] - ground > 0.15)
print(f'녹화 {NB} 칸(30초), 유령 칸 {dyn_cell.sum():,} / {len(occ):,}, 지운 점 {dyn.sum():,} / {len(P):,} ({dyn.mean() * 100:.1f}%), {time.time() - t0:.0f}s', flush=True)
o3d.io.write_point_cloud(pcd_out, o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P[~dyn])))
np.save(pcd_out.replace('.pcd', '_removed.npy'), P[dyn].astype(np.float32))

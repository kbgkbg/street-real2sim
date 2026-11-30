#!/bin/bash
# 현장 기록 하나로 3DGS 만들기: 시간·외부 파라미터 맞추기 -> 데이터셋 -> 학습
#
#   ~/livox_ws/gs/make_3dgs.sh <rosbag 폴더> <아이패드 세션 폴더> <맵.pcd> [학습 반복 수, 기본 30000]
#
# 예) ~/livox_ws/gs/make_3dgs.sh ~/livox_ws/bags/field_20261202_101500 \
#        ~/livox_ws/captures_ipad/20261202_101530 ~/livox_ws/maps/field_20261202_101500.pcd
# 결과: ~/livox_ws/gs/runs/<세션 이름>/point_cloud.ply  (SuperSplat 등 3DGS 뷰어에서 열기)
#       ~/livox_ws/gs/runs/<세션 이름>/isaac/collision.usda  (Isaac Sim 충돌 메시, 3DGS 와 같은 좌표)
# 이어 찍기로 구간이 나뉘었으면 먼저: python3 tools/merge_segments.py ~/livox_ws/logs/field_<시각>  -> bag.npz, map.pcd 를 넣는다
# rosbag 폴더를 주면 먼저 루프 보정(loop_close.py)을 한다: 이미 지나간 곳을 다시 지나간 데가 있으면 쌓인 오차(특히 높이)를 편다.
#   이때 맵은 보정된 자세로 다시 쌓은 것을 쓴다 (주어진 맵.pcd 대신). 끄려면 NO_LOOP=1
# POSE_OPT=1 이면 학습 중 사진 자세도 같이 고친다 (check_map.py 결과가 3~10 cm 일 때)
set -euo pipefail
BAG=$(realpath "$1"); SES=$(realpath "$2"); PCD=$(realpath "$3"); ITERS=${4:-30000}
GS=$HOME/livox_ws/gs
NAME=$(basename "$SES")
DATA=$GS/data/$NAME
RUN=$GS/runs/$NAME

set +u; source $HOME/livox_ws/env.sh; set -u   # rosbag2_py (시스템 python)
if [ -d "$BAG" ] && [ -z "${NO_LOOP:-}" ]; then
  echo "[3dgs] 0/4 루프 보정 -> $DATA/loop"
  python3 $GS/tools/loop_close.py "$BAG" -o "$DATA/loop"
  BAG=$DATA/loop/bag.npz; PCD=$DATA/loop/map.pcd
fi
echo "[3dgs] 1/4 시간·외부 파라미터 맞추기"
python3 $GS/tools/calib_sync.py "$BAG" "$SES"
echo "[3dgs] 2/4 데이터셋 만들기 -> $DATA"
python3 $GS/tools/export_dataset.py "$BAG" "$SES" "$PCD" -o "$DATA"
echo "[3dgs] 3/4 학습 ($ITERS 회) -> $RUN"
export PATH=$GS/.venv/bin:/usr/local/cuda-12.8/bin:$PATH TORCH_CUDA_ARCH_LIST=12.0  # ninja, nvcc (gsplat 첫 실행 때 CUDA 컴파일)
$GS/.venv/bin/python -u $GS/tools/train_gs.py "$DATA" -o "$RUN" --iters "$ITERS" ${POSE_OPT:+--pose-opt}
echo "[3dgs] 4/4 Isaac Sim 충돌 메시 -> $RUN/isaac"
$GS/.venv/bin/python $GS/tools/export_isaac.py --from-dataset "$DATA" -o "$RUN/isaac"
if [ -x $HOME/env_isaacsim/bin/python ]; then
  echo "[3dgs] 5/5 Isaac Sim 장면 (3DGS + 충돌 + 조명 한 파일) -> $RUN/isaac/scene.usdc"
  $HOME/env_isaacsim/bin/python $GS/tools/isaac_scene.py "$RUN"
fi

# 3DGS (Phase 5): 아이패드 사진 + 라이다 자세로 Gaussian Splatting

라이다(Mid-360S)에는 카메라가 없어서, 아이패드 카메라로 사진을 찍고 FAST-LIO 자세를 사진마다 붙여 학습한다.
아이패드와 라이다는 **한 몸으로 단단히 고정**해야 한다 (둘 사이 위치 관계를 한 번 구해서 계속 쓰기 때문).

## 흐름

```
현장   라이다 -> 아이패드 앱(중계) -> 워크스테이션: rosbag + FAST-LIO 맵 (run_field.sh)
       아이패드 앱 '촬영' 탭: 사진(JPEG) + ARKit 자세 + IMU 를 아이패드에 저장
집     앱 '올리기' -> capture_upload_server.py -> ~/livox_ws/captures_ipad/<세션>
       make_3dgs.sh <rosbag> <세션> <맵.pcd>
         1. calib_sync.py    시간차 + 카메라-라이다 위치 관계
         2. export_dataset.py 사진마다 자세, 흔들린 사진 제외, 시작 점구름
         3. train_gs.py       gsplat 학습 -> point_cloud.ply
```

## 시간 맞추기와 위치 관계를 어떻게 구하나

- **시간차** (`t_lidar = t_ipad + offset`)
  1. 대략: 아이패드의 (벽시계, uptime) 짝과 rosbag의 (수신 시각, 라이다 시각)을 비교한다. 오차는 수백 ms 정도다.
  2. 정밀: 두 IMU의 **회전 속도 크기**를 ±3초 범위에서 상호상관한다. 회전 크기는 두 기기의 방향 차이와 무관해서 방향을 몰라도 맞출 수 있다.
- **카메라-라이다 위치 관계** (`T_body_cam`)
  - ARKit 카메라 자세와 FAST-LIO 자세가 둘 다 실제 미터 단위라서, 상대 운동끼리 hand-eye(`BX = XA`)로 풀 수 있다.
  - 촬영할 때 여러 방향으로 돌려야 정확해진다.
- 합성 시험 (`tools/test_calib_sync.py`, `tools/test_pipeline.py`) 결과:
  - 시간차 오차 0.05~0.24 ms
  - 위치 관계: 회전 0.005°, 위치 1.3 mm
  - 데이터셋 자세 오차 1.3 mm

## 촬영 요령

- 시작 직후 3~5초 동안 기기를 여러 방향(위아래, 좌우, 비틀기)으로 흔들어 준다. IMU 상관과 hand-eye 정확도가 좋아진다.
- 천천히 걷는다. 번짐이 1.5 px(원본 해상도 기준)를 넘는 사진은 자동으로 빠진다. 기준은 라이다 IMU 회전 속도 × 노출 시간 × 초점거리다.
- 같은 곳을 여러 각도에서 찍는다. 3DGS는 시점이 다양할수록 좋다.
- 사진 간격 기본값은 0.3초(약 3장/초)이고, 1920×1440 JPEG 기준으로 시간당 약 4 GB가 아이패드에 쌓인다.

## 환경

- `~/livox_ws/gs/.venv`: torch 2.11 + CUDA 12.8 (RTX 5090 sm_120), gsplat 1.5.3
  - 첫 실행 때 gsplat CUDA 코드를 JIT 컴파일한다 (몇 분 걸림, 이후 캐시 사용).
- `calib_sync.py`, `export_dataset.py`는 rosbag2를 읽으므로 **시스템 python3 + ROS 환경**에서 돈다.
- `train_gs.py`만 venv에서 돈다. `make_3dgs.sh`가 알아서 나눠 실행한다.

## 결과 보기

- `runs/<세션>/point_cloud.ply`: 표준 3DGS 형식이다. 브라우저 SuperSplat(playcanvas.com/supersplat/editor)에 끌어다 놓으면 보인다 (파일은 로컬에서만 열림).
- `runs/<세션>/renders/*_gt_vs_render.jpg`: 검증용 사진(왼쪽)과 렌더링 결과(오른쪽) 비교.

## 2026-12-01 시험 기록

- 합성 방 120장, 5,000회, 45초: 검증 PSNR 24.7 dB. 정답 사진에 점 렌더링 구멍이 있어서 수치는 낮게 나오지만, 렌더링은 깨끗하다 (`runs/synthetic/renders`).
- 합성 촬영 세션 → 시간·hand-eye → 데이터셋 → 학습까지 전체 통과 (`data/pipeline_test`, `runs/pipeline_test`).
- 실제 아이패드 사진으로는 아직 안 해봤다.

## 중력 정렬 (2026-12-01)
- `export_dataset.py` 가 rosbag 전체 IMU 가속도로 '위' 방향을 구해 자세와 점구름을 z-위로 세운다 (Isaac Sim 은 z-위). 회전 행렬은 transforms.json 의 `gravity_align`.
- 시험: 90도 누운 장착을 흉내 낸 합성 데이터에서 정렬 후 위 방향 오차 0.05도.
- 촬영 시작 때 1~2초는 가만히 있다가 흔든다 (FAST-LIO 초기화가 정지 상태를 가정).

## 추가 도구 (2026-12-01 저녁)
- `tools/check_map.py <rosbag>`: 왕복한 곳에서 같은 면이 얼마나 어긋났는지 (점-면 거리). 3 cm 이하 좋음 / 3~10 cm `POSE_OPT=1` / 10 cm 넘으면 loop closure 필요.
  합성 시험: 어긋남 0 / 6 / 20 cm → 잰 값 1.6 / 3.6 / 13.8 cm (면 방향 성분만 잼).
- `tools/loop_close.py <rosbag> -o <출력>`: 루프 보정. 이미 지나간 곳을 다시 지나간 데(교차로, 왕복, 한 바퀴. 출발점일 필요 없음)를 찾아 ICP 로 맞추고, 자세 그래프로 오차를 경로 전체에 편다 -> bag.npz + map.pcd. `make_3dgs.sh` 가 rosbag 폴더를 받으면 자동으로 먼저 돌린다 (`NO_LOOP=1` 로 끔). 겹치는 곳이 없는 경로는 루프로는 못 고치고, 아이패드 기압계 고도(앱 v5, `logs/altitude/*.csv`)가 있으면 20 m 마다 높이 차를 기압계에 맞춘다 (`--no-alt` 로 끔). 합성 기압 고도 시험: 루프 없는 150초 구간 높이 오차 5.1 m -> 0.7 m. 2026-12-01 동네 한 바퀴(218 m): 출발점 높이 차 6.25 m -> 0, 맵 어긋남 10.5 -> 7.4 cm.
- `tools/merge_segments.py logs/field_<시각>`: 이어 찍기로 나뉜 구간을 한 좌표로 합침 (bag.npz + map.pcd). 발산 부분은 자르고 그 구간 맵은 발산 전 스캔으로 다시 쌓음. calib_sync/export 는 .npz 를 rosbag 대신 받는다.
- `train_gs.py --pose-opt` (`POSE_OPT=1 make_3dgs.sh ...`): 사진별 자세 보정. 합성 시험에서 2 cm 잡음 자세 오차 3.2 → 1.5 cm. 고친 자세는 poses_refined.json.
- `tools/export_isaac.py`: 라이다 점 → Poisson 메시 → collision.usda (Z-위, 미터, PhysicsCollisionAPI, 기본은 안 보이게). make_3dgs.sh 4단계로 자동.
  3DGS 자체를 Isaac Sim(NuRec, USDZ)으로 바꾸는 건 아직 안 함: 이 PC 에 Isaac Sim 이 없어서 확인 불가. NVIDIA 3DGRUT 의 변환 도구를 쓸 예정.

## Isaac Sim 6.1 에 넣기 (2026-12-02 확인)

`make_3dgs.sh` 마지막 단계가 `runs/<세션>/isaac/scene.usdc` 를 만든다 (`tools/isaac_scene.py`, Isaac Sim 안의 3DGS 변환기 사용).
- `/Gaussians`: 3DGS (ParticleField3DGaussianSplat), `/World/LidarCollision`: 충돌 메시(안 보임), `/Environment/Sky`: 하늘 조명. z-위, 미터.
- Isaac Sim 에서 3DGS 를 보려면 렌더 설정 `/rtx/geometry/gaussian/enabled = true` (기본 꺼짐). 3DGS 도 빛을 받아야 보인다.
- 3DGS 를 reference/subLayer 로 끌어오면 안 그려져서 한 파일로 합친다.
- 확인: `~/env_isaacsim/bin/python tools/isaac_render_check.py runs/<세션>/isaac data/<세션>` -> 사진과 같은 자리에서 렌더해 나란히 저장.

## GLIM 궤적 (2026-12-02~)

FAST-LIO 가 미끄러지는 녹화도 GLIM(ros-jazzy-glim-ros-cuda13.1)은 또렷하게 잡는다. 두 바퀴 오차: 높이 2.0 cm, 수평 2.5 cm, 각도 0.22도 (중앙).
1. `python3 ~/livox_ws/tools/livox_to_pc2.py bags/<구간> -o bags/<구간>_pc2` (Livox CustomMsg -> PointCloud2, IMU 정렬)
2. `ros2 run glim_ros glim_rosbag bags/<구간>_pc2 --ros-args -p config_path:=$HOME/livox_ws/glim_config -p auto_quit:=true -p dump_path:=<덤프>`
3. traj_imu.txt 를 bag.npz 의 odom 으로 넣고 calib_sync / export_dataset / sfm_refine.py(사진 자세 다듬기) / train_gs.py --sky 100000.

## GPS 맞추기

`tools/gps_align.py <bag.npz> --traj traj_imu.txt -o <출력>` -> geo.json(맵 원점 위도/경도, 북쪽 방향), track.kml.
GPS 는 앱 v6 부터 logs/gps/*.csv 에 쌓인다. 합성 시험(점마다 3 m + 흐르는 오차): 원점 0.6 m, 방향 1.9도 오차 (표시 ±값의 2~3배로 볼 것).

## 한 번에: 녹화 -> Isaac Sim (`tools/pipeline.py`, 2026-12-02)

```
source ~/livox_ws/env.sh
python3 ~/livox_ws/gs/tools/pipeline.py ~/livox_ws/bags/<구간> ~/livox_ws/captures_ipad/<세션>
```
단계: pc2 -> glim -> bag -> map(GLIM 맵) -> sync -> dataset -> sfm(GPU) -> train(구역, SelectiveAdam) -> isaac(scene_parts.usdc).
있는 결과는 건너뛴다. `--from <단계>` 다시, `--only <단계>` 그 단계만. CAM_T, CROP_BOTTOM, CHUNK_PHOTOS 환경변수.
이어 찍기로 구간이 나뉜 녹화는 아직 지원 안 함 (구간 하나).

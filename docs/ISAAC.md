# Isaac Sim 에 골목 넣기

골목 한 블록(약 130 × 110 m)을 Isaac Sim 6.1 장면 하나로 만드는 과정과, 그 과정에서 막혔던 것들.
결과 파일은 `gs/runs/<세션>/isaac/scene_parts.usdc` 하나 (2.7 GB). 좌표는 중력 기준 z-위, 미터.

```
scene_parts.usdc
├─ /World/Gaussians_0 … _7/gaussians   보이는 것: 3DGRUT 3DGS 구역 8개 (가우시안 1,136만 개)
├─ /World/LidarCollision                부딪히는 것: 라이다 맵으로 만든 삼각형 메시 150만 개 (안 보이게, 충돌만)
├─ /World/GaussianCollision             메시 빈 곳을 메운 충돌 상자 3천 개 + 스무딩한 바닥 높이장 (0.2 m 칸, 안 보이게)
└─ /Environment/Sky                     DomeLight (없으면 3DGS 가 안 보임)
```

## 순서

| 단계 | 하는 일 | 도구 |
| --- | --- | --- |
| 1 | 카메라 위치 k-means 로 8구역. 구역마다 사진 + 그 구역 SfM 점으로 COLMAP 폴더를 만들고 3DGRUT(3DGRT) 학습 | `gs/tools/train_chunks_3dgrut.py` |
| 2 | 3DGRUT 결과를 표준 3DGS USD 로 내보내기 (`export_usd --format standard --no-cameras --no-background --no-transform --up-axis z`). `--no-transform` 이라 우리 맵 좌표 그대로 | 같은 도구 |
| 3 | 구역 경계를 8 m 겹쳐 학습했으니, 자기 구역(가장 가까운 구역 중심)에 있는 가우시안만 + 투명도 0.05 초과만 남겨 `part_<k>.usdc` | 같은 도구 (Isaac Sim python 으로 실행) |
| 4 | 충돌 메시: GLIM 전체 맵(4 cm 복셀)에서 들고 걸은 사람 몸 제거 → 법선을 본 라이다 쪽으로 → Poisson depth 11 → 점에서 12 cm 넘게 떨어진 면 제거 → 150만 삼각형 → `PhysicsCollisionAPI` + `PhysicsMeshCollisionAPI`(approximation none), 안 보이게 | `gs/tools/build_collision_mesh.py` (처음엔 `export_isaac.py`) |
| 4a | 라이다 메시에서 들고 걸은 사람 지우기: 걸은 길 0.5 m 안, 바닥보다 위 삼각형 제거 | `gs/tools/clear_walked_path.py` |
| 4b | 메시 빈 곳 메우기: 웹 데모 충돌 격자(라이다 + 3DGS 로 판단한 장애물)와 비교해 메시에 로봇 높이(0.3~1.5 m) 면이 없는 칸에 상자 | `gs/tools/collision_gaps.py`, `isaac_fill_collision.py` |
| 4c | 유령 지우기: 실제 라이다 레이로 맵의 10 cm 칸마다 '맞음 / 뚫고 지나감'을 30초 단위로 세어, 잠깐만 맞고 다른 시간대엔 뚫린 칸(떠난 차 · 지나간 사람)의 점을 지움(2.1%). 남은 것 중 도로 위인데 3DGS 에 아무것도 안 보이는 칸(970칸)의 로봇 높이 삼각형(6,430개)도 지움 | `gs/tools/remove_dynamic.py`, `build_web_demo.py --ghost-out`, `clear_walked_path.py ... ghost.npz` |
| 4d | 그래도 박히는 곳은 손으로: Blender 로 `collision.ply` 를 열어 면을 지우고 내보내면, 지운 삼각형을 찾아 충돌 USD · 웹 데모 격자 · 메운 상자에 반영 (아래 '손으로 지우기') | `gs/tools/apply_manual_erase.py` |
| 5 | 구역 USD 마다 프림 경로를 `/World/Gaussians_<k>` 로 바꿔 복사 + 충돌 메시 + DomeLight → 한 파일로 합치기(flatten) | `gs/tools/isaac_scene.py` |
| 6 | 학습에 쓴 사진과 같은 자리 · 같은 렌즈로 렌더해 사진과 나란히 비교 | `gs/tools/isaac_render_check.py` |
| 8 | 로봇 몰기: WASD 로 바퀴 로봇을 몰면 충돌 메시에 막힌다. `--auto` 는 걸은 경로를 자동으로 따라가며 막히는 곳을 센다 | `gs/tools/isaac_drive.py` |
| 7 | Isaac Sim 창으로 열기: 3DGS 그리기 켜기, 장면 선택 안 되게, DLSS 성능 모드, 사진 위치에 카메라 | `gs/tools/isaac_open.py` |

한 번에: `python3 gs/tools/pipeline.py <녹화> <아이패드 세션> --from train` (8 train, 9 isaac 단계).

```bash
gs/.venv/bin/python gs/tools/collision_gaps.py gs/runs/<세션>/isaac/collision.ply docs/demo gs/runs/<세션>/isaac/gs_fill.npz
~/env_isaacsim/bin/python gs/tools/isaac_fill_collision.py gs/runs/<세션>/isaac
~/env_isaacsim/bin/python gs/tools/isaac_scene.py gs/runs/<세션> "gs/runs/<세션>/isaac/part_*.usdc" scene_parts.usdc
SCENE=scene_parts.usdc ~/env_isaacsim/bin/python gs/tools/isaac_render_check.py gs/runs/<세션>/isaac gs/data/<세션> 1239 2062
SCENE=scene_parts.usdc ~/env_isaacsim/bin/python gs/tools/isaac_open.py gs/runs/<세션>
```

## 결과 (2026-12-02 낮 촬영)

| 구역 | 학습 사진 | 검증 PSNR | 남긴 가우시안 (학습 결과 중) |
| --- | --- | --- | --- |
| 0 | 539 | 21.68 dB | 149만 (519만) |
| 1 | 439 | 21.33 dB | 149만 (492만) |
| 2 | 689 | 22.12 dB | 110만 (560만) |
| 3 | 818 | 22.43 dB | 168만 (527만) |
| 4 | 500 | 21.82 dB | 128만 (533만) |
| 5 | 525 | 21.04 dB | 183만 (554만) |
| 6 | 413 | 21.86 dB | 119만 (470만) |
| 7 | 436 | 21.91 dB | 131만 (512만) |

- 구역당 학습 약 35분 (원본 해상도, 30,000회). 8구역 약 4시간 40분.
- 같은 구역 3 을 gsplat 으로 학습하면 19.24 dB. 3DGRUT 는 Isaac Sim 과 같은 레이 트레이싱으로 학습해서 Isaac Sim 렌더가 확실히 선명하다 ([비교 그림](img/gsplat_vs_3dgrut.jpg)).
- 메시와 3DGS 가 맞는지: 3DGS 렌더 위에 라이다 맵 점을 같은 카메라로 투영해 봤을 때 평균 어긋남 1 cm 미만 (한쪽으로 밀린 것 없음).

## 디지털 트윈 검증: 실제 라이다 vs 트윈 안의 가상 라이다

실제 녹화에서 스캔 40개(경로 전체에 고르게, 스캔당 4,000 레이)를 골라, 레이마다 그 순간의 센서 위치(GLIM 궤적)에서 같은 방향으로
트윈의 충돌 기하에 PhysX 레이를 쏴서 가상 거리와 실제 거리를 비교했다 (`gs/tools/lidar_twin_check.py`).
"로봇이 그 자리에서 트윈 안의 라이다로 본 세상이 실제와 얼마나 같은가"를 레이 하나하나로 잰 것.

![실제 vs 가상 라이다](img/twin_check.png)

| | 처음 메시 (줄인 맵 50만 점, 30만 삼각형) | 다시 만든 메시 (전체 맵, 150만 삼각형) |
| --- | --- | --- |
| 트윈에서 맞은 레이 | 87.8% | **99.1%** |
| 거리 차 중앙값 | 5.3 cm | **2.6 cm** |
| 10 cm 안 | 69.7% | **82.5%** |
| 빈 곳을 메운 상자 | 14,487 칸 | 3,072 칸 |
| 바닥 (0.3 m 아래) 중앙값 | 4.6 cm | 2.0 cm |
| 로봇 높이 (0.3~2 m) 중앙값 | 41 cm | 5.8 cm |

- 첫 검증에서 라이다 메시 자체는 중앙값 4 cm 로 정확했는데, 메시가 성겨서 생긴 빈 곳을 메운 0.2 m 상자가 76 cm 로 크게 틀렸다 → 메시를 다시 만듦 (`build_collision_mesh.py`): 전체 맵에서 들고 걸은 사람 몸을 먼저 지우고, 법선을 '그 점을 본 라이다 위치' 쪽으로 (예전엔 50 m 하늘 쪽이라 벽 법선이 엉망), Poisson depth 11.
- 남은 오차: 레이의 약 7% 는 트윈이 실제보다 먼저 막는다 (주로 로봇 높이 1 m 안팎). 녹화 중 움직인 차 · 사람이 다른 바퀴에서 맵에 들어간 것, 남은 상자로 보인다.
- 주의: 메시를 같은 녹화로 만들었으니 독립 검증은 아니고, '트윈이 측정을 얼마나 잘 재현하나'다. 다른 날 다시 찍은 녹화로 `rays` 를 만들면 독립 검증이 된다.

```bash
python3 gs/tools/lidar_twin_check.py rays <녹화> gs/data/<세션>/glim_bag.npz <출력>          # source env.sh 후
~/env_isaacsim/bin/python gs/tools/lidar_twin_check.py cast gs/runs/<세션>/isaac <출력>
gs/.venv/bin/python gs/tools/lidar_twin_check.py report <출력>
```

## 로봇 몰기

```bash
~/env_isaacsim/bin/python gs/tools/isaac_drive.py gs/runs/<세션>            # 창: W/S 앞뒤, A/D 회전, Shift 빠르게, C 위에서, R 처음 자리
~/env_isaacsim/bin/python gs/tools/isaac_drive.py gs/runs/<세션> --auto     # 시험: 걸은 경로 자동 주행, 25 m 마다 캡처
```

로봇은 물리 몸체 없이 위치만 옮기고(캐릭터 컨트롤러처럼), PhysX 질의로 충돌을 본다: 바닥은 로봇 가운데 + 네 모서리로 레이를 쏴서 가장 높은 면, 몸통은 바닥 위 0.25~0.6 m 상자를 overlap 으로 검사. 넘어지거나 튀지 않는다.

걸은 경로 자동 주행 결과: 처음엔 0.1 m 에서 멈췄고, 아래 네 가지를 고친 뒤 446 m 를 따라가며 막힌 곳 1곳. 충돌 메시를 다시 만든 뒤(아래 검증) **447 m, 막힌 곳 0곳**.

![Isaac Sim 로봇 주행](img/isaac_drive.jpg)

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| 출발 2.8 m 앞에서 멈춤 | 라이다 메시에 걸은 길 바닥이 없음 (들고 걸은 사람 발밑은 라이다가 바닥을 거의 못 봄) | 웹 데모의 스무딩한 바닥 격자를 충돌 바닥(높이장)으로 깜 |
| 출발점 근처 좁은 길에서 8곳 막힘 | 들고 걸은 사람 몸이 찍혀 걸은 길 위에 벽 같은 면 | `clear_walked_path.py` 로 1,122 삼각형 지움 |
| 평평한 곳에서 막힘 | 바닥 두 겹(라이다 바닥 + 스무딩 바닥, 약 10 cm 차) 중 낮은 쪽에 맞춘 몸통이 옆의 높은 바닥에 걸림 | 네 모서리 중 가장 높은 바닥 + 몸통을 바닥 위 25 cm 부터 |
| 도로 한가운데 허공에 박힘 | 첫 바퀴엔 있다 떠난 차 · 지나간 차가 충돌 메시에 남음 (3DGS 엔 안 보임) | 4c 유령 지우기, 남은 몇 곳은 4d Blender 로 손으로 |
| 간판 · 차양 밑에서 막힘 | 바닥 레이를 1.5 m 위에서 쏴서 1.4 m 높이 간판을 바닥으로 읽음 | 턱 한계 바로 위(0.45 m)에서 쏨, 시작 바닥은 가장 아래 면 |

### 손으로 지우기 (Blender)

자동 규칙에 안 걸리고 계속 박히는 곳은 직접 지운다. Isaac Sim 에는 메시 면 편집이 없어서 Blender 를 쓴다.

1. Isaac 에서 박힌 곳 확인: Stage 패널에서 `LidarCollision`(라이다 메시) · `GaussianCollision`(메운 상자 · 바닥) 눈 아이콘을 켜서 보이게, `World/Robot` 의 Translate 로 좌표를 적는다.
2. Blender: File → Import → Stanford PLY 로 `isaac/collision.ply` (좌표 그대로, Z 위). N 패널 3D Cursor 에 좌표 → View → Align View → Center View to Cursor. Shift + ` 걷기 모드(WASD)가 편하다.
3. 편집 모드(Tab) → 3(면) → Alt+Z(X-ray) → 옆에서 보며 B 박스 선택, 바닥은 Ctrl+B 로 빼기 → X → Faces. Alt+B 로 주변만 남기면 보기 편하다.
4. 메시를 선택한 채 File → Export → Stanford PLY 로 `collision.ply` 에 저장 (**Selected Only 켜기**: 안 켜면 Blender 기본 큐브가 같이 나가 원점에 2 m 벽이 생긴다. apply_manual_erase.py 가 걸러내긴 함), 그리고:

```bash
gs/.venv/bin/python gs/tools/apply_manual_erase.py gs/runs/<세션>/isaac gs/runs/<세션>/isaac/collision.ply docs/demo
~/env_isaacsim/bin/python gs/tools/isaac_scene.py gs/runs/<세션> "gs/runs/<세션>/isaac/part_*.usdc" scene_parts.usdc
```

![Blender 로 유령 지우기](img/blender_manual_erase.jpg)

## 막혔던 것

| 증상 | 원인 | 해결 |
| --- | --- | --- |
| 3DGS 가 하나도 안 보임 | 렌더 설정 `/rtx/geometry/gaussian/enabled` 가 기본 꺼짐 | 켜고 연다 (`isaac_open.py`, `isaac_render_check.py`) |
| 켜도 검게 안 보임 | 3DGS 도 빛을 받아야 보임 | DomeLight 추가 |
| 3DGS 를 다른 파일에서 reference / subLayer 로 끌어오면 안 그려짐 | Isaac Sim 6.1 동작 | 한 파일로 합침 (flatten) |
| 가우시안 2,000만 개를 프림 하나에 넣으면 안 그려짐 (600만 개는 됨) | 프림 하나 크기 한계로 보임 | 구역별 프림 8개 |
| 3DGRUT 구역 8개를 합쳤는데 구역 0 만 보임 | 내보낸 파일이 모두 같은 경로(`/World/Gaussians/gaussians`)라 합칠 때 덮어씀 | 구역마다 `/World/Gaussians_<k>` 로 복사 (`isaac_scene.py`) |
| 가지치기 후 장면이 찢어짐 | 투명도 0.1 이상까지 뺌 | 0.05 이하만 뺌 (손해 거의 없음, 0.1 부터 -2.4 dB) |
| 화면을 클릭하면 주황 테두리 + 심한 렉 | 수백만 가우시안이 한 물체라 전체가 선택되고 그 테두리를 그림 | 장면 프림을 선택 안 되게, DLSS 성능 모드 |
| Replicator 로 렌더를 저장하면 3DGS 가 빠짐 | Isaac Sim 6 안내서에 있는 제약 | 뷰포트 화면을 그대로 캡처 (`capture_viewport_to_file`) |
| NuRec 으로 넣으려 함 | NuRec 은 Isaac Sim 6.0 까지 | 6.1 은 표준 `ParticleField3DGaussianSplat` 로 |
| 라이다가 못 본 차(걸은 방향 정면 사각에만 있던 차)가 충돌 메시에 없음. 비교해 보니 장애물 칸 3만 3천 개 중 1만 4천 개(43%)가 메시에 비어 있었음 | 라이다 정면 38° 사각 + 줄인 맵으로 만든 메시라 얇은 벽 · 기둥이 빠짐 | 웹 데모 격자(라이다 + 3DGS)와 비교해 빈 칸에 충돌 상자 (`collision_gaps.py` → `isaac_fill_collision.py`) |

## 설치

- Isaac Sim 6.1: pip 설치 (`~/env_isaacsim`, CUDA 12.8 · torch cu128 포함). 3DGS 변환기 `omni.kit.converter.gsplat` 이 안에 들어 있음.
- 3DGRUT: [nv-tlabs/3dgrut](https://github.com/nv-tlabs/3dgrut) (`.venv`, torch 2.8 cu128). 학습할 때 `/usr/local/cuda-12.8/bin` 과 `.venv/bin`(셰이더 컴파일러 slangc)이 PATH 에 있어야 함.

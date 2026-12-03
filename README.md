# street-real2sim: 라이다와 아이패드로 우리 동네를 Isaac Sim 에 넣기

<p align="center">
  <a href="https://kbgkbg.github.io/street-real2sim/demo/"><img src="https://img.shields.io/badge/%E2%96%B6%20TRY%20ME-%EB%B8%8C%EB%9D%BC%EC%9A%B0%EC%A0%80%EC%97%90%EC%84%9C%20%EB%A1%9C%EB%B4%87%20%EB%AA%B0%EA%B8%B0%20(WASD)-ff6a00?style=for-the-badge" alt="TRY ME: 브라우저에서 로봇 몰기"></a>
</p>
<p align="center">
  <a href="https://kbgkbg.github.io/street-real2sim/demo/"><img src="docs/img/demo_preview.jpg" width="720" alt="웹 데모: 3DGS 골목 위의 로봇"></a><br>
  <sub>설치 없이 브라우저에서 바로. 3DGRUT 로 학습한 골목(3DGS) 위를 WASD(폰은 조이스틱)로 달린다. 벽 · 주차된 차에 막힌다.</sub>
</p>

라이다(Livox Mid-360) 하나와 아이패드만 들고 동네를 걸어 다니며 찍으면, 집 워크스테이션이 SLAM · 3D Gaussian Splatting 을 돌려 **Isaac Sim 에서 로봇이 돌아다닐 수 있는 장면**(보이는 3DGS + 라이다로 만든 충돌 메시)으로 만든다.

- 노트북이 없어서 집에 있던 아이패드를 현장 장비로 썼다. 아이패드 앱이 라이다 패킷을 **셀룰러 + Tailscale** 로 집 워크스테이션에 그대로 중계한다.
- 워크스테이션은 **수정하지 않은** Livox 드라이버가 라이다가 직결된 것처럼 붙는다. SLAM 과 맵이 실시간으로 돌고, 맵은 아이패드 화면에 다시 보인다.
- 아이패드는 동시에 사진 · ARKit 자세 · 기압계 · GPS 를 기록한다. 집에 와서 라이다 궤적과 합쳐 3DGS 를 학습한다.

```
 현장                                       집 워크스테이션
 ┌──────────────┐  이더넷  ┌─────────────┐  5G + Tailscale   ┌──────────────────────────────────┐
 │ Mid-360 라이다 │ ───────▶ │ 아이패드 앱   │ ───────────────▶ │ relay_daemon (가짜 라이다 인터페이스)│
 └──────────────┘ ◀─────── │ LivoxRelay  │ ◀─────────────── │ livox_ros_driver2 (수정 없음)       │
                   명령     │  · 중계      │    제어 명령       │ GLIM 실시간 SLAM / map_server       │
                           │  · 사진/ARKit│                  │ rosbag 녹화                        │
                           │  · 기압·GPS  │ ◀── 맵 뷰어 ────── │                                  │
                           └─────────────┘                  └──────────────────────────────────┘
                                 │ USB / 업로드
                                 ▼
          gs/tools/pipeline.py:  GLIM 궤적 → 사진 시간·위치 맞추기 → SfM(GPU) → 3DGRUT 구역 학습 → Isaac Sim USD
```

## 한눈에 (2026-12-02, 골목 두 바퀴, 약 15분 · 사진 2,811장)

| 단계 | 결과 |
| --- | --- |
| 중계 | 약 2,083 pps · 13.4 Mbps, 셀룰러 왕복 약 28 ms, 손실 1% 미만 |
| SLAM (GLIM) | 두 바퀴 사이 차이 중앙값: 높이 2.0 cm, 수평 2.5 cm, 각도 0.22° (같은 데이터에서 FAST-LIO 는 곧은 골목에서 미끄러지고 높이 -73 m 까지 무너짐) |
| 시간 맞추기 | 아이패드 IMU 와 Mid-360 IMU 회전 속도 상호상관: 866초 구간 상관 0.9986, 벽시계 어림보다 38 ms 보정 |
| SfM (COLMAP) | 사진 2,741장 중 2,735장, 3D 점 595,051개, 재투영 오차 0.74 px, SLAM 자세를 중앙 5 cm · 0.58° 다듬음 |
| SfM 번들 조정 | 직접 빌드한 CUDA Ceres(cuDSS): 사진 2,741장 20회 반복 237 s (CPU 직접 분해 2,480 s) |
| 3DGS | 8구역 나눠 학습. 3DGRUT(3DGRT) 구역별 PSNR 21~22 dB, 같은 구역 gsplat 19 dB 대비 Isaac Sim 에서 확실히 선명 |
| Isaac Sim 6.1 | 구역별 3DGS 프림 + 라이다 맵 충돌 메시 + DomeLight 한 파일 (`scene_parts.usdc`) |
| 디지털 트윈 검증 | 실제 라이다 레이 16만 개를 트윈 안에서 같은 자리 · 같은 방향으로 다시 쏨: 99% 가 맞고 거리 차 중앙값 2.6 cm, 10 cm 안 82% ([자세히](docs/ISAAC.md)) |
| 유령 지우기 | 두 바퀴 사이 떠난 차 · 지나간 사람: 실제 레이 600만 개로 10 cm 칸마다 '맞음 / 뚫고 지나감'을 30초 단위로 세어 잠깐만 있던 점 2.1% 제거. 3DGS 에 안 보이는 도로 위 장애물 970칸 · 메시 삼각형 6,430개 제거. 그래도 남은 몇 곳은 Blender 로 손으로 지움 ([자세히](docs/DEVLOG.md)) |

개발 과정(막힌 곳, 원인, 해결, 수치)은 [docs/DEVLOG.md](docs/DEVLOG.md) 에 날짜순으로, Isaac Sim 장면 만드는 과정과 함정은 [docs/ISAAC.md](docs/ISAAC.md) 에 있다.

## 1. 촬영: 라이다 + 아이패드

### 장비

- **라이다**: Livox Mid-360. 택배 상자에 구멍을 뚫어 라이다가 밖으로 나오게 끼운 손수 만든 거치대. 돔이 앞을 보게 옆으로 눕혀 장착 (라이다 x=왼쪽, y=위, z=앞)
- **라이다 전원**: 보조배터리(3.x V 리튬 셀)를 USB-PD 12 V 트리거 케이블로 12 V 로 올려서 공급
- **아이패드**: iPad mini (셀룰러) + 보조배터리, USB-C 이더넷 어댑터로 라이다와 연결. 라이다 뒤에 가로로 고정, 뒷면 카메라가 앞을 봄
- **집 워크스테이션**: Ubuntu 24.04, ROS 2 Jazzy, NVIDIA GPU 한 장
- 카메라 위치(라이다 IMU 기준, 실측): `CAM_T="0.05 0.062 -0.105"` m

### 왜 현장에서 ROS 를 안 돌리고 원본 패킷을 보내나

- 노트북이 없어서 현장 장비는 아이패드뿐인데, 아이패드에서는 ROS 를 못 돌린다. 게다가 ROS 2(DDS)는 멀티캐스트 탐색이라 Tailscale 을 잘 못 넘고 큰 메시지가 조각나 버려지기 쉽다.
- 점을 해석해 ROS 메시지로 만들면 오히려 커진다 (점당 약 19 B). 라이다 원본 저정밀 패킷은 점당 8 B 로 이미 가장 작다.
- 그래서 아이패드는 **라이다 UDP 패킷을 해석하지 않고** 포트 번호 + seq 만 붙여 보낸다. 집에서는 데몬이 가짜 라이다가 되어 **원래 드라이버를 수정 없이** 쓰고, 원본은 rosbag 으로 남아 나중에 다른 SLAM(GLIM)으로 다시 돌릴 수 있다.
- 대역폭: 저정밀(`pcl_data_type` 2) 13.4 Mbps 로 5G 업로드(실측 56 Mbps) 안에 들어가고, 패킷이 Tailscale MTU 1,280 B 안에 들어가 조각나지 않는다 (고정밀 23 Mbps, 1,410 B 는 넘침).
- 드라이버를 속이려고 Livox 프로토콜은 직접 해석했다: 탐색 응답 대신 보내기, 명령 CRC, IMU 만 두 번 보내기, 셀룰러 도착 시각 흔들림을 없애려고 패킷 안 라이다 시각을 PC 시계로 바꿔 넣기. 자세한 것은 [개발 기록 2번](docs/DEVLOG.md).

### 아이패드 앱 (LivoxRelay)

| 중계 설정 | 중계 중 (라이다 · 기압 · GPS 상태) | 3DGS 촬영 (노출 · 화이트밸런스 고정) |
| --- | --- | --- |
| ![중계 설정](docs/img/ipad_relay_settings.png) | ![중계 중](docs/img/ipad_relay_running.png) | ![촬영](docs/img/ipad_capture.png) |

| 맵 탭: 따라가기 | 맵 탭: 위에서 본 골목 블록 전체 (흰 선 = 걸은 경로) |
| --- | --- |
| ![맵 따라가기](docs/img/ipad_map_follow.png) | ![맵 전체](docs/img/ipad_map_overview.png) |

맵 탭은 워크스테이션 맵 서버의 WebGL 뷰어를 앱 안에서 띄운 것. 새로 생긴 복셀만 점당 6 바이트로 받아서 셀룰러로도 계속 갱신된다. 색은 현재 높이 기준 (파랑 바닥 → 빨강 벽 · 지붕).

시뮬레이터 화면이라 라이다 · 기압계 · ARKit 값은 비어 있다. 워크스테이션 주소는 예시. 맵 탭 캡처는 12-02 낮 녹화의 GLIM 맵(약 97만 복셀, 경로 633 m)을 워크스테이션 맵 서버에 다시 흘려 넣고 시뮬레이터 앱으로 띄운 것.

### 현장에서

```bash
~/livox_ws/run_field.sh            # 아이패드 앱에서 '시작'
FAKE=1 ~/livox_ws/run_field.sh     # 녹화본을 PC 안에서 재생해 시험 (아이패드 불필요)
SLAM=fastlio ~/livox_ws/run_field.sh
~/livox_ws/tools/stop_field.sh     # 끄기
```

촬영 요령: 맵 뷰어에서 '새 맵' → 1~2초 뒤 촬영 시작, 벽에서 3~4 m 떨어져서, 천천히 둘러보며, 같은 길을 두 바퀴 (두 번째는 반대 방향이면 더 좋음).

## 2. SLAM: 라이다 궤적과 맵 (GLIM)

녹화한 원본 라이다 + IMU 를 집에서 GLIM 으로 다시 돌려 전체 궤적과 맵을 만든다. 골목을 두 바퀴 돈 궤적이 높이 2.0 cm, 수평 2.5 cm 차이로 겹친다.

**SLAM: 같은 녹화를 FAST-LIO 와 GLIM 으로** (위에서 본 맵과 옆에서 본 높이. FAST-LIO 는 높이가 수십 m 흘러내리고 골목이 겹쳐 번지는데, GLIM 은 블록 전체가 평평하게 닫힌다)

![FAST-LIO 대 GLIM](docs/img/slam_fastlio_vs_glim.jpg)

## 3. 사진을 라이다에 맞추기: 시간 · 위치 · 자세

### 아이패드 IMU 와 Mid-360 IMU 시간 맞추기

아이패드와 라이다는 시계가 따로 돈다. 라이다 시각은 부팅 후 시간이고, 아이패드는 자기 uptime 이라 그냥은 같은 순간을 모른다. 사진 한 장의 자세가 수십 ms 만 어긋나도, 걸으며 고개를 돌리는 동안 3DGS 가 번진다. 두 기기 모두 IMU 가 있고 한 몸으로 묶여 움직이니, **두 IMU 가 느낀 회전**으로 시간을 맞췄다 (`gs/tools/calib_sync.py`).

1. **대략**: 아이패드가 기록한 (벽시계, uptime) 짝과, rosbag 의 (수신 벽시계, 라이다 시각) 짝으로 두 시계 차이를 어림한다. 셀룰러 지연 때문에 수십 ms 틀린다.
2. **정밀**: 두 IMU 의 **회전 속도 크기 |ω|** 를 200 Hz 로 다시 뽑아 ±3 s 범위에서 상호상관하고, 봉우리를 포물선 보간해 샘플 간격(5 ms)보다 촘촘하게 찾는다. 회전 '크기'는 두 기기가 어느 방향으로 붙어 있든 같아서, 장착 방향을 몰라도 된다.
3. 시간이 맞으면 두 IMU 회전 축을 맞춰 아이패드-라이다 회전을 구하고, ARKit 카메라 궤적과 라이다 궤적의 상대 운동으로 hand-eye(`BX = XA`)를 풀어 카메라-라이다 자세를 얻는다 (위치는 실측값 사용).

12-02 녹화 결과: 866초 구간에서 상관 **0.9986**. 벽시계로 어림한 값과 **38 ms** 차이가 났다 (걸을 때 약 5 cm, 초당 60° 로 돌 때 약 2° 어긋날 만큼). 맞춘 뒤 두 IMU 회전 속도 차이 중앙값 0.027 rad/s, 카메라-라이다 회전 hand-eye 오차 중앙값 0.73°. 합성 데이터 시험에서는 시간차 오차 0.05~0.24 ms.

### 사진 자세 다듬기 (COLMAP SfM)

SLAM 궤적으로 사진마다 자세를 먼저 주고, COLMAP 으로 GPU SIFT · 매칭 → SLAM 자세를 사전값으로 삼각측량 + 번들 조정. 사진 2,741장 중 2,735장이 붙고 재투영 오차 0.74 px, SLAM 자세를 중앙 5 cm · 0.58° 다듬었다. 번들 조정은 CUDA Ceres(cuDSS)를 직접 빌드해 CPU 보다 약 10배 빠르게.

## 4. 3DGS 학습 (3DGRUT)

거리 전체를 한 번에 학습하면 뭉개져서(14 dB) 카메라 위치로 8구역을 나눠 학습했다. 구역별 PSNR 21~22 dB, 가우시안 1,136만 개.

**3DGS: 같은 구역을 gsplat 과 3DGRUT 로 학습해 Isaac Sim 에서 렌더** (왼쪽부터 실제 사진, gsplat, 3DGRUT. 가까운 차 · 오토바이가 3DGRUT 에서 번지지 않는다. 번호판은 가림)

![gsplat 대 3DGRUT](docs/img/gsplat_vs_3dgrut.jpg)

## 5. Isaac Sim 에 합치기: 보이는 3DGS + 라이다 충돌

구역별 3DGS 프림 + 라이다 맵으로 만든 (안 보이는) 충돌 메시 + DomeLight 를 한 파일(`scene_parts.usdc`)로. 실제 라이다 레이를 트윈 안에서 같은 자리 · 같은 방향으로 다시 쏴 보니 99% 가 맞고 거리 차 중앙값 2.6 cm ([자세히](docs/ISAAC.md)).

**충돌 맵 다듬기: 로봇이 걸리지 않게** (Blender 에서 충돌 메시를 손으로 정리하는 장면. 주황 = 지울 면)

![Blender 로 충돌 메시 정리](docs/img/blender_manual_erase.jpg)

라이다 맵을 그대로 충돌로 쓰면 로봇이 자꾸 걸렸다. 세 단계로 다듬었다.
1. **바닥 평탄화**: 바닥 높이를 0.2 m 칸마다 중앙값(1 m) → 평균으로 스무딩하고, 들고 걸은 사람 발밑처럼 라이다가 바닥을 못 본 곳은 그 매끈한 바닥으로 메웠다. 칸마다 튀는 높이가 '턱'이 되어 막히는 걸 없앤다.
2. **두 바퀴에 겹치지 않는 건 날리기**: 찍는 동안 차가 와서 서 있다 떠나거나 사람이 지나가면 맵에 그대로 남는다. 골목을 두 바퀴 돌았으니, 실제 라이다 레이로 그 자리가 다른 시간대에 '뚫려' 보였는지 세서 잠깐만 있었던 것(두 바퀴 내내 있지 않은 것)은 지웠다. 3DGS 사진에 안 보이는 도로 위 장애물도 같이.
3. **그래도 중간에 튀어 있는 점은 손으로**: 규칙을 더 세게 하면 진짜 벽 · 차까지 지워져서, 남은 몇 곳은 Blender 로 충돌 메시를 열어 직접 지웠다 (`gs/tools/apply_manual_erase.py` 가 Isaac 장면과 웹 데모에 반영).

그 결과 Isaac Sim 에서 걸은 경로 447 m 를 로봇이 자동으로 따라가며 한 번도 막히지 않는다.

## 처리 흐름 (`gs/tools/pipeline.py`)

| 단계 | 하는 일 | 도구 |
| --- | --- | --- |
| 1 pc2 | 라이다 녹화(Livox CustomMsg)를 점마다 시각이 있는 PointCloud2 로 | `tools/livox_to_pc2.py` |
| 2 glim | GLIM 으로 전체 궤적 (IMU + VGICP + 전역 서브맵 맞춤) | `glim_ros glim_rosbag` |
| 3 bag | rosbag IMU + GLIM 궤적 → `glim_bag.npz` | |
| 4 map | GLIM 궤적으로 라이다 점을 쌓은 맵 (3DGS 시작 점, 충돌 메시) | `gs/tools/check_map.py` |
| 5 sync | 사진-라이다 시간차 (두 IMU 회전 속도 상호상관) + 카메라-라이다 회전 | `gs/tools/calib_sync.py` |
| 6 dataset | 사진마다 자세, 흔들린 사진 제외, 아래쪽 장비 가림 잘라 냄 | `gs/tools/export_dataset.py` |
| 7 sfm | COLMAP: GPU SIFT, 순서 + 8 m 안 짝만 GPU 매칭, SLAM 자세를 사전값으로 삼각측량 + 번들 조정 (GPU). 사진 2,735장, 점 59만 개, 재투영 0.74 px | `gs/tools/sfm_refine.py` |
| 8 train | 카메라 위치 k-means 로 구역 나눠 학습. 기본 3DGRUT, `TRAINER=gsplat` 도 가능 | `gs/tools/train_chunks_3dgrut.py`, `train_chunks.py` |
| 9 isaac | 충돌 메시 + 구역별 3DGS 프림 + 조명 → `scene_parts.usdc` ([자세히](docs/ISAAC.md)) | `gs/tools/export_isaac.py`, `isaac_scene.py` |

```bash
source ~/livox_ws/env.sh
python3 gs/tools/pipeline.py bags/<녹화 구간> captures_ipad/<아이패드 세션>      # 결과: gs/runs/<세션>/isaac/scene_parts.usdc
python3 gs/tools/pipeline.py ... --from sfm                                        # 이 단계부터 다시
~/env_isaacsim/bin/python gs/tools/isaac_open.py gs/runs/<세션>                    # Isaac Sim 창으로 열기
```

## 알게 된 것

- **정면 장착 + FAST-LIO 는 곧은 골목에서 미끄러진다.** 앞뒤 사각과 발밑 바닥 점이 대부분이라 진행 방향 구속이 약하다. GLIM 은 같은 데이터에서 cm 단위로 닫혔다.
- **GLIM 입력은 점마다 `time` 이 있는 PointCloud2** 여야 하고, 메시지 시각은 `header.stamp` 를 써야 한다 (가짜 라이다의 timebase 는 부팅 후 시간).
- **3DGS 를 거리 전체로 한 번에 학습하면 뭉개진다** (14 dB). 구역으로 나누면 21 dB. 낮 사진은 노출이 1/121~1/1675 s 로 바뀌어서 사진별 밝기 보정 또는 앱에서 노출 고정(v7)이 필요.
- **두 바퀴를 한 맵에 쌓으면 움직인 것이 '유령'으로 남는다.** 레이가 많이 뚫고 지나간 칸만 지우면 벽 표면까지 지워진다(스치는 레이). 언제 맞았는지(30초 칸)를 봐야 벽(내내 맞음)과 떠난 차(잠깐 맞고 나중엔 뚫림)가 갈린다. 그래도 남는 건 3DGS 에 보이는지로 거른다.
- **Isaac Sim 6.1 의 3DGS**: `/rtx/geometry/gaussian/enabled=true` + DomeLight 가 있어야 보이고, reference/subLayer 로 끌어오면 안 그려져서 한 파일로 합친다. 프림 하나에 2,000만 개면 안 그려지고 구역별 프림으로 나누면 그려진다. 투명도 0.05 이하만 빼야 하고 0.1 부터는 찢어진다.

## 폴더

| 폴더 | 내용 | 자세한 설명 |
| --- | --- | --- |
| `ipad/` | 아이패드 앱 LivoxRelay (SwiftUI). 중계 · 맵 탭 · 촬영 탭 · 기압계 · GPS | [ipad/README.md](ipad/README.md), `HANDOFF*.md` (버전별 변경) |
| `relay/` | 워크스테이션 중계 데몬, 터널 프레임 프로토콜, 시험용 가짜 아이패드/라이다 | [relay/README.md](relay/README.md) |
| `viewer/` | 실시간 맵 서버(HTTP 8080) + WebGL 뷰어 (아이패드 맵 탭에서 열림), 사진 업로드 서버 | [viewer/README.md](viewer/README.md) |
| `run_field.sh` | 현장 실행: 데몬 + 드라이버 + SLAM(기본 GLIM) + 맵 서버 + rosbag. 끌 때는 `tools/stop_field.sh` | |
| `tools/` | 라이다 녹화 → PointCloud2 변환(`livox_to_pc2.py`, `livox_pc2_relay.py`), SLAM 재생 비교, Open3D 맵 보기, COLMAP/Ceres GPU 빌드 | |
| `glim_config/`, `glim_config_live/` | GLIM 설정 (오프라인 / 실시간). 라이다-IMU 외부 파라미터, 토픽 | |
| `gs/` | 3DGS 파이프라인 (시간 맞추기, 데이터셋, SfM, 학습, Isaac Sim 내보내기) | [gs/README.md](gs/README.md) |
| `src/` | 외부 ROS 패키지 (`livox_ros_driver2`, `FAST_LIO`, 각자 원래 저장소) | |

## 설치 요약

- ROS 2 Jazzy, Livox-SDK2 (`install_system.sh`), `ros-jazzy-glim-ros-cuda13.1` (+ `cuda-cudart-13-1`)
- 3DGS: `gs/.venv` (torch cu128, gsplat 1.5.3, 직접 빌드한 pycolmap 4.2.1 + CUDA Ceres)
- 3DGRUT: [nv-tlabs/3dgrut](https://github.com/nv-tlabs/3dgrut) 를 `3dgrut/` 에 (`.venv`, torch 2.8 cu128). 학습은 `/usr/local/cuda-12.8` 과 `.venv/bin`(slangc) 이 PATH 에 있어야 함
- Isaac Sim 6.1: pip 설치 `~/env_isaacsim`
- 아이패드 앱: Mac 에서 xcodegen 으로 빌드 (`ipad/HANDOFF*.md`)

## 외부 프로젝트

[livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) · [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) · [FAST_LIO](https://github.com/hku-mars/FAST_LIO) · [GLIM](https://github.com/koide3/glim) · [COLMAP / pycolmap](https://github.com/colmap/colmap) · [Ceres](https://github.com/ceres-solver/ceres-solver) · [gsplat](https://github.com/nerfstudio-project/gsplat) · [3DGRUT](https://github.com/nv-tlabs/3dgrut) · [Isaac Sim](https://developer.nvidia.com/isaac/sim). 각 프로젝트의 라이선스를 따른다. 이 저장소에는 원본을 넣지 않고 링크와 설치 방법만 둔다.

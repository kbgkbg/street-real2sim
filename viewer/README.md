# 현장 맵 뷰어 (Phase 3)

| 파일 | 역할 |
| --- | --- |
| `map_server.py` | `/cloud_registered`, `/Odometry` 를 받아 0.15 m 복셀 맵 + 경로를 만들고 HTTP 8080 으로 내보냄 |
| `index.html` | WebGL 뷰어 (외부 라이브러리 없음). 높이로 색칠, 현재 위치(빨간 점 + 진행 방향), 지나온 경로(흰 선) |
| `../run_field.sh` | 데몬 + 드라이버 + FAST-LIO + 맵 서버 + rosbag 을 한 번에 실행/종료 |

## 실행

```bash
~/livox_ws/run_field.sh            # 실제: 아이패드 앱에서 시작 누르기
FAKE=1 ~/livox_ws/run_field.sh     # 시험: 녹화본을 PC 안에서 재생 (아이패드 불필요)
```

- 뷰어: 아이패드 앱 맵 탭, 또는 브라우저에서 `http://<PC_TAILSCALE_IP>:8080/`
- Ctrl+C 로 끄면: FAST-LIO 맵을 `maps/field_<시각>.pcd` 로 저장 -> 전부 종료 -> livox0 내림
- 원본: `bags/field_<시각>/` (mcap, zstd). `/livox/lidar`, `/livox/imu`, `/Odometry`
- 로그: `logs/field_<시각>/`

## 뷰어 조작

- 한 손가락 드래그: 회전 / 두 손가락: 확대·축소, 이동 / 마우스: 드래그 회전, 휠 확대, 오른쪽 드래그 이동
- 따라가기: 현재 위치를 화면 가운데에 / 위에서: 위에서 내려다보기 / 시점 초기화
- 위 상태줄: "매핑 중"(초록), "SLAM 출력 없음"(빨강, 2초 넘게 스캔 없음), "맵 서버 응답 없음"
- 아래 줄: 맵 점 수, 직전 스캔의 새 복셀 수(덜 찍힌 곳을 지나면 커짐), 경로 길이, 마지막 스캔/화면 갱신 시각

## 데이터 양 (아이패드 쪽)

새로 생긴 복셀만 보낸다 (점당 6바이트). 맵 전체를 매번 보내지 않으므로 오래 매핑해도 갱신량은 그대로다.

## 2026-12-01 시험 결과 (FAKE=1, 책상 위 정지 녹화 28초 반복)

- FAST-LIO 60초 이상 안정 (자세 변화 4 cm 이내, 경고는 시작할 때 "No point" 3번뿐)
- 맵 서버 1,600 복셀, 뷰어 "매핑 중", 화면 갱신 0.4초 전 (PC 브라우저). 캡처: `test_view.jpg`
- 종료 시 맵 PCD 저장, rosbag 정상 마감. rosbag 약 2.8 MB/s (시간당 약 10 GB, zstd 압축으로 약 27% 줄어듦)
- 움직이며 찍은 데이터가 아니라서 SLAM 품질은 아직 모름 -> 실제 라이다로 확인 필요

## 중력 정렬 (2026-12-01)
- FAST-LIO 맵은 라이다가 켜질 때 자세 기준이다. 라이다를 윗면이 앞을 보게 달면 맵이 90도 누워 있다.
- map_server 가 처음 3초 IMU 가속도를 FAST-LIO 자세로 세계 좌표에 옮겨 평균해 '위' 방향을 구하고, 맵·자세·경로를 z-위로 돌려서 보낸다. 그동안 뷰어에 '중력 방향 재는 중'이 뜬다.
- 끄려면 `--no-gravity`. 회전 각은 `/state` 의 `gravity_tilt_deg`, map.log 에 남는다.

## 새 맵 버튼과 발산 감지 (2026-12-01)
- 뷰어 '새 맵' → POST /reset → map_server 가 `--reset-file` 에 요청을 쓴다 → run_field.sh 가 맵 저장(map_save) → FAST-LIO·rosbag 끄기 → POST /clear (맵 비움, 중력 다시 잼) → FAST-LIO·rosbag 새로 시작.
  구간마다 maps/field_<시각>_N.pcd, bags/field_<시각>_N.
- 자세가 15 m/s 보다 빠르게 움직이면 '발산'으로 보고 뷰어에 빨갛게 알린다.
- 뷰어는 X-Map-Epoch 이 바뀌면 맵·경로를 지우고 처음부터 받는다.
- run_field.sh 의 모든 프로세스는 stdin 을 /dev/null 로 받는다. 터미널에서 띄우면 ros2 bag record 가 키보드를 읽으려다 멈춰서 녹화가 안 되던 문제.

## 이어 찍기 (2026-12-01)
- SLAM 이 튀면: 맵에 보이는 잘 찍힌 곳으로 걸어가서 '이어 찍기'.
- 맵 서버가 발산 감지 1초 전 상태로 맵·경로를 되돌리고(발산 안 했으면 그대로), FAST-LIO·rosbag 을 새 구간으로 다시 띄운다.
- 새 구간의 처음 2초 스캔(20개)을 `reloc.py` 로 기존 맵에 맞춘다: 경로 위 1 m 간격 x yaw 10도 후보 → 상위 6개 ICP. 일치 50% 이상이면 받아들이고, 아니면 새 스캔으로 계속 다시 시도.
- 찾은 변환은 logs/field_<시각>/segments.jsonl (새 구간 중력정렬 좌표 -> 기존 맵 좌표). 3DGS 에서 구간을 합칠 때 쓸 예정 (아직 export 는 구간 하나씩).
- 시험: 오프라인 (yaw 137도 + 0.5 m 어긋남) 위치 1.4 cm / 0.06도, 무관한 스캔 일치 0%. 가짜 라이다 통합 시험 일치 100%, 첫 시도에 찾음.

## SLAM 선택 (2026-12-02)

run_field.sh 는 기본으로 **GLIM** 을 띄운다 (`SLAM=fastlio` 로 예전 FAST-LIO). GLIM 은 PointCloud2 를 받아서 tools/livox_pc2_relay.py 가
/livox/lidar -> /livox/points 로 바꿔 주고, 맵 서버는 /glim_ros/odom_corrected, /glim_ros/aligned_points_corrected 를 받는다
(map_server.py --odom-topic/--cloud-topic). 설정: ~/livox_ws/glim_config_live (rviz_viewer 켜짐). 녹화에는 /livox/lidar /livox/imu + 자세 토픽.
가짜 라이다(FAKE=1)로 연결만 확인함. 실제로 걸으며 확인 필요.

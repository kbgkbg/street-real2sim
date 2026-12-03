# Livox 원격 중계 (워크스테이션 쪽)

| 파일 | 역할 |
| --- | --- |
| `relay_daemon.py` | 터널(UDP 57000) <-> 가짜 라이다(192.168.1.142:56x00) 중계 |
| `livox_proto.py` | 터널 프레임 `[port_id 1B][seq 4B][페이로드]`, Livox 명령 패킷/CRC |
| `fake_ipad.py` | pcap 재생으로 아이패드+라이다 흉내 (테스트용) |
| `run_driver.sh` | 수정 안 한 Livox ROS Driver2 를 호스트 IP 192.168.1.50 설정으로 실행 |
| `MID360s_relay_config.json` | 위 드라이버 설정 (`pcl_data_type` 2) |
| `../tools/relay_iface.sh up\|down` | livox0 dummy 인터페이스 (sudo 불필요, nmcli `livox-relay`) |

port_id: 0 탐색(56000), 1 명령(56100), 2 푸시(56200), 3 포인트(56300), 4 IMU(56400), 5 로그(56500), 0xFF hello.
아이패드는 라이다 쪽 포트에서 받은 패킷을 그대로 감싸서 보내고, 데몬이 보낸 명령(port_id 1)은 라이다 56100 으로 쏜다.
탐색은 아이패드가 1초마다 직접 브로드캐스트하고 받은 응답(port_id 0)을 넘긴다.

## 실행 순서

```bash
~/livox_ws/tools/relay_iface.sh up
python3 ~/livox_ws/relay/relay_daemon.py
python3 ~/livox_ws/relay/fake_ipad.py ~/livox_ws/captures/startup_low.pcapng   # 테스트 때만
~/livox_ws/relay/run_driver.sh
~/livox_ws/tools/relay_iface.sh down   # 끝나면. 켜 둔 동안은 직결 라이다를 못 씀
```

## Phase 1 결과 (2026-12-01, pcap 재생)

- 드라이버 코드 수정 없이 초기화 성공 (탐색 -> query -> set_param 6개 -> NORMAL)
- `/livox/lidar` 10.0 Hz, 메시지당 약 20,000점 / `/livox/imu` 200 Hz
- 터널 수신 2083 pps, 13.4 Mbps
- 2% 일부러 버림 + IMU 두 번 보내기: 데몬 유실 표시 약 2%, IMU 는 200 Hz 유지, 중복 자동 제거

## Phase 2 중간 결과 (2026-12-01, 이더넷 어댑터 없이)

가짜 라이다(`fake_lidar.py`, PC) -> 아이패드 앱(5G 셀룰러) -> Tailscale -> 데몬 -> 수정 안 한 드라이버

- 앱 설정: 이더넷 IP = 아이패드 Tailscale IP `<IPAD_TAILSCALE_IP>`, 라이다 IP = PC Tailscale IP `<PC_TAILSCALE_IP>`
  (실제 라이다를 쓸 땐 `192.168.1.50`, `192.168.1.142` 로 되돌린다)
- 실행: `python3 fake_lidar.py ~/livox_ws/captures/startup_low.pcapng --ipad-ip <IPAD_TAILSCALE_IP> --bind-ip <PC_TAILSCALE_IP>`
- 드라이버 초기화 성공 (명령 7개가 셀룰러 너머로 왕복), 왕복 지연 28 ms
- 터널 2083 pps / 13.4 Mbps, 유실 0%, `/livox/lidar` 9.76 Hz (도착 간격 0.02\~0.21초), `/livox/imu` 199 Hz
- 데이터가 PC -> 아이패드 -> PC 로 왕복해서 분당 약 200 MB. 10분 연속 테스트는 아직 안 함
- 데몬이 hello 에 답하도록 고침 (전엔 초기화 뒤 앱에 '서버 응답 없음'이 떴음)

남은 것: 이더넷 어댑터 + 실제 라이다, 로컬 네트워크 권한, 10분 유실률 1% 미만

## 시각 보정 (2026-12-01 추가)

라이다에 PTP 가 없으면 Livox 드라이버는 패킷 **도착 시각**을 타임스탬프로 쓴다 (`pub_handler.cpp` `GetEthPacketTimestamp`).
셀룰러에선 도착이 몰리거나 늦어서 FAST-LIO 를 망친다. 데몬이 포인트·IMU 패킷의 라이다 내부 시각을
PC 시계로 환산해 넣고 `time_type` 을 PTP(1)로 바꿔서, 드라이버가 그 값을 쓰게 한다 (드라이버 코드는 그대로).

- 환산: offset = (도착 - 라이다 시각) 의 최솟값. 처음 3초는 바로 따르고, 이후 10초마다 최대 2 ms 씩만 움직인다.
  1초 넘게 어긋나면(라이다 재부팅) 새로 잡는다.
- 시험 (`stamp_probe.py`, 최대 0.2초 흔들림 흉내): IMU 간격 흔들림 13.8 ms -> 0.7 ms, 라이다 프레임 52 ms -> 0.2 ms.
  FAST-LIO 안정. 끄려면 `relay_daemon.py --no-retime`.
- `FAKE=1 FAKE_JITTER=0.2 ./run_field.sh` 로 흔들림 넣은 시험 가능.

## 기압 고도 (앱 v5)

앱이 터널로 `0xFE` 프레임(`<ddd` 아이패드 uptime, 상대 고도 m, 기압 kPa)을 약 1초마다 두 번씩 보낸다. 데몬은 중복을 빼고 `~/livox_ws/logs/altitude/YYYYMMDD.csv`(wall, uptime, rel_alt_m, pressure_kpa)에 쌓는다. `gs/tools/loop_close.py` 가 벽시계로 찾아 높이 보정에 쓴다. 시험: `fake_ipad.py --alt`.

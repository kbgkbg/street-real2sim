# LivoxRelay 아이패드 앱 (Phase 2)

라이다 패킷을 이더넷으로 받아 Tailscale 너머 워크스테이션 중계 데몬(`~/livox_ws/relay/relay_daemon.py`)으로 넘기고,
데몬이 돌려준 제어 명령을 라이다로 보낸다. 소스: `LivoxRelay/` 의 Swift 파일 3개.

## Xcode 프로젝트 만들기 (Mac, 처음 한 번)

1. Xcode → File → New → Project → **iOS / App**
   - Product Name `LivoxRelay`, Interface **SwiftUI**, Language **Swift**
2. 자동 생성된 `ContentView.swift`, `LivoxRelayApp.swift` 를 지우고 (Move to Trash),
   이 폴더의 `LivoxRelayApp.swift`, `ContentView.swift`, `RelayEngine.swift` 를 프로젝트에 끌어 넣는다 (Copy items if needed 체크).
3. 타깃 → **General** → Minimum Deployments: **iOS 17.0** 이상
4. 타깃 → **Info** → Custom iOS Target Properties 에 행 추가:
   - `Privacy - Local Network Usage Description` = `라이다와 이더넷으로 통신합니다`
   - 이게 없으면 이더넷 쪽 패킷이 조용히 막힌다.
5. 타깃 → **Signing & Capabilities** → Team 에 본인 Apple ID (무료 계정이면 7일마다 다시 설치)
6. 아이패드를 Mac 에 USB 로 연결 → 아이패드 **설정 > 개인정보 보호 및 보안 > 개발자 모드** 켜기 → Xcode 에서 아이패드 선택 후 Run

## 아이패드 설정

- USB-C 이더넷 어댑터 연결 → **설정 > 이더넷 > (어댑터) > IP 구성: 수동**
  - IP `192.168.1.50`, 서브넷 `255.255.255.0`, **라우터는 비워 둔다** (채우면 인터넷이 이더넷으로 빠질 수 있음)
- Tailscale 앱 설치, 워크스테이션과 같은 계정으로 로그인 → VPN 켜기
- 앱 첫 실행 후 "로컬 네트워크" 권한 팝업에서 **허용**

## 워크스테이션 쪽 실행

```bash
~/livox_ws/tools/relay_iface.sh up
python3 ~/livox_ws/relay/relay_daemon.py
~/livox_ws/relay/run_driver.sh
```

앱에서 **시작** → 데몬 로그에 `아이패드 연결` 이 뜨고, 드라이버가 라이다를 깨우면 앱 화면에 포인트 약 2083 pps / 13.4 Mbps 가 보여야 한다.
끝나면 `~/livox_ws/tools/relay_iface.sh down` (켜 둔 동안은 PC 에 직결한 라이다를 못 쓴다).

## 확인할 것 (Phase 2 완료 조건)

- 집 Wi-Fi + Tailscale 에서 드라이버가 붙는다 (`ros2 topic hz /livox/lidar` 10 Hz)
- 10분 동안 데몬 로그의 유실률 1% 미만

## 안 될 때

| 증상 | 확인 |
| --- | --- |
| 앱: "이더넷에 192.168.1.50 주소가 없음" | 설정 > 이더넷 수동 IP |
| 데몬에 `아이패드 연결` 이 안 뜸 | 아이패드 Tailscale 켜짐, 앱의 워크스테이션 IP (`tailscale ip -4`) |
| 연결은 됐는데 포인트 0 | 로컬 네트워크 권한 (설정 > 개인정보 보호 > 로컬 네트워크 > LivoxRelay), 라이다 전원/케이블 |
| 화면 꺼지면 끊김 | 앱이 화면 꺼짐을 막지만, 다른 앱으로 넘어가면 iOS 가 멈춘다 |

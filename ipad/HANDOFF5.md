# LivoxRelay v5 빌드 (v4 위에 바뀐 것만)

v4 를 아직 안 했으면 HANDOFF4.md 를 먼저 적용하세요. 이 묶음의 소스에는 v4 내용이 이미 들어 있습니다.
v4 와 같은 방법(xcodegen)으로 빌드해서 아이패드에 설치해 주세요.

**Info.plist 에 키 하나 추가 (필수)**
- `NSMotionUsageDescription` = "기압계 고도로 라이다 맵의 높이 오차를 바로잡습니다"
  이게 없으면 CMAltimeter 를 켜는 순간 앱이 종료됩니다.

바뀐 파일:
- `LivoxRelay/RelayEngine.swift`
  - 중계를 시작하면 CMAltimeter 상대 고도를 켜고(약 1초마다), 중지하면 끈다.
  - 고도마다 터널로 프레임을 두 번 보낸다: `[0xFE][0,0,0,0][uptime f64][상대 고도 m f64][기압 kPa f64]`, 리틀 엔디언.
    워크스테이션 relay_daemon.py 가 받아서 logs/altitude/ 에 저장한다 (같은 uptime 두 번째는 버림).
  - `relativeAltitude`, `altimeterNote` 를 @Published 로 둔다.
- `LivoxRelay/ContentView.swift`
  - 중계 중일 때 "기압 고도 (시작 기준)" 줄: +0.00 m 형식. 기압계가 없거나 권한이 없으면 그 이유.

이 환경(Linux)에는 Swift 컴파일러가 없어 컴파일은 못 해봤습니다. 오류가 나면 동작은 위 설명대로 유지하면서 고쳐 주세요.
확인할 것:
- 중계 시작 → 처음 한 번 "동작 및 피트니스" 권한 창 → 허용.
- 중계 화면의 "기압 고도" 값이 바뀌는지 (아이패드를 바닥에서 머리 위로 들면 1~2 m 정도 변함).

# LivoxRelay v6 빌드 (v5 위에 바뀐 것만)

v5 와 같은 방법(xcodegen)으로 빌드해서 설치해 주세요. 이 묶음의 소스에는 v4, v5 내용이 다 들어 있습니다.

**Info.plist 에 키 추가 (필수)**
- `NSLocationWhenInUseUsageDescription` = "GPS 로 라이다 맵을 실제 위치와 북쪽에 맞춥니다"
  (v5 의 NSMotionUsageDescription 도 그대로 있어야 함)

새 파일: `LivoxRelay/GPSRecorder.swift` (CoreLocation). 프로젝트에 추가해 주세요.

바뀐 파일:
- `RelayEngine.swift`: 중계 중 GPS 를 1초마다 터널로 보냄. 프레임 `[0xFD][0,0,0,0]` + 리틀 엔디언 f64 9개
  (벽시계, 위도, 경도, 고도 해수면, 고도 타원체, 수평 정확도, 수직 정확도, 방향, 속도), 두 번씩 보냄.
- `ContentView.swift`: 중계 중 "GPS 정확도 ±N m" 줄.
- `CaptureEngine.swift`: 촬영 세션 폴더에 `gps.csv` 도 기록.
- `CaptureTab.swift`: 업로드 경로 버그 수정 (/var 와 /private/var 가 섞여 "privateframes.jsonl" 처럼 올라가던 것).

Linux 에서 컴파일은 못 해봤습니다. 오류는 동작을 유지하면서 고쳐 주세요.
확인: 중계 시작 -> 위치 권한 허용 -> "GPS 정확도" 숫자가 나오는지. 촬영 세션 올리기 후 서버에 frames.jsonl 이 제 이름으로 생기는지.

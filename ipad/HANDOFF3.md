# Mac 세션용 작업 지시서 3: 맵 탭 + 3DGS 촬영 탭

## 배경

- LivoxRelay 앱은 xcodegen 프로젝트로 iPad mini에 설치되어 있다 (지시서 1). 이번에 탭 두 개를 더한다.
- **맵 탭**: 워크스테이션 맵 서버(`http://<서버 IP>:8080/`)의 WebGL 뷰어를 WKWebView로 띄운다.
- **촬영 탭**: 3DGS용 기록을 남긴다.
  - ARKit 카메라 프레임을 JPEG로 저장하고, 프레임마다 내부 파라미터와 ARKit 자세를 함께 기록한다.
  - CoreMotion IMU(100 Hz)도 기록한다.
  - 모든 기록은 같은 시계(systemUptime)를 쓴다.
  - 저장한 세션은 워크스테이션 `http://<서버 IP>:8081/upload/...`로 올린다 (HTTP PUT).
- 지시서 2(맵 탭만)는 이 지시서에 포함되므로 따로 할 필요 없다.
- **코드는 리눅스에서 작성했고, 컴파일해 본 적이 없다.**

## 파일

| 파일 | 변경 |
| --- | --- |
| `LivoxRelay/MapTab.swift` | 새 파일 |
| `LivoxRelay/CaptureEngine.swift` | 새 파일. ARSession + CMMotionManager 기록 |
| `LivoxRelay/CaptureTab.swift` | 새 파일. 촬영 UI + 업로더(`CaptureUploader`) |
| `LivoxRelay/ContentView.swift` | TabView(중계 / 맵 / 촬영). 맵 서버 포트 설정 추가 |
| `LivoxRelay/RelayEngine.swift`, `LivoxRelayApp.swift` | 변경 없음 |

## Info.plist에 넣을 것 (xcodegen이면 project.yml의 info properties)

| 키 | 값 | 이유 |
| --- | --- | --- |
| `NSCameraUsageDescription` | "3D 복원용 사진을 찍습니다" | ARKit 카메라 |
| `NSMotionUsageDescription` | "카메라와 라이다의 시간을 맞추기 위해 움직임 센서를 기록합니다" | CoreMotion |
| `NSAppTransportSecurity` → `NSAllowsArbitraryLoads` | `true` | 맵 뷰어와 업로드가 Tailscale IP로 plain HTTP를 쓴다 |
| `UIFileSharingEnabled` | `true` | 파일 앱이나 Finder에서 촬영 세션을 꺼낼 수 있게 |
| `LSSupportsOpeningDocumentsInPlace` | `true` | 위와 같음 |
| `NSLocalNetworkUsageDescription` | (기존 유지) | |

## 할 일

1. 새 파일 3개를 타깃에 추가하고 `ContentView.swift`를 교체한다. 프레임워크(ARKit, CoreMotion, WebKit)는 import만으로 자동 링크된다.
2. Info.plist 키를 추가한다.
3. 빌드하고, 컴파일 에러를 고친 다음 iPad에 설치한다.
4. 무엇을 고쳤는지 보고한다.

## 바꾸면 안 되는 것

- `RelayEngine.swift`의 동작 전부 (지시서 1 참고).
- 촬영 기록 형식. 워크스테이션 `calib_sync.py`와 `export_dataset.py`가 이 형식을 읽는다.
  - `frames.jsonl`: 키 `t`, `file`, `w`, `h`, `K`(3x3 행 우선), `T_world_cam`(4x4 행 우선, ARKit), `tracking`, `exposure`
  - `imu.csv`: 열 `t,gx,gy,gz,ax,ay,az,qx,qy,qz,qw`
  - `meta.json`: `start`/`end`의 `wall`, `uptime`
  - 이미지는 센서 원래 방향 그대로 저장한다 (회전하지 않음. 내부 파라미터가 그 방향 기준이다).
  - 시각은 모두 `systemUptime` 기준이다 (`ARFrame.timestamp`, `CMDeviceMotion.timestamp`).
- 업로드 프로토콜: `HEAD`로 크기를 확인하고, 다르면 `PUT /upload/<세션>/<상대경로>`. `meta.json`은 마지막에 올린다.

## 완료 기준

- 탭 세 개(중계 / 맵 / 촬영)가 보인다.
- 촬영 탭에서 "촬영 시작"을 누르면 카메라 권한 팝업이 뜨고, 사진 수와 IMU 수가 늘어나며, 추적 상태가 `normal`이 된다.
- "촬영 중지"를 누르면 저장된 세션 목록에 나타난다.
- 파일 앱 > 나의 iPad > LivoxRelay > captures 에서 세션 폴더가 보인다.
- 업로드 시험은 워크스테이션에서 `python3 ~/livox_ws/viewer/capture_upload_server.py` 를 띄운 뒤에 사용자가 한다.

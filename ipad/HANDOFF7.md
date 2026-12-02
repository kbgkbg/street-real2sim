# LivoxRelay v7 빌드 (v6 위에 바뀐 것만)

v6 와 같은 방법(xcodegen)으로 빌드해서 설치해 주세요. 이 묶음에는 v4~v6 내용이 다 들어 있습니다 (v6 의 Info.plist 키 NSLocationWhenInUseUsageDescription, NSMotionUsageDescription 필요, GPSRecorder.swift 포함).
배포 대상이 iPadOS 16 이상이어야 노출 고정이 됩니다 (ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera). 그 아래면 `#available` 로 건너뜁니다.

바뀐 파일:
- `CaptureEngine.swift`: `import AVFoundation`. 촬영 시작 1초 뒤 ARKit 카메라의 노출·화이트밸런스를 그때 값으로 고정(`lockExposure`, 기본 켬), 중지하면 자동으로 되돌림. 고정한 노출·ISO 를 `exposureNote` 로 보여 줌, meta.json 에 `lock_exposure`. 사진 간격 기본 0.15초.
- `CaptureTab.swift`: 설정에 "노출·화이트밸런스 고정" 토글, 사진 간격 0.05초 단위(기본 0.15초, 저장 키를 frameInterval2 로 바꿔 예전 0.3초 값을 안 이어받음). 현재 촬영에 "노출" 줄.

이 환경(Linux)에는 Swift 컴파일러가 없어 컴파일은 못 해봤습니다. 오류는 동작을 유지하면서 고쳐 주세요.
확인: 촬영 시작 1초 뒤 "노출: 1/xxx초, ISO yyy" 가 나오고, 밝은 곳과 그늘을 번갈아 비춰도 화면 밝기가 자동으로 안 바뀌는지.

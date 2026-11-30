# Mac 세션용 작업 지시서 2: LivoxRelay 앱에 맵 탭 추가

## 배경

- LivoxRelay 앱은 이미 xcodegen 프로젝트로 빌드해서 iPad mini에 설치해 둔 상태다 (지난 세션).
- 이번에 앱에 **맵 탭**을 추가한다.
  - 워크스테이션의 맵 서버(`http://<워크스테이션 Tailscale IP>:8080/`)가 띄우는 WebGL 뷰어 페이지를 WKWebView로 보여준다.
  - 맵 탭은 중계 탭과 같은 앱 안에 있어야 한다. 앱이 백그라운드로 가면 iOS가 중계를 멈추기 때문이다.
- **이 코드도 리눅스에서 작성했고, 컴파일해 본 적이 없다.**

## 바뀐 파일

| 파일 | 변경 |
| --- | --- |
| `LivoxRelay/MapTab.swift` | **새 파일**. WKWebView 맵 탭과 위쪽 중계 상태 바. 서버가 아직 안 떠 있으면 2초마다 다시 시도한다 |
| `LivoxRelay/ContentView.swift` | 기존 화면을 `TabView`로 감쌌다 (중계 / 맵). 설정에 "맵 서버 포트"(기본 8080) 칸을 추가했다 |
| `LivoxRelay/RelayEngine.swift` | 변경 없음 |
| `LivoxRelay/LivoxRelayApp.swift` | 변경 없음 |

## 할 일

1. 기존 프로젝트의 소스를 위 파일들로 교체하거나 추가한다. `MapTab.swift`를 타깃에 넣는 것을 잊지 않는다.
2. Info.plist에 다음을 추가한다 (xcodegen이면 `project.yml`의 info properties에 넣는다).
   ```
   NSAppTransportSecurity:
     NSAllowsArbitraryLoadsInWebContent: true
   ```
   - 맵 서버가 Tailscale IP로 plain HTTP를 쓰기 때문이다.
   - 웹뷰에만 적용되는 예외라서 앱의 다른 통신에는 영향이 없다.
3. 빌드하고, 컴파일 에러를 고친 다음 iPad에 설치한다.
4. 무엇을 고쳤는지 짧게 보고한다.

## 바꾸면 안 되는 것

- `RelayEngine.swift`의 동작 전부. 터널 프레임 형식, 포트, IP_BOUND_IF, hello 등이 그대로 유지돼야 한다 (지시서 1과 같다).
- 맵 페이지 URL 형식: `http://<serverIP>:<mapPort>/`. 페이지는 같은 출처의 `map?since=`, `state?path_since=`를 불러 쓴다.

## 완료 기준

- 앱에 "중계", "맵" 탭 두 개가 보인다.
- 맵 탭을 열면 워크스테이션이 꺼져 있어도 앱이 죽지 않고, 2초마다 다시 시도한다.
- 맵 탭에 있는 동안에도 중계가 계속 돈다. 위쪽 상태 바의 pps 숫자가 움직이는 것으로 확인한다.
- 실제 맵 표시 확인은 워크스테이션에서 `FAKE=1 ~/livox_ws/run_field.sh`를 띄운 뒤에 한다 (사용자가 함).

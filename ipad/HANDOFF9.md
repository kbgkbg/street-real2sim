# LivoxRelay v9 빌드 (v8 위에 바뀐 것만)

바뀐 파일: `MapTab.swift` 하나. 워크스테이션 쪽 `viewer/index.html` 도 같이 바뀌었다 (이미 반영됨).

- v8 은 웹뷰 전체를 상태 막대 아래로 내려서 **맵 화면이 내려가 보였다.** v9 는 v7 처럼 맵을 화면 전체에 그대로 두고 상태 막대만 위에 겹친다.
- 대신 막대 높이를 `GeometryReader` 로 재서 웹 페이지의 CSS 변수 `--app-top` 에 넣는다 (`evaluateJavaScript`, 페이지 로드가 끝날 때마다 다시). 뷰어는 첫 줄("매핑 중" / "SLAM 출력 없음" 경고)을 그만큼 아래에 그린다.
- v8 에서 넣은 `contentInsetAdjustmentBehavior = .never` 는 뺐다 (v7 과 같게).

확인: 맵 탭에서 맵 위치는 v7 과 같고, 앱 상태 막대 바로 아래에 뷰어의 "매핑 중" 줄과 "맵 …점 · 경로 …m" 줄이 둘 다 보이는지.

# LivoxRelay v8 빌드 (v7 위에 바뀐 것만)

바뀐 파일: `MapTab.swift` 하나.

- 맵 탭에서 중계 상태 막대가 웹뷰 위에 겹쳐 있어서, 뷰어 맨 윗줄("매핑 중", "SLAM 출력 없음", "발산" 경고)이 가려졌다.
- `ZStack` → `VStack`: 상태 막대를 위에 두고 웹뷰는 그 아래부터 시작한다.
- `web.scrollView.contentInsetAdjustmentBehavior = .never`: 웹 페이지가 위 막대 밑으로 밀려 들어가지 않게.

확인: 맵 탭에서 앱 상태 막대(점 · 중계 상태 · 새로고침) 바로 아래에 뷰어의 "매핑 중" 줄과 "맵 …점 · 경로 …m" 줄이 둘 다 보이는지.

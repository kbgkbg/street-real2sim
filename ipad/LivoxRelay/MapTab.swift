import SwiftUI
import WebKit

/// 워크스테이션 맵 서버(viewer/map_server.py)의 뷰어 페이지를 띄우는 탭.
/// 같은 앱 안에 있어야 다른 앱으로 넘어가지 않아서 중계가 끊기지 않는다.
struct MapTab: View {
    @ObservedObject var relay: RelayEngine
    let url: URL?
    @State private var reloadToken = 0
    @State private var barHeight: CGFloat = 0

    var body: some View {
        // 맵은 v7 처럼 화면 전체에 그대로 두고, 중계 상태 막대만 위에 겹친다.
        // 막대 높이를 재서 웹 페이지에 알려 주면, 뷰어 첫 줄("매핑 중" / "SLAM 출력 없음" 경고)이 막대 아래로 내려온다.
        // (v8 은 웹뷰 전체를 막대 아래로 내려서 맵 화면이 내려가 보였다)
        ZStack(alignment: .top) {
            if let url {
                MapWebView(url: url, reloadToken: reloadToken, topInset: barHeight)
                    .ignoresSafeArea(edges: .bottom)
            } else {
                Text("워크스테이션 IP 를 확인하세요").foregroundStyle(.secondary)
            }
            // 맵을 보는 동안에도 중계 상태가 보이게
            HStack(spacing: 10) {
                Circle().fill(relay.running ? Color.green : Color.gray).frame(width: 8, height: 8)
                Text(relay.status).lineLimit(1)
                if let p = relay.portStats.first(where: { $0.id == 3 }) {
                    Text(String(format: "%.0f pps · %.1f Mbps", p.pps, p.mbps)).monospacedDigit()
                }
                Spacer()
                Button {
                    reloadToken += 1
                } label: {
                    Image(systemName: "arrow.clockwise")
                }
            }
            .font(.footnote)
            .padding(.horizontal, 12)
            .padding(.vertical, 6)
            .background(.ultraThinMaterial)
            .background(GeometryReader { g in
                Color.clear
                    .onAppear { barHeight = g.size.height }
                    .onChange(of: g.size.height) { _, h in barHeight = h }
            })
        }
    }
}

struct MapWebView: UIViewRepresentable {
    let url: URL
    let reloadToken: Int
    let topInset: CGFloat   // 웹 페이지 위에 겹친 상태 막대 높이 (pt)

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> WKWebView {
        let web = WKWebView(frame: .zero, configuration: WKWebViewConfiguration())
        web.navigationDelegate = context.coordinator
        web.scrollView.isScrollEnabled = false
        web.scrollView.bounces = false
        web.isOpaque = false
        web.backgroundColor = UIColor(red: 0.063, green: 0.075, blue: 0.09, alpha: 1)
        context.coordinator.load(web, url)
        return web
    }

    func updateUIView(_ web: WKWebView, context: Context) {
        let c = context.coordinator
        c.topInset = topInset
        if c.url != url || c.reloadToken != reloadToken {
            c.reloadToken = reloadToken
            c.load(web, url)
        } else {
            c.applyInset(web)
        }
    }

    final class Coordinator: NSObject, WKNavigationDelegate {
        var url: URL?
        var reloadToken = 0
        var topInset: CGFloat = 0
        private var retry: DispatchWorkItem?

        /// 뷰어 페이지(index.html)의 CSS 변수 --app-top 에 막대 높이를 넣는다. 페이지가 다시 열릴 때마다 다시 넣는다.
        func applyInset(_ web: WKWebView) {
            web.evaluateJavaScript("document.documentElement.style.setProperty('--app-top', '\(Int(topInset.rounded()))px')")
        }

        func webView(_ web: WKWebView, didFinish navigation: WKNavigation!) {
            applyInset(web)
        }

        func load(_ web: WKWebView, _ url: URL) {
            self.url = url
            retry?.cancel()
            web.load(URLRequest(url: url, cachePolicy: .reloadIgnoringLocalCacheData, timeoutInterval: 5))
        }

        // 맵 서버가 아직 안 떠 있으면 2초 뒤 다시 시도
        func webView(_ web: WKWebView, didFailProvisionalNavigation navigation: WKNavigation!, withError error: Error) {
            scheduleRetry(web)
        }

        func webView(_ web: WKWebView, didFail navigation: WKNavigation!, withError error: Error) {
            scheduleRetry(web)
        }

        private func scheduleRetry(_ web: WKWebView) {
            guard let url else { return }
            let work = DispatchWorkItem { [weak self, weak web] in
                guard let self, let web else { return }
                self.load(web, url)
            }
            retry = work
            DispatchQueue.main.asyncAfter(deadline: .now() + 2, execute: work)
        }
    }
}

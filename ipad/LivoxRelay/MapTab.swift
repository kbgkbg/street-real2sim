import SwiftUI
import WebKit

/// 워크스테이션 맵 서버(viewer/map_server.py)의 뷰어 페이지를 띄우는 탭.
/// 같은 앱 안에 있어야 다른 앱으로 넘어가지 않아서 중계가 끊기지 않는다.
struct MapTab: View {
    @ObservedObject var relay: RelayEngine
    let url: URL?
    @State private var reloadToken = 0

    var body: some View {
        // 중계 상태 막대를 위에 두고 웹뷰는 그 아래부터 시작한다.
        // (v7 까지는 막대가 웹뷰 위에 겹쳐서, 뷰어 첫 줄 "매핑 중" / "SLAM 출력 없음" 경고가 가려졌다)
        VStack(spacing: 0) {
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

            if let url {
                MapWebView(url: url, reloadToken: reloadToken)
                    .ignoresSafeArea(edges: .bottom)
            } else {
                Text("워크스테이션 IP 를 확인하세요").foregroundStyle(.secondary)
                    .frame(maxWidth: .infinity, maxHeight: .infinity)
            }
        }
    }
}

struct MapWebView: UIViewRepresentable {
    let url: URL
    let reloadToken: Int

    func makeCoordinator() -> Coordinator { Coordinator() }

    func makeUIView(context: Context) -> WKWebView {
        let web = WKWebView(frame: .zero, configuration: WKWebViewConfiguration())
        web.navigationDelegate = context.coordinator
        web.scrollView.isScrollEnabled = false
        web.scrollView.bounces = false
        web.scrollView.contentInsetAdjustmentBehavior = .never   // 웹 페이지가 위 막대 밑으로 밀려 들어가지 않게
        web.isOpaque = false
        web.backgroundColor = UIColor(red: 0.063, green: 0.075, blue: 0.09, alpha: 1)
        context.coordinator.load(web, url)
        return web
    }

    func updateUIView(_ web: WKWebView, context: Context) {
        let c = context.coordinator
        if c.url != url || c.reloadToken != reloadToken {
            c.reloadToken = reloadToken
            c.load(web, url)
        }
    }

    final class Coordinator: NSObject, WKNavigationDelegate {
        var url: URL?
        var reloadToken = 0
        private var retry: DispatchWorkItem?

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

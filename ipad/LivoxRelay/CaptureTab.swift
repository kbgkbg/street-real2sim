import SwiftUI

/// 3DGS 용 촬영 탭: 녹화 시작/중지, 상태, 저장된 세션을 워크스테이션으로 올리기.
struct CaptureTab: View {
    @ObservedObject var capture: CaptureEngine
    @StateObject private var uploader = CaptureUploader()
    let uploadBase: URL?
    @State private var sessions: [String] = []
    @State private var pendingDelete: String?
    @State private var sizes: [String: String] = [:]   // 화면을 다시 그릴 때마다 폴더를 세지 않게 refresh 때만 계산
    @AppStorage("frameInterval2") private var frameInterval = 0.15
    @AppStorage("lockExposure") private var lockExposure = true

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    Button(capture.recording ? "촬영 중지" : "촬영 시작") {
                        if capture.recording {
                            capture.stop()
                            DispatchQueue.main.asyncAfter(deadline: .now() + 0.5) { refresh() }
                        } else {
                            capture.frameInterval = frameInterval
                            capture.lockExposure = lockExposure
                            capture.start()
                        }
                    }
                    .font(.headline)
                    if !capture.message.isEmpty {
                        Text(capture.message).foregroundStyle(.red)
                    }
                    Text("라이다와 아이패드를 단단히 고정한 상태로 찍어야 합니다. 시작 직후 몇 초간 여러 방향으로 흔들어 주면 시간 맞추기가 정확해집니다.")
                        .font(.footnote)
                        .foregroundStyle(.secondary)
                }

                Section("설정") {
                    Stepper(value: $frameInterval, in: 0.1...2.0, step: 0.05) {
                        HStack {
                            Text("사진 간격")
                            Spacer()
                            Text(String(format: "%.2f초", frameInterval)).monospacedDigit().foregroundStyle(.secondary)
                        }
                    }
                    Toggle("노출·화이트밸런스 고정", isOn: $lockExposure)
                    Text("켜면 촬영 시작 1초 뒤의 밝기·색으로 고정합니다. 낮에 해·그늘을 번갈아 찍어도 같은 벽이 같은 색으로 찍혀 3DGS 가 선명해집니다.")
                        .font(.footnote).foregroundStyle(.secondary)
                }
                .disabled(capture.recording)

                Section("현재 촬영") {
                    row("세션", capture.sessionName ?? "-")
                    row("추적 상태", capture.tracking)
                    row("사진", "\(capture.frameCount)장")
                    row("IMU", "\(capture.imuCount)개")
                    row("용량", String(format: "%.1f MB", Double(capture.bytesWritten) / 1e6))
                    if !capture.exposureNote.isEmpty {
                        row("노출", capture.exposureNote)
                    }
                    if let thumb = capture.thumbnail {
                        Image(uiImage: thumb).resizable().scaledToFit().frame(maxHeight: 220)
                    }
                }

                Section("저장된 세션") {
                    if sessions.isEmpty {
                        Text("없음").foregroundStyle(.secondary)
                    }
                    ForEach(sessions, id: \.self) { name in
                        HStack {
                            VStack(alignment: .leading) {
                                Text(name).monospacedDigit()
                                Text(sizes[name] ?? "").font(.caption).foregroundStyle(.secondary)
                            }
                            Spacer()
                            if uploader.current == name {
                                Text(uploader.progressText).font(.footnote).foregroundStyle(.secondary)
                            } else {
                                Button("올리기") {
                                    if let base = uploadBase {
                                        uploader.upload(session: name, to: base)
                                    }
                                }
                                .disabled(uploader.current != nil || capture.recording || uploadBase == nil)
                                .buttonStyle(.borderless)
                                Button(role: .destructive) { pendingDelete = name } label: {
                                    Image(systemName: "trash")
                                }
                                .buttonStyle(.borderless)
                                .disabled(capture.recording && capture.sessionName == name)
                            }
                        }
                        .swipeActions {
                            Button("삭제", role: .destructive) { pendingDelete = name }
                        }
                    }
                    if !uploader.lastResult.isEmpty {
                        Text(uploader.lastResult).font(.footnote).foregroundStyle(.secondary)
                    }
                }
            }
            .navigationTitle("3DGS 촬영")
            .onAppear(perform: refresh)
            .confirmationDialog("세션 \(pendingDelete ?? "")을(를) 지울까요? 아이패드에서만 지워지고 되돌릴 수 없어요. 워크스테이션에 올린 것은 남아 있어요.",
                                isPresented: Binding(get: { pendingDelete != nil }, set: { if !$0 { pendingDelete = nil } }),
                                titleVisibility: .visible) {
                Button("삭제", role: .destructive) {
                    if let name = pendingDelete { delete(name) }
                    pendingDelete = nil
                }
                Button("취소", role: .cancel) { pendingDelete = nil }
            }
        }
    }

    private func refresh() {
        let root = CaptureEngine.capturesRoot
        let names = (try? FileManager.default.contentsOfDirectory(atPath: root.path)) ?? []
        sessions = names.sorted(by: >)
        sizes = Dictionary(uniqueKeysWithValues: sessions.map { ($0, Self.sizeText($0)) })
    }

    /// 세션 폴더 크기와 사진 수
    static func sizeText(_ name: String) -> String {
        let dir = CaptureEngine.capturesRoot.appendingPathComponent(name)
        var bytes = 0, photos = 0
        if let e = FileManager.default.enumerator(at: dir, includingPropertiesForKeys: [.fileSizeKey]) {
            for case let url as URL in e {
                bytes += (try? url.resourceValues(forKeys: [.fileSizeKey]).fileSize) ?? 0
                if url.pathExtension == "jpg" { photos += 1 }
            }
        }
        return "사진 \(photos)장 · " + ByteCountFormatter.string(fromByteCount: Int64(bytes), countStyle: .file)
    }

    private func delete(_ name: String) {
        guard !(capture.recording && capture.sessionName == name), uploader.current != name else { return }
        try? FileManager.default.removeItem(at: CaptureEngine.capturesRoot.appendingPathComponent(name))
        refresh()
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(value).monospacedDigit().foregroundStyle(.secondary)
        }
    }
}

/// 세션 폴더의 파일을 하나씩 HTTP PUT 으로 워크스테이션(viewer/capture_upload_server.py)에 올린다.
/// 이미 같은 크기로 올라간 파일은 서버가 알려주면 건너뛰므로 중간에 끊겨도 다시 누르면 이어서 올라간다.
@MainActor
final class CaptureUploader: ObservableObject {
    @Published private(set) var current: String?
    @Published private(set) var progressText = ""
    @Published private(set) var lastResult = ""

    func upload(session: String, to base: URL) {
        current = session
        progressText = "준비 중"
        Task {
            let result = await run(session: session, base: base)
            lastResult = result
            current = nil
        }
    }

    private func run(session: String, base: URL) async -> String {
        let dir = CaptureEngine.capturesRoot.appendingPathComponent(session)
        guard let enumerator = FileManager.default.enumerator(at: dir, includingPropertiesForKeys: [.isRegularFileKey, .fileSizeKey]) else {
            return "\(session): 폴더를 읽을 수 없음"
        }
        var files: [(URL, String, Int)] = []
        for case let url as URL in enumerator {
            let values = try? url.resourceValues(forKeys: [.isRegularFileKey, .fileSizeKey])
            guard values?.isRegularFile == true else { continue }
            // /var 와 /private/var 가 섞여 나와서 단순 치환하면 "/private" 가 남았다 (privateframes.jsonl). 실제 경로로 맞춘 뒤 자른다
            let base = dir.resolvingSymlinksInPath().path + "/"
            let full = url.resolvingSymlinksInPath().path
            guard full.hasPrefix(base) else { continue }
            let rel = String(full.dropFirst(base.count))
            files.append((url, rel, values?.fileSize ?? 0))
        }
        // 메타 파일은 마지막에 올려서, 서버에 meta.json 이 있으면 다 올라간 것으로 볼 수 있게 한다
        files.sort { ($0.1 == "meta.json" ? 1 : 0, $0.1) < ($1.1 == "meta.json" ? 1 : 0, $1.1) }
        var done = 0, skipped = 0
        for (url, rel, size) in files {
            let target = base.appendingPathComponent(session).appendingPathComponent(rel)
            do {
                if try await remoteSize(target) == size {
                    skipped += 1
                } else {
                    var req = URLRequest(url: target)
                    req.httpMethod = "PUT"
                    req.timeoutInterval = 60
                    let (_, resp) = try await URLSession.shared.upload(for: req, fromFile: url)
                    guard (resp as? HTTPURLResponse)?.statusCode == 200 else {
                        return "\(session): \(rel) 올리기 실패 (HTTP \((resp as? HTTPURLResponse)?.statusCode ?? 0))"
                    }
                }
            } catch {
                return "\(session): \(rel) 에서 끊김 (\(error.localizedDescription)). 다시 누르면 이어서 올림"
            }
            done += 1
            progressText = "\(done)/\(files.count)"
        }
        return "\(session): \(files.count)개 완료 (이미 있던 파일 \(skipped)개 건너뜀)"
    }

    private func remoteSize(_ url: URL) async throws -> Int? {
        var req = URLRequest(url: url)
        req.httpMethod = "HEAD"
        req.timeoutInterval = 10
        let (_, resp) = try await URLSession.shared.data(for: req)
        guard let http = resp as? HTTPURLResponse, http.statusCode == 200 else { return nil }
        return Int(http.value(forHTTPHeaderField: "Content-Length") ?? "")
    }
}

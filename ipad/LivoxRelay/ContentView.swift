import SwiftUI
import UIKit

struct ContentView: View {
    @StateObject private var relay = RelayEngine()
    @StateObject private var capture = CaptureEngine()
    @AppStorage("serverIP") private var serverIP = ""
    @AppStorage("serverPort") private var serverPort = 57000
    @AppStorage("localIP") private var localIP = "192.168.1.50"
    @AppStorage("lidarIP") private var lidarIP = "192.168.1.142"
    @AppStorage("duplicateIMU") private var duplicateIMU = true
    @AppStorage("mapPort") private var mapPort = 8080

    var body: some View {
        TabView {
            relayTab
                .tabItem { Label("중계", systemImage: "antenna.radiowaves.left.and.right") }
            MapTab(relay: relay, url: URL(string: "http://\(serverIP):\(mapPort)/"))
                .tabItem { Label("맵", systemImage: "map") }
            CaptureTab(capture: capture, uploadBase: URL(string: "http://\(serverIP):8081/upload"))
                .tabItem { Label("촬영", systemImage: "camera") }
        }
        // 화면이 꺼지면 앱이 멈추고 중계·촬영도 끊긴다
        .onChange(of: relay.running) { _, running in
            UIApplication.shared.isIdleTimerDisabled = running || capture.recording
        }
        .onChange(of: capture.recording) { _, recording in
            UIApplication.shared.isIdleTimerDisabled = recording || relay.running
        }
    }

    private var relayTab: some View {
        NavigationStack {
            Form {
                Section("연결 설정") {
                    field("워크스테이션 (Tailscale IP)", text: $serverIP)
                    HStack {
                        Text("터널 포트")
                        Spacer()
                        TextField("57000", value: $serverPort, format: .number.grouping(.never))
                            .keyboardType(.numberPad)
                            .multilineTextAlignment(.trailing)
                    }
                    HStack {
                        Text("맵 서버 포트")
                        Spacer()
                        TextField("8080", value: $mapPort, format: .number.grouping(.never))
                            .keyboardType(.numberPad)
                            .multilineTextAlignment(.trailing)
                    }
                    field("아이패드 이더넷 IP", text: $localIP)
                    field("라이다 IP", text: $lidarIP)
                    Toggle("IMU 두 번 보내기", isOn: $duplicateIMU)
                }
                .disabled(relay.running)

                Section {
                    Button(relay.running ? "중지" : "시작") {
                        if relay.running {
                            relay.stop()
                        } else {
                            relay.start(.init(serverIP: serverIP, serverPort: UInt16(clamping: serverPort),
                                              localIP: localIP, lidarIP: lidarIP, duplicateIMU: duplicateIMU))
                        }
                    }
                    .disabled(relay.stopping)
                    .font(.headline)
                    Text(relay.status)
                        .foregroundStyle(.secondary)
                }

                Section("라이다 → 워크스테이션 (초당)") {
                    if relay.portStats.isEmpty {
                        Text(relay.running ? "라이다 패킷 없음" : "-").foregroundStyle(.secondary)
                    }
                    ForEach(relay.portStats) { s in
                        row(s.name, String(format: "%.0f pps · %.2f Mbps", s.pps, s.mbps))
                    }
                    row("터널 송신 합계", String(format: "%.2f Mbps", relay.tunnelMbps))
                    row("받은 제어 명령 (누적)", "\(relay.commandsFromServer)")
                    if relay.running {
                        row("기압 고도 (시작 기준)", relay.relativeAltitude.map { String(format: "%+.2f m", $0) }
                            ?? (relay.altimeterNote.isEmpty ? "기다리는 중" : relay.altimeterNote))
                        row("GPS 정확도", relay.gpsAccuracy.map { String(format: "±%.0f m", $0) }
                            ?? (relay.gpsNote.isEmpty ? "기다리는 중" : relay.gpsNote))
                    }
                }
            }
            .navigationTitle("Livox 중계")
        }
    }

    private func field(_ label: String, text: Binding<String>) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, text: text)
                .keyboardType(.numbersAndPunctuation)
                .autocorrectionDisabled()
                .textInputAutocapitalization(.never)
                .multilineTextAlignment(.trailing)
        }
    }

    private func row(_ label: String, _ value: String) -> some View {
        HStack {
            Text(label)
            Spacer()
            Text(value).monospacedDigit().foregroundStyle(.secondary)
        }
    }
}

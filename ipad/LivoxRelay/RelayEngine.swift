import CoreMotion
import Darwin
import Foundation

/// Livox 라이다(이더넷) <-> 워크스테이션 중계 데몬(Tailscale) UDP 중계.
/// 터널 프레임: [port_id 1B][seq 4B big-endian][원본 페이로드]
/// port_id 1 명령, 2 상태 푸시, 3 포인트, 4 IMU, 5 로그, 0xFD GPS, 0xFE 기압 고도, 0xFF hello
final class RelayEngine: ObservableObject {
    struct Config {
        var serverIP: String
        var serverPort: UInt16
        var localIP: String
        var lidarIP: String
        var duplicateIMU: Bool
    }

    struct PortStat: Identifiable {
        let id: Int
        let name: String
        let pps: Double
        let mbps: Double
    }

    @Published private(set) var running = false
    @Published private(set) var stopping = false  // 이전 소켓이 닫힐 때까지 다시 시작 금지
    @Published private(set) var status = "정지"
    @Published private(set) var portStats: [PortStat] = []
    @Published private(set) var tunnelMbps = 0.0
    @Published private(set) var commandsFromServer = 0
    /// 기압계 상대 고도 (중계 시작 때 0 m). 기압계가 없거나 권한이 없으면 nil
    @Published private(set) var relativeAltitude: Double?
    @Published private(set) var altimeterNote = ""
    /// GPS 수평 정확도(m). 없으면 nil
    @Published private(set) var gpsAccuracy: Double?
    @Published private(set) var gpsNote = ""

    private static let portIDs = 1...5
    private static let portNames = [1: "명령 응답", 2: "상태", 3: "포인트", 4: "IMU", 5: "로그"]
    private static let helloID: UInt8 = 0xFF
    private static let altitudeID: UInt8 = 0xFE
    private static let gpsID: UInt8 = 0xFD
    private static let headerSize = 5
    private static let ipBoundIf: Int32 = 25  // IP_BOUND_IF (netinet/in.h)
    // 로컬 네트워크 권한 요청을 일찍 띄우기 위해 시작할 때 라이다로 한 번 보내는 탐색 요청
    private static let discoveryRequest: [UInt8] = [
        0xAA, 0x00, 0x18, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x0A, 0x92, 0x00, 0x00, 0x00, 0x00,
    ]

    private static func lidarPort(_ pid: Int) -> UInt16 { UInt16(56000 + pid * 100) }
    private static func hostPort(_ pid: Int) -> UInt16 { UInt16(56001 + pid * 100) }

    private let lock = NSLock()
    private var alive = false
    private var generation = 0  // 다시 시작했을 때 이전 루프가 섞이지 않게
    private var seq: UInt32 = 0
    private var rxCount: [Int: Int] = [:]
    private var rxBytes: [Int: Int] = [:]
    private var txBytes = 0
    private var cmdCount = 0
    private var lastServerFrame: Date?

    private var lidarSockets: [Int: Int32] = [:]
    private var tunnelSocket: Int32 = -1
    private var serverAddr = sockaddr_in()
    private var lidarAddr: in_addr_t = 0
    private var duplicateIMU = false
    private var timers: [Timer] = []
    private let altimeter = CMAltimeter()
    private let gps = GPSRecorder()
    // 작업 모드 설정 명령 (cmd 0x0100, key 0x001A work_tgt_mode). 드라이버가 보내는 것과 같은 형식이고 CRC 는 미리 계산했다.
    // seq 0x7FF0000x 는 앱이 보낸 것이라 라이다의 응답을 서버로 넘기지 않는다.
    private static let workModeNormal: [UInt8] = [  // 1: 측정 (모터 돎)
        0xAA, 0x00, 0x21, 0x00, 0x01, 0x00, 0xF0, 0x7F, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x85, 0x36, 0x6F, 0xD5, 0xE7, 0xAD, 0x01, 0x00, 0x00, 0x00, 0x1A, 0x00, 0x01, 0x00, 0x01,
    ]
    private static let workModeIdle: [UInt8] = [    // 2: 대기 (모터 멈춤, 켤 때와 같은 상태)
        0xAA, 0x00, 0x21, 0x00, 0x02, 0x00, 0xF0, 0x7F, 0x00, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
        0x26, 0xBB, 0xD5, 0x84, 0xEE, 0x34, 0x01, 0x00, 0x00, 0x00, 0x1A, 0x00, 0x01, 0x00, 0x02,
    ]

    private func sendWorkMode(_ packet: [UInt8], fd: Int32) {
        // UDP 라 세 번 보낸다. 같은 설정을 여러 번 받아도 라이다에는 문제없다.
        for _ in 0..<3 { packet.withUnsafeBytes { sendToLidar(fd: fd, $0.baseAddress!, $0.count, port: 56100) } }
    }

    private let loops = DispatchGroup()

    func start(_ config: Config) {
        guard !running, !stopping else { return }
        do {
            try open(config)
        } catch {
            closeSockets()
            status = "시작 실패: \(error.localizedDescription)"
            return
        }
        lock.lock()
        alive = true
        generation += 1
        let gen = generation
        lock.unlock()
        let tunnel = tunnelSocket, lidarFDs = lidarSockets
        for (pid, fd) in lidarFDs {
            DispatchQueue.global(qos: .userInteractive).async(group: loops) { [self] in
                lidarLoop(gen: gen, pid: pid, fd: fd, tunnel: tunnel)
            }
        }
        DispatchQueue.global(qos: .userInteractive).async(group: loops) { [self] in
            tunnelLoop(gen: gen, tunnel: tunnel, lidarFDs: lidarFDs)
        }

        Self.discoveryRequest.withUnsafeBytes { sendToLidar(fd: lidarFDs[1]!, $0.baseAddress!, $0.count, port: 56000) }
        // 중지할 때 라이다를 대기로 돌려 놓으므로, 다시 시작하면 측정 모드로 깨운다.
        // (워크스테이션 드라이버는 처음 한 번만 설정하므로 앱이 깨워야 한다.)
        sendWorkMode(Self.workModeNormal, fd: lidarFDs[1]!)
        timers = [
            Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { [weak self] _ in self?.sendHello() },
            Timer.scheduledTimer(withTimeInterval: 1, repeats: true) { [weak self] _ in self?.publishStats() },
        ]
        sendHello()
        startAltimeter()
        startGPS()
        running = true
        status = "중계 중 · 서버 응답 대기"
    }

    func stop() {
        guard running else { return }
        if let cmd = lidarSockets[1] { sendWorkMode(Self.workModeIdle, fd: cmd) }  // 라이다 모터 멈춤
        altimeter.stopRelativeAltitudeUpdates()
        relativeAltitude = nil
        gps.stop()
        gpsAccuracy = nil
        timers.forEach { $0.invalidate() }
        timers = []
        lock.lock()
        alive = false
        lock.unlock()
        // 루프가 모두 끝난 뒤에 닫는다 (recv 타임아웃 0.5초)
        let fds = Array(lidarSockets.values) + [tunnelSocket]
        lidarSockets = [:]
        tunnelSocket = -1
        stopping = true
        loops.notify(queue: .main) { [self] in
            fds.forEach { Darwin.close($0) }
            stopping = false
        }
        running = false
        status = "정지"
        portStats = []
        tunnelMbps = 0
    }

    // MARK: - 소켓 준비

    private func open(_ config: Config) throws {
        guard let ifIndex = Self.interfaceIndex(for: config.localIP) else {
            throw RelayError("이더넷에 \(config.localIP) 주소가 없음 (설정 > 이더넷에서 수동 IP 확인)")
        }
        guard inet_addr(config.serverIP) != in_addr_t.max, inet_addr(config.lidarIP) != in_addr_t.max else {
            throw RelayError("IP 형식이 잘못됨")
        }
        for pid in Self.portIDs {
            lidarSockets[pid] = try Self.makeSocket(ip: config.localIP, port: Self.hostPort(pid), ifIndex: ifIndex)
        }
        tunnelSocket = try Self.makeSocket(ip: nil, port: 0, ifIndex: nil)
        serverAddr = Self.makeAddr(config.serverIP, config.serverPort)
        lidarAddr = inet_addr(config.lidarIP)
        duplicateIMU = config.duplicateIMU
        lock.lock()
        seq = 0
        rxCount = [:]
        rxBytes = [:]
        txBytes = 0
        cmdCount = 0
        lastServerFrame = nil
        lock.unlock()
    }

    private func closeSockets() {
        for fd in lidarSockets.values { Darwin.close(fd) }
        lidarSockets = [:]
        if tunnelSocket >= 0 { Darwin.close(tunnelSocket) }
        tunnelSocket = -1
    }

    // MARK: - 중계 루프

    /// 라이다 -> 서버
    private func lidarLoop(gen: Int, pid: Int, fd: Int32, tunnel: Int32) {
        var buf = [UInt8](repeating: 0, count: 2048)
        var from = sockaddr_in()
        while isAlive(gen) {
            var len = socklen_t(MemoryLayout<sockaddr_in>.size)
            let n = buf.withUnsafeMutableBytes { raw in
                withUnsafeMutablePointer(to: &from) { fp in
                    fp.withMemoryRebound(to: Darwin.sockaddr.self, capacity: 1) { sp in
                        recvfrom(fd, raw.baseAddress! + Self.headerSize, raw.count - Self.headerSize, 0, sp, &len)
                    }
                }
            }
            guard n > 0, from.sin_addr.s_addr == lidarAddr else { continue }
            let h = Self.headerSize
            if pid == 1, n >= 8, buf[h + 7] == 0x7F, buf[h + 6] == 0xF0, buf[h + 5] == 0x00 { continue }  // 앱이 보낸 명령의 응답
            let s = nextSeq()
            buf[0] = UInt8(pid)
            buf[1] = UInt8(truncatingIfNeeded: s >> 24)
            buf[2] = UInt8(truncatingIfNeeded: s >> 16)
            buf[3] = UInt8(truncatingIfNeeded: s >> 8)
            buf[4] = UInt8(truncatingIfNeeded: s)
            let total = n + Self.headerSize
            let copies = (pid == 4 && duplicateIMU) ? 2 : 1
            buf.withUnsafeBytes { raw in
                for _ in 0..<copies { sendToServer(fd: tunnel, raw.baseAddress!, total) }
            }
            lock.lock()
            rxCount[pid, default: 0] += 1
            rxBytes[pid, default: 0] += n
            txBytes += total * copies
            lock.unlock()
        }
    }

    /// 서버 -> 라이다 (드라이버가 보낸 명령)
    private func tunnelLoop(gen: Int, tunnel: Int32, lidarFDs: [Int: Int32]) {
        var buf = [UInt8](repeating: 0, count: 2048)
        while isAlive(gen) {
            let n = buf.withUnsafeMutableBytes { recv(tunnel, $0.baseAddress!, $0.count, 0) }
            guard n >= Self.headerSize else { continue }
            let pid = Int(buf[0])
            lock.lock()
            lastServerFrame = Date()
            if pid == 1 { cmdCount += 1 }
            lock.unlock()
            guard let fd = lidarFDs[pid] else { continue }
            buf.withUnsafeBytes { raw in
                sendToLidar(fd: fd, raw.baseAddress! + Self.headerSize, n - Self.headerSize, port: Self.lidarPort(pid))
            }
        }
    }

    private func sendHello() {
        guard tunnelSocket >= 0 else { return }
        let frame: [UInt8] = [Self.helloID, 0, 0, 0, 0]
        frame.withUnsafeBytes { sendToServer(fd: tunnelSocket, $0.baseAddress!, $0.count) }
    }

    /// 기압계 상대 고도를 워크스테이션으로 보낸다 (약 1초마다). 워크스테이션의 루프 보정이 높이 오차를 잡는 데 쓴다.
    /// 프레임: [0xFE][0 x4][uptime f64][상대 고도 m f64][기압 kPa f64] (리틀 엔디언). 잃어버려도 되게 두 번 보낸다.
    private func startAltimeter() {
        guard CMAltimeter.isRelativeAltitudeAvailable() else {
            altimeterNote = "기압계 없음"
            return
        }
        altimeterNote = ""
        altimeter.startRelativeAltitudeUpdates(to: .main) { [weak self] data, error in
            guard let self else { return }
            if let error {
                self.altimeterNote = "기압계 오류: \(error.localizedDescription) (설정 > 개인정보 > 동작 및 피트니스 확인)"
                return
            }
            guard let data, self.tunnelSocket >= 0 else { return }
            let alt = data.relativeAltitude.doubleValue
            self.relativeAltitude = alt
            var frame: [UInt8] = [Self.altitudeID, 0, 0, 0, 0]
            for v in [data.timestamp, alt, data.pressure.doubleValue] {
                withUnsafeBytes(of: v.bitPattern.littleEndian) { frame.append(contentsOf: $0) }
            }
            for _ in 0..<2 {
                frame.withUnsafeBytes { self.sendToServer(fd: self.tunnelSocket, $0.baseAddress!, $0.count) }
            }
        }
    }

    /// GPS 를 워크스테이션으로 보낸다 (약 1초마다). 워크스테이션 relay_daemon 이 logs/gps/ 에 저장한다.
    /// 프레임: [0xFD][0 x4][벽시계 f64][위도 f64][경도 f64][고도 해수면 f64][고도 타원체 f64][수평 정확도 f64][수직 정확도 f64][방향 f64][속도 f64]
    /// (리틀 엔디언). 잃어버려도 되게 두 번 보낸다.
    private func startGPS() {
        gpsNote = ""
        gps.onStatus = { [weak self] msg in DispatchQueue.main.async { self?.gpsNote = msg } }
        gps.onLocation = { [weak self] l in
            guard let self, self.tunnelSocket >= 0 else { return }
            self.gpsAccuracy = l.horizontalAccuracy
            var frame: [UInt8] = [Self.gpsID, 0, 0, 0, 0]
            for v in [l.timestamp.timeIntervalSince1970, l.coordinate.latitude, l.coordinate.longitude, l.altitude,
                      l.ellipsoidalAltitude, l.horizontalAccuracy, l.verticalAccuracy, l.course, l.speed] {
                withUnsafeBytes(of: v.bitPattern.littleEndian) { frame.append(contentsOf: $0) }
            }
            for _ in 0..<2 {
                frame.withUnsafeBytes { self.sendToServer(fd: self.tunnelSocket, $0.baseAddress!, $0.count) }
            }
        }
        gps.start()
    }

    private func sendToServer(fd: Int32, _ p: UnsafeRawPointer, _ n: Int) {
        var addr = serverAddr
        withUnsafePointer(to: &addr) { ap in
            ap.withMemoryRebound(to: Darwin.sockaddr.self, capacity: 1) {
                _ = sendto(fd, p, n, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
    }

    private func sendToLidar(fd: Int32, _ p: UnsafeRawPointer, _ n: Int, port: UInt16) {
        var addr = sockaddr_in()
        addr.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        addr.sin_family = sa_family_t(AF_INET)
        addr.sin_port = port.bigEndian
        addr.sin_addr.s_addr = lidarAddr
        withUnsafePointer(to: &addr) { ap in
            ap.withMemoryRebound(to: Darwin.sockaddr.self, capacity: 1) {
                _ = sendto(fd, p, n, 0, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
    }

    // MARK: - 통계

    private func publishStats() {
        lock.lock()
        let counts = rxCount, bytes = rxBytes, tx = txBytes, cmds = cmdCount, last = lastServerFrame
        rxCount = [:]
        rxBytes = [:]
        txBytes = 0
        lock.unlock()

        portStats = Self.portIDs.compactMap { pid in
            guard let c = counts[pid] else { return nil }
            return PortStat(id: pid, name: Self.portNames[pid]!, pps: Double(c),
                            mbps: Double(bytes[pid, default: 0]) * 8 / 1e6)
        }
        tunnelMbps = Double(tx) * 8 / 1e6
        commandsFromServer = cmds
        if let last {
            let ago = Date().timeIntervalSince(last)
            status = ago < 3 ? "중계 중 · 서버 연결됨" : String(format: "중계 중 · 서버 응답 없음 (%.0f초)", ago)
        }
    }

    // MARK: - 유틸

    private func nextSeq() -> UInt32 {
        lock.lock()
        defer { lock.unlock() }
        seq &+= 1
        return seq
    }

    private func isAlive(_ gen: Int) -> Bool {
        lock.lock()
        defer { lock.unlock() }
        return alive && generation == gen
    }

    private static func makeAddr(_ ip: String, _ port: UInt16) -> sockaddr_in {
        var a = sockaddr_in()
        a.sin_len = UInt8(MemoryLayout<sockaddr_in>.size)
        a.sin_family = sa_family_t(AF_INET)
        a.sin_port = port.bigEndian
        a.sin_addr.s_addr = inet_addr(ip)
        return a
    }

    private static func makeSocket(ip: String?, port: UInt16, ifIndex: UInt32?) throws -> Int32 {
        let fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)
        guard fd >= 0 else { throw RelayError("socket 생성 실패 (errno \(errno))") }
        let intSize = socklen_t(MemoryLayout<Int32>.size)
        var on: Int32 = 1
        setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, intSize)
        var bufSize: Int32 = 4 << 20
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &bufSize, intSize)
        setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &bufSize, intSize)
        var timeout = timeval(tv_sec: 0, tv_usec: 500_000)
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, socklen_t(MemoryLayout<timeval>.size))
        if var idx = ifIndex {
            setsockopt(fd, IPPROTO_IP, ipBoundIf, &idx, socklen_t(MemoryLayout<UInt32>.size))
        }
        var addr = makeAddr(ip ?? "0.0.0.0", port)
        let r = withUnsafePointer(to: &addr) { ap in
            ap.withMemoryRebound(to: Darwin.sockaddr.self, capacity: 1) {
                bind(fd, $0, socklen_t(MemoryLayout<sockaddr_in>.size))
            }
        }
        if r != 0 {
            let e = errno
            Darwin.close(fd)
            throw RelayError("\(ip ?? "0.0.0.0"):\(port) bind 실패 (errno \(e))")
        }
        return fd
    }

    /// 주어진 IPv4 주소를 가진 인터페이스 번호 (이더넷 어댑터 찾기)
    private static func interfaceIndex(for ip: String) -> UInt32? {
        let target = inet_addr(ip)
        var ifap: UnsafeMutablePointer<ifaddrs>?
        guard getifaddrs(&ifap) == 0 else { return nil }
        defer { freeifaddrs(ifap) }
        var cur = ifap
        while let p = cur {
            if let sa = p.pointee.ifa_addr, sa.pointee.sa_family == sa_family_t(AF_INET) {
                let addr = sa.withMemoryRebound(to: sockaddr_in.self, capacity: 1) { $0.pointee.sin_addr.s_addr }
                if addr == target { return if_nametoindex(p.pointee.ifa_name) }
            }
            cur = p.pointee.ifa_next
        }
        return nil
    }
}

struct RelayError: LocalizedError {
    let message: String
    init(_ message: String) { self.message = message }
    var errorDescription: String? { message }
}

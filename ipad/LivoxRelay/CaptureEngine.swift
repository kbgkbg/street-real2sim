import ARKit
import AVFoundation
import CoreImage
import CoreMotion
import Foundation
import ImageIO
import UIKit

/// 3DGS 용 촬영: ARKit 카메라 프레임(JPEG + 내부 파라미터 + ARKit 자세)과 IMU 를 같은 시계(systemUptime)로 기록한다.
/// 나중에 워크스테이션에서 아이패드 IMU 와 라이다 IMU 의 회전 속도를 맞춰 시간 차이를 구하고,
/// FAST-LIO 자세를 각 사진에 붙여 3DGS 를 학습한다.
///
/// Documents/captures/<세션>/
///   meta.json      기기, 시작/끝의 (wall, uptime) 짝, 설정
///   frames.jsonl   프레임마다 한 줄: t, file, w, h, K(3x3 행 우선), T_world_cam(4x4 행 우선, ARKit), 추적 상태, 노출
///   gps.csv        GPS (GPSRecorder.csvHeader 참고)
///   imu.csv        t, gx, gy, gz (rad/s, 바이어스 보정), ax, ay, az (g, 중력 포함), qx, qy, qz, qw
///   images/000001.jpg ...   센서 원래 방향(가로) 그대로
final class CaptureEngine: NSObject, ObservableObject, ARSessionDelegate {
    @Published private(set) var recording = false
    @Published private(set) var frameCount = 0
    @Published private(set) var imuCount = 0
    @Published private(set) var bytesWritten: Int64 = 0
    @Published private(set) var tracking = "-"
    @Published private(set) var thumbnail: UIImage?
    @Published private(set) var sessionName: String?
    @Published private(set) var message = ""

    /// 사진 저장 간격(초). 좌우로 훑으며 걸으면 0.15초 권장 (0.3초면 가까운 벽이 사진 사이에 너무 건너뜀)
    var frameInterval: TimeInterval = 0.15
    /// 촬영 시작 1초 뒤 노출·화이트밸런스 고정 (낮 촬영에서 사진마다 밝기가 1/121~1/1675초로 바뀌어 3DGS 가 흐려졌다)
    var lockExposure = true
    @Published private(set) var exposureNote = ""

    private let session = ARSession()
    private let motion = CMMotionManager()
    private let motionQueue = OperationQueue()
    private let writeQueue = DispatchQueue(label: "capture.write", qos: .userInitiated)
    private let ciContext = CIContext()
    private var dir: URL?
    private var framesHandle: FileHandle?
    private var imuHandle: FileHandle?
    private var gpsHandle: FileHandle?
    private let gps = GPSRecorder()
    private var lastSaved: TimeInterval = 0
    private var busy = false          // JPEG 인코딩 중이면 다음 프레임은 건너뛴다 (ARFrame 을 붙잡지 않기 위해)
    private var index = 0
    private var imuLines = 0
    private var bytes: Int64 = 0
    private var startAnchor: [String: Double] = [:]

    static var capturesRoot: URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0].appendingPathComponent("captures")
    }

    override init() {
        super.init()
        session.delegate = self
        session.delegateQueue = DispatchQueue(label: "capture.ar", qos: .userInitiated)
        motionQueue.maxConcurrentOperationCount = 1
    }

    func start() {
        guard !recording else { return }
        guard ARWorldTrackingConfiguration.isSupported else {
            message = "이 기기는 ARKit 월드 트래킹을 지원하지 않음"
            return
        }
        let fmt = DateFormatter()
        fmt.dateFormat = "yyyyMMdd_HHmmss"
        let name = fmt.string(from: Date())
        let dir = Self.capturesRoot.appendingPathComponent(name)
        do {
            try FileManager.default.createDirectory(at: dir.appendingPathComponent("images"), withIntermediateDirectories: true)
            FileManager.default.createFile(atPath: dir.appendingPathComponent("frames.jsonl").path, contents: nil)
            FileManager.default.createFile(atPath: dir.appendingPathComponent("imu.csv").path,
                                           contents: "t,gx,gy,gz,ax,ay,az,qx,qy,qz,qw\n".data(using: .utf8))
            framesHandle = try FileHandle(forWritingTo: dir.appendingPathComponent("frames.jsonl"))
            imuHandle = try FileHandle(forWritingTo: dir.appendingPathComponent("imu.csv"))
            imuHandle?.seekToEndOfFile()
            FileManager.default.createFile(atPath: dir.appendingPathComponent("gps.csv").path,
                                           contents: GPSRecorder.csvHeader.data(using: .utf8))
            gpsHandle = try FileHandle(forWritingTo: dir.appendingPathComponent("gps.csv"))
            gpsHandle?.seekToEndOfFile()
        } catch {
            message = "폴더를 만들 수 없음: \(error.localizedDescription)"
            return
        }
        self.dir = dir
        index = 0
        imuLines = 0
        bytes = 0
        lastSaved = 0
        busy = false
        startAnchor = Self.anchor()
        frameCount = 0
        imuCount = 0
        bytesWritten = 0
        sessionName = name
        message = ""

        let config = ARWorldTrackingConfiguration()
        // 가장 큰 해상도의 영상 형식 (보통 1920x1440)
        if let best = ARWorldTrackingConfiguration.supportedVideoFormats.max(by: {
            $0.imageResolution.width * $0.imageResolution.height < $1.imageResolution.width * $1.imageResolution.height
        }) {
            config.videoFormat = best
        }
        config.isAutoFocusEnabled = false   // 초점이 바뀌면 내부 파라미터가 흔들린다
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
        exposureNote = ""
        if lockExposure {
            DispatchQueue.main.asyncAfter(deadline: .now() + 1.0) { [weak self] in self?.setCameraLock(true) }
        }

        motion.deviceMotionUpdateInterval = 1.0 / 100.0
        motion.startDeviceMotionUpdates(using: .xArbitraryZVertical, to: motionQueue) { [weak self] m, _ in
            guard let self, let m else { return }
            let r = m.rotationRate, a = m.userAcceleration, g = m.gravity, q = m.attitude.quaternion
            let line = String(format: "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
                              m.timestamp, r.x, r.y, r.z, a.x + g.x, a.y + g.y, a.z + g.z, q.x, q.y, q.z, q.w)
            self.writeQueue.async {
                self.imuHandle?.write(line.data(using: .utf8)!)
                self.imuLines += 1
            }
        }
        gps.onLocation = { [weak self] l in
            guard let self else { return }
            let line = GPSRecorder.csvLine(l)
            self.writeQueue.async { self.gpsHandle?.write(line.data(using: .utf8)!) }
        }
        gps.start()
        writeMeta(finished: false)
        recording = true
        UIApplication.shared.isIdleTimerDisabled = true
    }

    func stop() {
        guard recording else { return }
        motion.stopDeviceMotionUpdates()
        gps.stop()
        setCameraLock(false)
        session.pause()
        recording = false
        writeQueue.async { [self] in
            try? framesHandle?.close()
            try? imuHandle?.close()
            try? gpsHandle?.close()
            framesHandle = nil
            imuHandle = nil
            gpsHandle = nil
            DispatchQueue.main.async { self.writeMeta(finished: true) }
        }
    }

    // MARK: - ARSessionDelegate

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let t = frame.timestamp
        let state = Self.describe(frame.camera.trackingState)
        DispatchQueue.main.async { self.tracking = state }
        guard t - lastSaved >= frameInterval, !busy, dir != nil else { return }
        lastSaved = t
        busy = true
        index += 1
        let n = index
        let image = CIImage(cvPixelBuffer: frame.capturedImage)
        let w = CVPixelBufferGetWidth(frame.capturedImage), h = CVPixelBufferGetHeight(frame.capturedImage)
        let K = frame.camera.intrinsics
        let T = frame.camera.transform
        let record: [String: Any] = [
            "t": t,
            "file": String(format: "images/%06d.jpg", n),
            "w": w, "h": h,
            "K": [K.columns.0.x, K.columns.1.x, K.columns.2.x,
                  K.columns.0.y, K.columns.1.y, K.columns.2.y,
                  K.columns.0.z, K.columns.1.z, K.columns.2.z].map(Double.init),
            "T_world_cam": (0..<4).flatMap { r in (0..<4).map { c in Double(T[c][r]) } },
            "tracking": state,
            "exposure": frame.camera.exposureDuration,
        ]
        writeQueue.async { [self] in
            defer { busy = false }
            guard let dir,
                  let jpeg = ciContext.jpegRepresentation(of: image, colorSpace: CGColorSpaceCreateDeviceRGB(),
                                                          options: [kCGImageDestinationLossyCompressionQuality as CIImageRepresentationOption: 0.9])
            else { return }
            do {
                try jpeg.write(to: dir.appendingPathComponent(record["file"] as! String))
                var line = try JSONSerialization.data(withJSONObject: record)
                line.append(0x0A)
                framesHandle?.write(line)
                bytes += Int64(jpeg.count)
            } catch {
                return
            }
            let thumb = ciContext.createCGImage(image.transformed(by: CGAffineTransform(scaleX: 0.15, y: 0.15)),
                                                from: image.extent.applying(CGAffineTransform(scaleX: 0.15, y: 0.15)))
            let imu = imuLines, b = bytes
            DispatchQueue.main.async {
                self.frameCount = n
                self.imuCount = imu
                self.bytesWritten = b
                if let thumb { self.thumbnail = UIImage(cgImage: thumb, scale: 1, orientation: .right) }
            }
        }
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        DispatchQueue.main.async { self.message = "ARKit 오류: \(error.localizedDescription)" }
    }

    // MARK: - 유틸

    private func writeMeta(finished: Bool) {
        guard let dir else { return }
        var meta: [String: Any] = [
            "format": "livox-relay-capture-1",
            "device": UIDevice.current.model,
            "system": "\(UIDevice.current.systemName) \(UIDevice.current.systemVersion)",
            "clock": "모든 t 는 ProcessInfo.systemUptime 기준 초 (ARFrame.timestamp, CMDeviceMotion.timestamp 와 같은 시계)",
            "frame_interval": frameInterval,
            "lock_exposure": lockExposure,
            "start": startAnchor,
        ]
        if finished {
            meta["end"] = Self.anchor()
            meta["frames"] = index
            meta["imu_samples"] = imuLines
        }
        if let data = try? JSONSerialization.data(withJSONObject: meta, options: [.prettyPrinted, .sortedKeys]) {
            try? data.write(to: dir.appendingPathComponent("meta.json"))
        }
    }

    /// ARKit 이 쓰는 카메라의 노출·화이트밸런스를 지금 값으로 고정(또는 자동으로 되돌림). iPadOS 16 이상.
    private func setCameraLock(_ lock: Bool) {
        guard #available(iOS 16.0, *), let dev = ARWorldTrackingConfiguration.configurableCaptureDeviceForPrimaryCamera else {
            if lock { exposureNote = "이 기기는 노출 고정을 지원하지 않음" }
            return
        }
        do {
            try dev.lockForConfiguration()
            if lock {
                if dev.isExposureModeSupported(.locked) { dev.exposureMode = .locked }
                if dev.isWhiteBalanceModeSupported(.locked) { dev.whiteBalanceMode = .locked }
                exposureNote = String(format: "노출 고정: 1/%.0f초, ISO %.0f", 1 / dev.exposureDuration.seconds, dev.iso)
            } else {
                if dev.isExposureModeSupported(.continuousAutoExposure) { dev.exposureMode = .continuousAutoExposure }
                if dev.isWhiteBalanceModeSupported(.continuousAutoWhiteBalance) { dev.whiteBalanceMode = .continuousAutoWhiteBalance }
            }
            dev.unlockForConfiguration()
        } catch {
            exposureNote = "노출 고정 실패: \(error.localizedDescription)"
        }
    }

    /// 벽시계와 uptime 짝. 라이다 rosbag 의 수신 시각과 대략 맞추는 데 쓴다 (정밀 정렬은 IMU 상관으로)
    private static func anchor() -> [String: Double] {
        let u0 = ProcessInfo.processInfo.systemUptime
        let wall = Date().timeIntervalSince1970
        let u1 = ProcessInfo.processInfo.systemUptime
        return ["wall": wall, "uptime": (u0 + u1) / 2]
    }

    private static func describe(_ s: ARCamera.TrackingState) -> String {
        switch s {
        case .normal: return "normal"
        case .notAvailable: return "not_available"
        case .limited(let r):
            switch r {
            case .initializing: return "limited_initializing"
            case .excessiveMotion: return "limited_excessive_motion"
            case .insufficientFeatures: return "limited_insufficient_features"
            case .relocalizing: return "limited_relocalizing"
            @unknown default: return "limited"
            }
        }
    }
}

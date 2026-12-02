import CoreLocation
import Foundation

/// 아이패드 GPS. 맵을 실제 위도/경도와 북쪽에 맞추는 데 쓴다 (워크스테이션 gs/tools/gps_align.py).
/// 정확도는 수 m 라 맵의 세밀한 모양은 라이다(GLIM)가, 맵이 지구 위 어디에 어느 방향으로 놓이는지는 GPS 가 맡는다.
/// 중계(RelayEngine)와 촬영(CaptureEngine)이 각자 하나씩 쓴다.
final class GPSRecorder: NSObject, CLLocationManagerDelegate {
    private let manager = CLLocationManager()
    private var wanted = false
    var onLocation: ((CLLocation) -> Void)?
    var onStatus: ((String) -> Void)?

    override init() {
        super.init()
        manager.delegate = self
        manager.desiredAccuracy = kCLLocationAccuracyBestForNavigation
        manager.distanceFilter = kCLDistanceFilterNone
        manager.activityType = .fitness
    }

    func start() {
        wanted = true
        switch manager.authorizationStatus {
        case .notDetermined:
            manager.requestWhenInUseAuthorization()          // 허용되면 아래 콜백에서 시작
        case .denied, .restricted:
            onStatus?("위치 권한 없음 (설정 > 개인정보 > 위치 서비스)")
        default:
            manager.startUpdatingLocation()
        }
    }

    func stop() {
        wanted = false
        manager.stopUpdatingLocation()
    }

    func locationManagerDidChangeAuthorization(_ m: CLLocationManager) {
        if wanted, m.authorizationStatus == .authorizedWhenInUse || m.authorizationStatus == .authorizedAlways {
            m.startUpdatingLocation()
        }
    }

    func locationManager(_ m: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        for l in locations where l.horizontalAccuracy >= 0 {
            onLocation?(l)
        }
    }

    func locationManager(_ m: CLLocationManager, didFailWithError error: Error) {
        onStatus?("GPS 오류: \(error.localizedDescription)")
    }

    /// CSV 한 줄: wall, uptime(위치 시각을 uptime 시계로), 위도, 경도, 고도(해수면), 고도(타원체), 수평 정확도, 수직 정확도, 진행 방향, 속도
    static let csvHeader = "wall,uptime,lat,lon,alt_msl,alt_ellipsoid,h_acc,v_acc,course,speed\n"

    static func csvLine(_ l: CLLocation) -> String {
        let wall = l.timestamp.timeIntervalSince1970
        let uptime = ProcessInfo.processInfo.systemUptime - Date().timeIntervalSince(l.timestamp)
        return String(format: "%.3f,%.3f,%.9f,%.9f,%.3f,%.3f,%.2f,%.2f,%.2f,%.3f\n",
                      wall, uptime, l.coordinate.latitude, l.coordinate.longitude, l.altitude, l.ellipsoidalAltitude,
                      l.horizontalAccuracy, l.verticalAccuracy, l.course, l.speed)
    }
}

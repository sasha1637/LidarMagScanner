import SwiftUI
import ARKit
import RealityKit
import CoreMotion
import CoreLocation
import PhotosUI
import Combine

class LidarMagRecorder: NSObject, ObservableObject, ARSessionDelegate, CLLocationManagerDelegate {
    let arSession = ARSession()
    private let motionManager = CMMotionManager()
    private let locationManager = CLLocationManager()
    private let motionQueue = OperationQueue()
    
    // Коэффициент перевода метров в дюймы (1 м = 39.37007874 дюйма = 39.37007874 пикселя)
    private let metersToInches = 39.37007874
    
    @Published var isRecording = false
    @Published var showLidarMesh = true
    @Published var pointsCount = 0
    @Published var currentPos = "estX: 0 | estY: 0"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    
    // Стартовые координаты на карте в пикселях/дюймах и поворот маршрута
    @Published var startEstX: Double = 0
    @Published var startEstY: Double = 0
    @Published var mapRotationDeg: Double = 0
    @Published var siteName: String = "csulbp3f2"
    
    // Карта и живой трек для отрисовки
    @Published var floorplanImage: UIImage?
    @Published var pathPoints: [CGPoint] = []
    
    private var logLines: [String] = []
    private var latestPose: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var rawMag: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var headings: (trueH: Double, magH: Double) = (0, 0)
    private let lock = NSLock()
    
    private let dateFormatter: DateFormatter = {
        let df = DateFormatter()
        df.locale = Locale(identifier: "en_US_POSIX")
        df.dateFormat = "dd-MMM-yyyy HH:mm:ss.SSS"
        return df
    }()

    override init() {
        super.init()
        locationManager.delegate = self
        arSession.delegate = self
    }

    func startPreview() {
        let config = ARWorldTrackingConfiguration()
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func start() {
        locationManager.requestWhenInUseAuthorization()
        locationManager.startUpdatingHeading()
        
        let deviceModel = getDeviceIdentifier()
        let header = "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,Pressure(kPa), relative Alt(m),(AstraNavKit v1.0.35) (com.astranav.AstraNavSurvey v1.1.35) (Device: \(deviceModel)) (Site: \(siteName))"
        
        logLines = [header]
        pointsCount = 0
        fileURL = nil
        
        let offsetX = startEstX
        let offsetY = startEstY
        let angleRad = mapRotationDeg * .pi / 180.0
        let cosA = cos(angleRad)
        let sinA = sin(angleRad)
        
        pathPoints = [CGPoint(x: offsetX, y: offsetY)]
        
        // Перезапуск ARKit + LiDAR с нуля в точке старта
        startPreview()
        
        motionQueue.maxConcurrentOperationCount = 1
        
        // Запуск сырого некалиброванного магнитометра (50 Гц)
        if motionManager.isMagnetometerAvailable {
            motionManager.magnetometerUpdateInterval = 0.02
            motionManager.startMagnetometerUpdates(to: motionQueue) { [weak self] data, _ in
                guard let self = self, let m = data?.magneticField else { return }
                self.lock.lock()
                self.rawMag = (m.x, m.y, m.z)
                self.lock.unlock()
            }
        }
        
        // Основной цикл записи строго 50 Гц (0.02 с)
        if motionManager.isDeviceMotionAvailable {
            motionManager.deviceMotionUpdateInterval = 0.02
            motionManager.startDeviceMotionUpdates(using: .xArbitraryCorrectedZVertical, to: motionQueue) { [weak self] motion, _ in
                guard let self = self, self.isRecording, let m = motion else { return }
                
                let ts = self.dateFormatter.string(from: Date())
                
                self.lock.lock()
                let pos = self.latestPose
                let rMag = self.rawMag
                let hdg = self.headings
                self.lock.unlock()
                
                // Смещение в дюймах от старта (в ARKit -Z это движение вперёд, +X — вправо)
                let dx = pos.x * self.metersToInches
                let dy = pos.z * self.metersToInches
                
                // Поворот вектора движения под ориентацию карты
                let rotX = dx * cosA - dy * sinA
                let rotY = dx * sinA + dy * cosA
                
                let estXDouble = offsetX + rotX
                let estYDouble = offsetY + rotY
                let estX = Int(round(estXDouble))
                let estY = Int(round(estYDouble))
                
                // Полное и пользовательское ускорение
                let accX = m.userAcceleration.x + m.gravity.x
                let accY = m.userAcceleration.y + m.gravity.y
                let accZ = m.userAcceleration.z + m.gravity.z
                
                let uAccX = m.userAcceleration.x
                let uAccY = m.userAcceleration.y
                let uAccZ = m.userAcceleration.z
                
                // Гироскоп, углы Эйлера, магнитометр и кватернионы
                let gx = m.rotationRate.x
                let gy = m.rotationRate.y
                let gz = m.rotationRate.z
                
                let roll = m.attitude.roll
                let pitch = m.attitude.pitch
                let yaw = m.attitude.yaw
                
                let cMagX = m.magneticField.field.x
                let cMagY = m.magneticField.field.y
                let cMagZ = m.magneticField.field.z
                
                let q = m.attitude.quaternion
                
                let line = String(format: "%@,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.4f,%.4f,%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%d,%d,0.0000,0.0000,",
                                  ts,
                                  accX, accY, accZ,
                                  uAccX, uAccY, uAccZ,
                                  gx, gy, gz,
                                  roll, pitch, yaw,
                                  hdg.trueH, hdg.magH,
                                  cMagX, cMagY, cMagZ,
                                  rMag.x, rMag.y, rMag.z,
                                  q.x, q.y, q.z, q.w,
                                  estX, estY)
                
                self.logLines.append(line)
                let count = self.logLines.count - 1
                
                // Обновляем интерфейс и рисуем линию 10 раз в секунду
                if count % 5 == 0 {
                    DispatchQueue.main.async {
                        self.pointsCount = count
                        self.currentPos = "estX: \(estX) | estY: \(estY)"
                        self.pathPoints.append(CGPoint(x: estXDouble, y: estYDouble))
                    }
                }
            }
        }
        isRecording = true
    }

    func stop() {
        isRecording = false
        motionManager.stopDeviceMotionUpdates()
        motionManager.stopMagnetometerUpdates()
        locationManager.stopUpdatingHeading()
        trackingStatus = "Запись остановлена"
        saveToFile()
    }

    func locationManager(_ manager: CLLocationManager, didUpdateHeading newHeading: CLHeading) {
        lock.lock()
        headings = (newHeading.trueHeading >= 0 ? newHeading.trueHeading : newHeading.magneticHeading,
                    newHeading.magneticHeading)
        lock.unlock()
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        let x = Double(frame.camera.transform.columns.3.x)
        let y = Double(frame.camera.transform.columns.3.y)
        let z = Double(frame.camera.transform.columns.3.z)
        
        lock.lock()
        latestPose = (x, y, z)
        lock.unlock()
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        DispatchQueue.main.async {
            switch camera.trackingState {
            case .normal:
                self.trackingStatus = "Трекинг ОТЛИЧНЫЙ (LiDAR + IMU)"
                self.isTrackingGood = true
            case .limited(let reason):
                self.isTrackingGood = false
                switch reason {
                case .initializing: self.trackingStatus = "Инициализация... плавно поводите телефоном"
                case .insufficientFeatures: self.trackingStatus = "ВНИМАНИЕ: мало текстуры/углов!"
                case .excessiveMotion: self.trackingStatus = "ВНИМАНИЕ: слишком резкое движение!"
                default: self.trackingStatus = "Трекинг ограничен"
                }
            case .notAvailable:
                self.trackingStatus = "Трекинг недоступен"
                self.isTrackingGood = false
            }
        }
    }

    private func getDeviceIdentifier() -> String {
        var systemInfo = utsname()
        uname(&systemInfo)
        let machineMirror = Mirror(reflecting: systemInfo.machine)
        return machineMirror.children.reduce("") { identifier, element in
            guard let value = element.value as? Int8, value != 0 else { return identifier }
            return identifier + String(UnicodeScalar(UInt8(value)))
        }
    }

    private func saveToFile() {
        let csvString = logLines.joined(separator: "\n")
        let fileName = "AstraSurvey_LiDAR_\(Int(Date().timeIntervalSince1970)).csv"

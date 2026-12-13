import SQLite3
import QuickLook
import SwiftUI
import ARKit
import CoreMotion
import CoreLocation
import PhotosUI
import Combine
import Accelerate

class LidarMagRecorder: NSObject, ObservableObject, ARSessionDelegate, CLLocationManagerDelegate {
    let arSession = ARSession()
    private let motionManager = CMMotionManager()
    private let locationManager = CLLocationManager()
    private let motionQueue = OperationQueue()
    
    // Коэффициент перевода метров в дюймы (1 м = 39.37007874 дюйма = 39.37007874 пикселя)
    private let metersToInches = 39.37007874
    
    @Published var isRecording = false
    @Published private(set) var paused = false
    @Published private(set) var position: CGPoint?
    @Published private(set) var aligned = false
    private var survey = Survey()
    private var breaks = Set<Int>()
    private var gap = true

    func togglePause() {
        guard isRecording && buildMap else { return }
        gap = true
        if paused {
            guard let config = arSession.configuration else { return }
            isTrackingGood = false
            arSession.run(config)
        } else {
            arSession.pause()
        }
        paused.toggle()
    }
    @Published var pointsCount = 0
    @Published var currentPos = "estX: 0 | estY: 0"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    // Все файлы последней записи (CSV + карта + сетка) для экспорта
    @Published var exportURLs: [URL] = []

    // Режим построения карты препятствий из сетки LiDAR
    @Published var buildMap = true
    @Published var lowerCM = 50
    @Published var upperCM = 180
    private var scanSlice = Slice(low:0.50,high:1.80)
    private static let peopleMode: ARConfiguration.FrameSemantics = {
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.personSegmentationWithDepth) {
            return .personSegmentationWithDepth
        }
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.personSegmentation) {
            return .personSegmentation
        }
        return []
    }()
    var supportsPeopleFilter: Bool { !Self.peopleMode.isEmpty }

    private func restoreLayer() {
        let d = UserDefaults.standard
        let lo = d.integer(forKey:siteName + ".lowCM")
        let hi = d.integer(forKey:siteName + ".highCM")
        let valid = lo >= 0 && hi <= 350 && hi-lo >= 5
        lowerCM = valid ? lo : 50
        upperCM = valid ? hi : 180
    }
    @Published var showRoute = false
    private var lastPlanPoint = 0.0

    func clearPreview() { livePlan = nil }
    func selectMode(plan: Bool, automatic: Bool = false) {
        guard !isRecording && !savingMap else { return }
        generation += 1
        buildMap = plan
        appendMode = automatic && hasSiteMap
        showRoute = !plan && appendMode
        livePlan = nil
        pathPoints = []
        position = nil
        cameraAngle = nil
        mapStatus = ""
        currentPos = "estX: 0 | estY: 0"
        pointsCount = 0
        planesCount = 0
        startPreview()
    }
    @Published var mapStatus = ""
    // Режим «дорисовать существующую карту» (ARWorldMap сайта)
    @Published var appendMode = false
    @Published var planesCount = 0
    private var frameCounter = 0
    @Published private(set) var hasSiteMap = false
    @Published private(set) var savingMap = false

    private func refreshSiteMap() {
        hasSiteMap = ["worldmap","plan.png"].allSatisfy {
            FileManager.default.fileExists(atPath: siteFile($0).path)
        }
    }
    struct PlanPreview {
        let image: UIImage
        let origin: CGPoint
        let estimatedFloor: Bool
    }
    @Published private(set) var livePlan: PlanPreview?
    @Published private(set) var cameraAngle: Double?
    private let planQueue = DispatchQueue(label: "scanner.plan", qos: .userInitiated)
    private var rendering = false
    private var generation = 0
    private var nextDepth = 0.0
    private let depthSlot = DispatchSemaphore(value:1)
    private var nextPreview = 0.0
    private var cameraHeights: [Double] = []
    
    // Стартовые координаты на карте в пикселях/дюймах и поворот маршрута
    @Published var startEstX: Double = 0
    @Published var startEstY: Double = 0
    @Published var mapRotationDeg: Double = 0
    @Published var siteName: String = "my" {
        didSet {
            if oldValue != siteName {
                livePlan = nil
                showRoute = false
                let reset = appendMode
                appendMode = false
                if reset { startPreview() }
                refreshSiteMap()
                restoreLayer()
            }
        }
    }
    
    // Карта и живой трек для отрисовки
    @Published var floorplanImage: UIImage?
    @Published var pathPoints: [CGPoint] = []
    
    private var activeRoute: Int?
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
        restoreLayer()
        refreshSiteMap()
        locationManager.delegate = self
        arSession.delegate = self
    }

    func startPreview() {
        let config = ARWorldTrackingConfiguration()
        // Сетка LiDAR строится только в режиме карты (без неё меньше нагрев и расход батареи)
        if buildMap {
            if ARWorldTrackingConfiguration.supportsSceneReconstruction(.meshWithClassification) {
                config.sceneReconstruction = .meshWithClassification
            } else if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
                config.sceneReconstruction = .mesh
            }
            config.planeDetection = [.horizontal, .vertical]
            // ARKit исключает распознанных людей из реконструируемой сетки.
            config.frameSemantics.formUnion(Self.peopleMode)
            let combined = Self.peopleMode.union(.sceneDepth)
            if ARWorldTrackingConfiguration.supportsFrameSemantics(combined) {
                config.frameSemantics = combined
            }
        }
        // Дорисовка: ARKit узнаёт место по сохранённой карте и продолжает в той же системе координат
        if appendMode {
                isTrackingGood = false
                guard let data = try? Data(contentsOf: siteFile("worldmap")),
                      let map = try? NSKeyedUnarchiver.unarchivedObject(ofClass: ARWorldMap.self, from: data) else {
                    showRoute = false
                    appendMode = false
                    mapStatus = "Не удалось загрузить карту ARKit"
                    return
                }
                config.initialWorldMap = map
                let d = UserDefaults.standard
                startEstX = d.double(forKey: siteName + ".sx")
                startEstY = d.double(forKey: siteName + ".sy")
                mapRotationDeg = d.double(forKey: siteName + ".rot")
                if !buildMap {
                    guard let image = UIImage(contentsOfFile: siteFile("plan.png").path) else {
                        mapStatus = "Не удалось открыть PNG"
                        showRoute = false
                        appendMode = false
                        return
                    }
                    let origin = CGPoint(x: d.double(forKey: siteName + ".ox"),
                                         y: d.double(forKey: siteName + ".oy"))
                    livePlan = PlanPreview(image: image, origin: origin, estimatedFloor: false)
                }
        }
        trackingStatus = appendMode ? "Наведите камеру на знакомое место" : "Инициализация камеры"
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func siteFile(_ ext: String) -> URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("site_\(siteName).\(ext)")
    }

    func start() {
        if !buildMap {
            locationManager.requestWhenInUseAuthorization()
            locationManager.startUpdatingHeading()
        }
        
        let deviceModel = getDeviceIdentifier()
        let header = "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,Pressure(kPa), relative Alt(m),(Device: \(deviceModel)) (Site: \(siteName))"
        
        logLines = [header]
        pointsCount = 0
        fileURL = nil
        exportURLs = []
        mapStatus = ""
        generation += 1
        if buildMap {
            scanSlice = Slice(low:Float(lowerCM)/100,high:Float(upperCM)/100)
            let defaults = UserDefaults.standard
            defaults.set(lowerCM,forKey:siteName + ".lowCM")
            defaults.set(upperCM,forKey:siteName + ".highCM")
        }
        survey = Survey()
        position = nil
        aligned = false
        paused = false
        gap = true
        breaks.removeAll()
        nextDepth = 0
        nextPreview = 0
        if buildMap { livePlan = nil }
        lastPlanPoint = 0
        cameraAngle = nil
        lock.lock()
        cameraHeights = []
        lock.unlock()
        
        let offsetX = startEstX
        let offsetY = startEstY
        let angleRad = mapRotationDeg * .pi / 180.0
        let cosA = cos(angleRad)
        let sinA = sin(angleRad)
        
        pathPoints = appendMode || buildMap ? [] : [CGPoint(x: offsetX, y: offsetY)]
        
        // Перезапуск ARKit + LiDAR с нуля в точке старта (в режиме дорисовки сессия уже привязана к карте)
        if !appendMode { startPreview() }
        if buildMap {
            isRecording = true
            return
        }
        let sessionToken = generation
        lock.lock()
        activeRoute = sessionToken
        lock.unlock()
        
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
                
                self.lock.lock()
                guard self.activeRoute == sessionToken else { self.lock.unlock(); return }
                self.logLines.append(line)
                let count = self.logLines.count - 1

                self.lock.unlock()

                // Обновляем интерфейс и рисуем линию 10 раз в секунду
                if count % 5 == 0 {
                    DispatchQueue.main.async {
                        guard self.generation == sessionToken else { return }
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
        generation += 1
        isRecording = false
        paused = false
        motionManager.stopDeviceMotionUpdates()
        motionManager.stopMagnetometerUpdates()
        locationManager.stopUpdatingHeading()
        trackingStatus = "Запись остановлена"
        if buildMap {
            lastBaseName = uniqueBase()
            buildObstacleMap()
        } else {
            lock.lock()
            activeRoute = nil
            pointsCount = max(0,logLines.count-1)
            lock.unlock()
            saveToFile()
        }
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
        frameCounter += 1
        // ARSession вызывает делегат на главной очереди. В обработку не передаём ARFrame.
        if isRecording && !paused && frame.timestamp - lastPlanPoint >= 0.049 {
            if frame.timestamp - lastPlanPoint > 0.35 { gap = true }
            lastPlanPoint = frame.timestamp
            let angle = mapRotationDeg * .pi/180
            guard case .normal = frame.camera.trackingState else { gap = true; return }
            if buildMap {
                let px = startEstX + (x*cos(angle)-z*sin(angle))*metersToInches
                let py = startEstY + (x*sin(angle)+z*cos(angle))*metersToInches
                let point = CGPoint(x:px,y:py)
                position = point
                if let last = pathPoints.last, hypot(last.x-point.x,last.y-point.y) > 12 { gap = true }
                if gap { breaks.insert(pathPoints.count); gap = false }
                pathPoints.append(point)
                cameraHeights.append(y)
                currentPos = "X \(Int(px.rounded()))  Y \(Int(py.rounded()))"
            }
            if !buildMap { position = pathPoints.last }
            let forward = frame.camera.transform.columns.2
            let dx = -Double(forward.x), dy = -Double(forward.z)
            if hypot(dx,dy) > 0.15 {
                let heading = atan2(dy,dx) + angle
                let previous = cameraAngle ?? heading
                cameraAngle = previous + (heading-previous).remainder(dividingBy: 2 * .pi)
            } else { cameraAngle = nil }
            if buildMap && frame.timestamp >= nextDepth, let depth = frame.sceneDepth,
               depthSlot.wait(timeout:.now()) == .success {
                nextDepth = frame.timestamp + 0.21
                let pose = frame.camera.transform, intrinsics = frame.camera.intrinsics
                let size = frame.camera.imageResolution, time = frame.timestamp
                let map = depth.depthMap, mask = frame.segmentationBuffer
                let current = survey, slot = depthSlot
                planQueue.async {
                    defer { slot.signal() }
                    current.observe(map,mask:mask,intrinsics:intrinsics,size:size,pose:pose,time:time)
                }
            }
            if buildMap && !rendering && frame.timestamp >= nextPreview {
                nextPreview = frame.timestamp + 0.65
                buildObstacleMap(preview: true)
            }
        }
        if buildMap && frameCounter % 30 == 0 {
            let n = frame.anchors.reduce(0) { $0 + ($1 is ARPlaneAnchor ? 1 : 0) }
            DispatchQueue.main.async { self.planesCount = n }
        }
    }

    func session(_ session: ARSession, cameraDidChangeTrackingState camera: ARCamera) {
        DispatchQueue.main.async {
            switch camera.trackingState {
            case .normal:
                self.trackingStatus = self.appendMode ? "Место найдено — можно записывать" : "Трекинг ОТЛИЧНЫЙ (LiDAR + IMU)"
                self.isTrackingGood = true
            case .limited(let reason):
                self.isTrackingGood = false
                switch reason {
                case .initializing: self.trackingStatus = "Инициализация... плавно поводите телефоном"
                case .relocalizing: self.trackingStatus = "Ищу место по карте... встаньте у старта и поводите телефоном"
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

    func navigationHeader() -> String {
        let metadata = "(Device: \(getDeviceIdentifier())) (Site: \(siteName))"
        return "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,Pressure(kPa), relative Alt(m),\"" + metadata.replacingOccurrences(of:"\"",with:"\"\"") + "\""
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

    private var lastBaseName = "ALB"

    private func docsDir() -> URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
    }

    private func uniqueBase() -> String {
        let site = siteName.replacingOccurrences(of: "/", with: "-")
        return "ALB_\(site)_\(Int(Date().timeIntervalSince1970))_\(UUID().uuidString.prefix(6))"
    }

    private func saveToFile() {
        let csvString = logLines.joined(separator: "\n")
        let baseName = uniqueBase()
        lastBaseName = baseName
        let url = docsDir().appendingPathComponent(baseName + ".csv")
        do {
            try csvString.write(to: url, atomically: true, encoding: .utf8)
            let site = siteName
            DispatchQueue.global(qos:.utility).async {
                do {
                    _ = try MagneticIndex.load(folder:url.deletingLastPathComponent(),site:site,only:url)
                } catch {
                    DispatchQueue.main.async { self.mapStatus = "CSV сохранён. Повтор импорта при запуске навигации" }
                }
            }
            DispatchQueue.main.async {
                self.fileURL = url
                self.exportURLs.insert(url, at: 0)
            }
        } catch {
            mapStatus = "Не удалось сохранить CSV"
            print("Ошибка сохранения: \(error.localizedDescription)")
        }
    }

    // MARK: - Чистая карта (PNG) из сетки и плоскостей LiDAR
    // Белое — проход, светло-серое — неизвестно, графит — стены. 1 px = 1 дюйм, координаты как у estX/estY.

    private static func faceIndices(_ fs: ARGeometryElement, _ f: Int) -> (Int, Int, Int) {
        let base = fs.buffer.contents()
        let n = fs.indexCountPerPrimitive
        func idx(_ j: Int) -> Int {
            let off = (f * n + j) * fs.bytesPerIndex
            if fs.bytesPerIndex == 2 { return Int(base.advanced(by: off).assumingMemoryBound(to: UInt16.self).pointee) }
            return Int(base.advanced(by: off).assumingMemoryBound(to: UInt32.self).pointee)
        }
        return (idx(0), idx(1), idx(2))
    }

    private static func faceClass(_ src: ARGeometrySource, _ f: Int) -> Int {
        Int(src.buffer.contents().advanced(by: src.offset + src.stride * f).assumingMemoryBound(to: UInt8.self).pointee)
    }

    private static func median<T: Comparable>(_ a: [T]) -> T { let s = a.sorted(); return s[s.count / 2] }

    // 8-битный холст (0 = чёрный); ось Y вниз, как на карте
    private static func grayContext(_ w: Int, _ h: Int) -> CGContext {
        let c = CGContext(data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 0,
                          space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue)!
        c.setShouldAntialias(false)
        c.translateBy(x: 0, y: CGFloat(h))
        c.scaleBy(x: 1, y: -1)
        return c
    }

    private static func buffer(_ c: CGContext) -> vImage_Buffer {
        vImage_Buffer(data: c.data, height: vImagePixelCount(c.height), width: vImagePixelCount(c.width), rowBytes: c.bytesPerRow)
    }

    // Морфология: max = расширить белое, min = сузить белое
    private static func morph(_ c: CGContext, max: Bool, _ k: Int) {
        var src = buffer(c)
        guard var tmp = try? vImage_Buffer(width: c.width, height: c.height, bitsPerPixel: 8) else { return }
        let kk = vImagePixelCount(k)
        if max { vImageMax_Planar8(&src, &tmp, nil, 0, 0, kk, kk, vImage_Flags(kvImageEdgeExtend)) }
        else { vImageMin_Planar8(&src, &tmp, nil, 0, 0, kk, kk, vImage_Flags(kvImageEdgeExtend)) }
        vImageCopyBuffer(&tmp, &src, 1, vImage_Flags(kvImageNoFlags))
        tmp.free()
    }
    private static func close(_ c: CGContext, _ k: Int) { morph(c, max: true, k); morph(c, max: false, k) }
    private static func open(_ c: CGContext, _ k: Int) { morph(c, max: false, k); morph(c, max: true, k) }

    // Все координаты уже в пикселях плана. Поворачиваем только при подборе примитивов.
    private struct Segment {
        let a, b: CGPoint
        var angle: CGFloat { atan2(b.y - a.y, b.x - a.x) }
        var length: CGFloat { hypot(b.x - a.x, b.y - a.y) }
    }

    private static func rotate(_ p: CGPoint, _ angle: CGFloat) -> CGPoint {
        p.applying(CGAffineTransform(rotationAngle: angle))
    }

    private struct Directions {
        var bins = [CGFloat](repeating: 0, count: 90)
        var walls = [Segment]()
        mutating func add(_ s: Segment, wall: Bool) {
            guard s.length >= 1 else { return }
            bins[(Int((s.angle * 180 / .pi).rounded()) + 180) % 90] += s.length
            if wall { walls.append(s) }
        }
        var axis: CGFloat {
            var best: CGFloat = 0, peak = 0
            for i in bins.indices {
                var score: CGFloat = 0
                for j in -4...4 { score += bins[(i+j+90)%90] * CGFloat(5-abs(j)) }
                if score > best { best = score; peak = i }
            }
            return CGFloat(peak) * .pi / 180
        }

        func drawWalls(_ ctx: CGContext, axis: CGFloat, scale: Double) {
            struct Run {
                var lo, hi, offset, weight: CGFloat
            }
            ctx.setLineWidth(7)
            ctx.setLineCap(.square)
            for angle in [axis, axis + .pi/2] {
                var runs = [Run]()
                for s in walls where abs(sin(s.angle-angle)) <= sin(CGFloat.pi/18) {
                    let a = rotate(s.a, -angle), b = rotate(s.b, -angle)
                    runs.append(Run(lo: min(a.x,b.x), hi: max(a.x,b.x),
                                    offset: (a.y+b.y)/2, weight: s.length))
                }
                runs.sort { $0.offset < $1.offset }
                func draw(_ r: Run) {
                    guard r.hi-r.lo >= 0.4 * CGFloat(scale) else { return }
                    ctx.move(to: rotate(CGPoint(x: r.lo, y: r.offset), angle))
                    ctx.addLine(to: rotate(CGPoint(x: r.hi, y: r.offset), angle))
                    ctx.strokePath()
                }
                var i = 0
                while i < runs.count {
                    var end = i+1
                    while end < runs.count && runs[end].offset-runs[i].offset <= 4 { end += 1 }
                    let group = runs[i..<end].sorted { $0.lo < $1.lo }
                    var r = group[0]
                    for next in group.dropFirst() {
                        if next.lo-r.hi < CGFloat(scale)*0.30 {
                            r.hi = max(r.hi, next.hi)
                            r.weight += next.weight
                            r.offset += (next.offset-r.offset)*next.weight/r.weight
                        } else { draw(r); r = next }
                    }
                    draw(r)
                    i = end
                }
            }
        }
    }

    // Четырёхсвязные компоненты. Для очистки достаточно хранить только маленькие островки.
    private static func regions(_ ctx: CGContext, value: UInt8, removeBelow: Double? = nil,
                                visit: (([Int]) -> Void)? = nil) {
        let w = ctx.width, h = ctx.height, stride = ctx.bytesPerRow
        let data = ctx.data!.assumingMemoryBound(to: UInt8.self)
        let mark: UInt8 = value == 0 ? 1 : 254
        var stack = [Int](), cells = [Int]()
        func push(_ i: Int) {
            if data[i] == value { data[i] = mark; stack.append(i) }
        }
        for y in 0..<h {
            for x in 0..<w where data[y*stride+x] == value {
                cells.removeAll(keepingCapacity: true)
                var border = false
                push(y*stride+x)
                while let i = stack.popLast() {
                    if removeBelow == nil || Double(cells.count) < removeBelow! { cells.append(i) }
                    let col = i % stride
                    if col > 0 { push(i-1) } else { border = true }
                    if col+1 < w { push(i+1) } else { border = true }
                    if i >= stride { push(i-stride) } else { border = true }
                    if i < (h-1)*stride { push(i+stride) } else { border = true }
                }
                if let limit = removeBelow {
                    if Double(cells.count) < limit && (value != 0 || !border) {
                        for i in cells { data[i] = 255-value }
                    }
                } else { visit?(cells) }
            }
        }
        for y in 0..<h {
            for i in y*stride..<(y*stride+w) where data[i] == mark { data[i] = value }
        }
    }

    private static func hull(_ points: [CGPoint]) -> [CGPoint] {
        let sorted = points.sorted { $0.x == $1.x ? $0.y < $1.y : $0.x < $1.x }
        func half(_ list: [CGPoint]) -> [CGPoint] {
            var chain = [CGPoint]()
            for p in list {
                while chain.count >= 2 {
                    let a = chain[chain.count-2], b = chain[chain.count-1]
                    if (b.x-a.x)*(p.y-a.y) > (b.y-a.y)*(p.x-a.x) { break }
                    chain.removeLast()
                }
                chain.append(p)
            }
            return Array(chain.dropLast())
        }
        return half(sorted) + half(Array(sorted.reversed()))
    }

    // Минимальный прямоугольник имеет сторону, параллельную ребру выпуклой оболочки.
    private static func box(_ points: [CGPoint], axis: CGFloat) -> (CGRect, CGFloat) {
        let polygon = hull(points)
        func bounds(_ angle: CGFloat) -> CGRect {
            let transform = CGAffineTransform(rotationAngle: -angle)
            var rect = CGRect.null
            for p in polygon { rect = rect.union(CGRect(origin: p.applying(transform), size: .zero)) }
            return rect
        }
        var angle = axis, rect = bounds(axis)
        for i in polygon.indices {
            let a = Segment(a: polygon[i], b: polygon[(i+1)%polygon.count]).angle
            let r = bounds(a)
            if r.width*r.height < rect.width*rect.height { rect = r; angle = a }
        }
        if abs((angle-axis).remainder(dividingBy: .pi/2)) < .pi/15 { return (bounds(axis), axis) }
        return (rect, angle)
    }

    // Douglas–Peucker для замкнутой границы, допуск 2 дюйма.
    private static func simplify(_ loop: [CGPoint]) -> [CGPoint] {
        var keep = Set([0, loop.count-1])
        var pending = [(0, loop.count-1)]
        while let (l,r) = pending.popLast() {
            let a = loop[l], b = loop[r], dx = b.x-a.x, dy = b.y-a.y
            let length2 = max(1, dx*dx+dy*dy)
            var far = l, error: CGFloat = 2
            for i in (l+1)..<r {
                let x = loop[i].x-a.x, y = loop[i].y-a.y
                let t = min(1, max(0, (x*dx+y*dy)/length2))
                let distance = hypot(x-t*dx,y-t*dy)
                if distance > error { error = distance; far = i }
            }
            if far != l {
                keep.insert(far)
                pending.append((l,far)); pending.append((far,r))
            }
        }
        return keep.sorted().map { loop[$0] }
    }

    private static func furniture(_ mask: CGContext, into output: CGContext, axis: CGFloat, scale: Double) {
        let stride = mask.bytesPerRow, width = mask.width, height = mask.height
        let data = mask.data!.assumingMemoryBound(to: UInt8.self)
        regions(mask, value: 255) { cells in
            guard Double(cells.count) >= 0.1*scale*scale else { return }
            // Для оболочки достаточно крайних точек каждой строки.
            var rows = [Int: (Int,Int)]()
            for i in cells {
                let y = i/stride, x = i%stride
                let span = rows[y] ?? (x,x)
                rows[y] = (min(span.0,x),max(span.1,x))
            }
            var points = [CGPoint]()
            for (y,span) in rows {
                for x in [span.0,span.1+1] {
                    points.append(CGPoint(x:x,y:y)); points.append(CGPoint(x:x,y:y+1))
                }
            }
            let (rect,angle) = box(points, axis: axis)
            if CGFloat(cells.count) >= 0.55*rect.width*rect.height {
                output.saveGState()
                output.rotate(by: angle)
                output.fill(rect)
                output.restoreGState()
                return
            }
            // Направленные рёбра пикселей, включая границы внутренних отверстий.
            let pitch = width+1
            var edges = [Int:[Int]]()
            for i in cells {
                let x = i%stride, y = i/stride, a = y*pitch+x
                let b = a+1, c = b+pitch, d = a+pitch
                if y == 0 || data[i-stride] == 0 { edges[a,default:[]].append(b) }
                if x+1 == width || data[i+1] == 0 { edges[b,default:[]].append(c) }
                if y+1 == height || data[i+stride] == 0 { edges[c,default:[]].append(d) }
                if x == 0 || data[i-1] == 0 { edges[d,default:[]].append(a) }
            }
            output.beginPath()
            for start in edges.keys.sorted() {
                while edges[start]?.isEmpty == false {
                    var loop = [CGPoint](), v = start
                    repeat {
                        loop.append(CGPoint(x:v%pitch,y:v/pitch))
                        guard let next = edges[v]?.popLast() else { break }
                        v = next
                    } while v != start
                    loop.append(loop[0])
                    let contour = simplify(loop)
                    if contour.count >= 4 {
                        output.addLines(between: contour)
                        output.closePath()
                    }
                }
            }
            output.drawPath(using: .eoFill)
        }
    }

    // Состояние одного обхода. Доступ только с последовательной planQueue.
    private final class Survey {
        struct Evidence {
            var first: TimeInterval
            var last: TimeInterval
            var hits = 1
            var stable: Bool { hits >= 3 && last-first >= 0.65 }
            mutating func see(_ time: TimeInterval) {
                guard !stable, time-last >= 0.18 else { return }
                if time-last > 1.2 { first = time; hits = 0 }
                hits += 1
                last = time
            }
        }

        // Один голос на пространственную ячейку с каждого нового кадра глубины.
        var observations = [SIMD3<Int32>:Evidence]()
        var depthFrames = 0
        func observe(_ buffer: CVPixelBuffer, mask: CVPixelBuffer?, intrinsics: simd_float3x3,
                     size: CGSize, pose: simd_float4x4, time: TimeInterval) {
            guard CVPixelBufferGetPixelFormatType(buffer) == kCVPixelFormatType_DepthFloat32,
                  CVPixelBufferLockBaseAddress(buffer,.readOnly) == kCVReturnSuccess else { return }
            defer { CVPixelBufferUnlockBaseAddress(buffer,.readOnly) }
            guard let data = CVPixelBufferGetBaseAddress(buffer) else { return }
            let w = CVPixelBufferGetWidth(buffer), h = CVPixelBufferGetHeight(buffer)
            let pitch = CVPixelBufferGetBytesPerRow(buffer)
            let sx = Float(size.width)/Float(w), sy = Float(size.height)/Float(h)
            let fx = intrinsics.columns.0.x, fy = intrinsics.columns.1.y
            let cx = intrinsics.columns.2.x, cy = intrinsics.columns.2.y
            var people: UnsafeMutablePointer<UInt8>?
            var mw = 0, mh = 0, mp = 0
            if let mask = mask {
                guard CVPixelBufferGetPixelFormatType(mask) == kCVPixelFormatType_OneComponent8,
                      CVPixelBufferLockBaseAddress(mask,.readOnly) == kCVReturnSuccess else { return }
                people = CVPixelBufferGetBaseAddress(mask)?.assumingMemoryBound(to:UInt8.self)
                mw = CVPixelBufferGetWidth(mask)
                mh = CVPixelBufferGetHeight(mask)
                mp = CVPixelBufferGetBytesPerRow(mask)
            }
            defer { if let mask = mask { CVPixelBufferUnlockBaseAddress(mask,.readOnly) } }
            var seen = Set<SIMD3<Int32>>()
            for y in stride(from:0,to:h,by:3) {
                let row = data.advanced(by:y*pitch).assumingMemoryBound(to:Float.self)
                for x in stride(from:0,to:w,by:3) {
                    let z = row[x]
                    guard z > 0.25 && z < 5.5 else { continue }
                    if let people = people, people[(y*mh/h)*mp+x*mw/w] > 64 { continue }
                    let px = (Float(x)*sx-cx)*z/fx
                    let py = (cy-Float(y)*sy)*z/fy
                    let p = pose * SIMD4<Float>(px,py,-z,1)
                    let v = SIMD3<Int32>(Int32(floorf(p.x*8)),Int32(floorf(p.y*8)),Int32(floorf(p.z*8)))
                    seen.insert(v)
                }
            }
            if !seen.isEmpty { depthFrames += 1 }
            for v in seen {
                if observations[v] == nil { observations[v] = Evidence(first:time,last:time) }
                else { observations[v]?.see(time) }
            }
            if depthFrames % 32 == 0 {
                observations = observations.filter { $0.value.stable || time-$0.value.last < 2 }
            }
        }

        func filterFurniture(_ obs: CGContext, floorY: Float, slice: Slice, ox: Double, oy: Double,
                             project: (Float,Float) -> CGPoint) {
            guard depthFrames > 0 else { return }
            let w = obs.width, h = obs.height
            var supported = [UInt8](repeating:0,count:w*h)
            for (v,e) in observations where e.stable {
                let bottom = Float(v.y)/8-floorY
                guard slice.intersects(bottom,bottom+0.125) else { continue }
                let p = project((Float(v.x)+0.5)/8,(Float(v.z)+0.5)/8)
                let x = Int((p.x-CGFloat(ox)).rounded()), y = Int((p.y-CGFloat(oy)).rounded())
                guard x >= -6 && y >= -6 && x < w+6 && y < h+6 else { continue }
                for j in max(0,y-6)...min(h-1,y+6) {
                    for i in max(0,x-6)...min(w-1,x+6) { supported[j*w+i] = 1 }
                }
            }
            let data = obs.data!.assumingMemoryBound(to:UInt8.self)
            for y in 0..<h {
                let row = data + y*obs.bytesPerRow
                for x in 0..<w where supported[y*w+x] == 0 { row[x] = 0 }
            }
        }

        var floor: Float?
        var axis: CGFloat?
        var candidate: CGFloat?
        var matches = 0
        var canvas: CGContext?
        var votes: CGContext?
        var bounds = CGRect.null
        var base: PlanPreview?

        func align(_ directions: Directions) -> CGFloat {
            if let axis = axis { return axis }
            let a = directions.axis
            let total = directions.bins.reduce(0,+)
            var support: CGFloat = 0
            for i in directions.bins.indices {
                let delta = (CGFloat(i) * .pi/180 - a).remainder(dividingBy: .pi/2)
                if abs(delta) <= .pi/18 { support += directions.bins[i] }
            }
            guard total >= 120, support > total*0.55 else { return candidate ?? a }
            if let previous = candidate {
                let delta = (a-previous).remainder(dividingBy: .pi/2)
                if abs(delta) < .pi/60 {
                    matches += 1
                    candidate = previous + delta/CGFloat(matches)
                } else { candidate = a; matches = 1 }
            } else { candidate = a; matches = 1 }
            if matches >= 3 { axis = candidate }
            return candidate ?? a
        }

        static func copy(_ image: CGImage, into ctx: CGContext, at point: CGPoint) {
            ctx.saveGState()
            ctx.interpolationQuality = .none
            ctx.translateBy(x: point.x,y: point.y+CGFloat(image.height))
            ctx.scaleBy(x:1,y:-1)
            ctx.draw(image,in:CGRect(x:0,y:0,width:image.width,height:image.height))
            ctx.restoreGState()
        }

        func expand(to area: CGRect) {
            guard !bounds.contains(area) else { return }
            let next = bounds.union(area.insetBy(dx:-96,dy:-96)).integral
            guard next.width <= 8000, next.height <= 8000 else { return }
            func grow(_ old: CGContext?, fill: CGFloat) -> CGContext {
                let result = LidarMagRecorder.grayContext(Int(next.width),Int(next.height))
                result.setFillColor(gray:fill,alpha:1)
                result.fill(CGRect(origin:.zero,size:next.size))
                if let image = old?.makeImage() {
                    Survey.copy(image,into:result,at:CGPoint(x:bounds.minX-next.minX,y:bounds.minY-next.minY))
                }
                return result
            }
            canvas = grow(canvas,fill:222.0/255)
            votes = grow(votes,fill:0)
            bounds = next
        }

        // Неизвестный пиксель не стирает наблюдения. Для замены принятой
        // категории требуем последовательные совпадения новой категории.
        static func accept(_ old: UInt8, _ new: UInt8, _ vote: inout UInt8) -> UInt8 {
            if new == 222 { vote = 0; return old }
            let furniture = new >= 80 && new < 200
            if old == new || (old == 222 && !furniture) { vote = 0; return new }
            let code: UInt8 = new == 255 ? 16 : (new < 80 ? 32 : 48)
            vote = vote / 16 == code / 16 ? vote + 1 : code + 1
            if vote >= code + 3 { vote = 0; return new }
            return old
        }

        func merge(_ patch: CGContext, origin: CGPoint, estimated: Bool) -> PlanPreview? {
            let rect = CGRect(origin:origin,size:CGSize(width:patch.width,height:patch.height))
            let area = rect.insetBy(dx:48,dy:48)
            if canvas == nil, let base = base, let image = base.image.cgImage {
                bounds = CGRect(origin:base.origin,size:base.image.size)
                canvas = LidarMagRecorder.grayContext(image.width,image.height)
                votes = LidarMagRecorder.grayContext(image.width,image.height)
                if let canvas = canvas { Survey.copy(image,into:canvas,at:.zero) }
                votes?.clear(CGRect(origin:.zero,size:bounds.size))
            }
            if base == nil { expand(to:area) }
            guard let canvas = canvas, let votes = votes else { return nil }
            let dx = Int((origin.x-bounds.minX).rounded()), dy = Int((origin.y-bounds.minY).rounded())
            let left = max(48,-dx), right = min(patch.width-48,canvas.width-dx)
            let top = max(48,-dy), bottom = min(patch.height-48,canvas.height-dy)
            if left < right && top < bottom {
                let p = patch.data!.assumingMemoryBound(to:UInt8.self)
                let c = canvas.data!.assumingMemoryBound(to:UInt8.self)
                let v = votes.data!.assumingMemoryBound(to:UInt8.self)
                for y in top..<bottom {
                    let row = (y+dy)*canvas.bytesPerRow+dx
                    let vr = (y+dy)*votes.bytesPerRow+dx
                    for x in left..<right {
                        c[row+x] = Survey.accept(c[row+x],p[y*patch.bytesPerRow+x],&v[vr+x])
                    }
                }
            }
            // Снимок не должен делить изменяемую память со следующим обновлением.
            let snapshot = LidarMagRecorder.grayContext(canvas.width,canvas.height)
            guard let frame = canvas.makeImage() else { return nil }
            Survey.copy(frame,into:snapshot,at:.zero)
            guard let image = snapshot.makeImage() else { return nil }
            return PlanPreview(image:UIImage(cgImage:image),origin:bounds.origin,estimatedFloor:estimated)
        }
    }

    private struct Slice {
        let low: Float
        let high: Float

        func intersects(_ bottom: Float, _ top: Float) -> Bool {
            top >= low && bottom <= high
        }

        // Отсекаем части треугольников и плоскостей за пределами слоя.
        func clip(_ vertices: [SIMD3<Float>], floor: Float) -> [SIMD3<Float>] {
            var polygon = vertices
            for bound in [floor + low, floor + high] {
                guard var previous = polygon.last else { return [] }
                var result = [SIMD3<Float>]()
                let lower = bound == floor + low
                var inside = lower ? previous.y >= bound : previous.y <= bound
                for point in polygon {
                    let keep = lower ? point.y >= bound : point.y <= bound
                    if keep != inside {
                        let t = (bound - previous.y)/(point.y - previous.y)
                        result.append(previous + (point - previous)*t)
                    }
                    if keep { result.append(point) }
                    previous = point
                    inside = keep
                }
                polygon = result
            }
            return polygon
        }
    }

    private func buildObstacleMap(preview: Bool = false) {
        guard let frame = arSession.currentFrame else { mapStatus = "Карта: нет данных ARKit"; return }
        let survey = self.survey
        let slice = scanSlice
        let camera = frame.camera.transform.columns.3
        let meshes = frame.anchors.compactMap { $0 as? ARMeshAnchor }.filter { anchor in
            let t = anchor.transform.columns.3
            return !preview || hypot(t.x-camera.x,t.z-camera.z) < 10
        }
        let planes = frame.anchors.compactMap { $0 as? ARPlaneAnchor }
        guard !meshes.isEmpty || !planes.isEmpty else {
            if !preview { mapStatus = "Карта: LiDAR ничего не увидел" }
            return
        }
        let token = generation
        rendering = true
        if !preview {
            mapStatus = "Строю карту..."
            savingMap = true
        }
        let group = DispatchGroup()
        var canvas: (Int, Int, Double, Double)?
        let worldURL = siteFile("worldmap")
        let stagedMap = docsDir().appendingPathComponent(UUID().uuidString + ".tmp")
        let stagedPlan = docsDir().appendingPathComponent(UUID().uuidString + ".tmp")
        if !preview {
            group.enter()
            arSession.getCurrentWorldMap { map, _ in
                defer { group.leave() }
                if let map = map, let data = try? NSKeyedArchiver.archivedData(withRootObject: map, requiringSecureCoding: true) {
                    try? data.write(to: stagedMap, options: .atomic)
                }
            }
        }

        let offX = startEstX, offY = startEstY
        let ang = mapRotationDeg * .pi / 180.0
        let cosA = cos(ang), sinA = sin(ang)
        let k = metersToInches
        let baseName = lastBaseName
        lock.lock()
        let camH = cameraHeights
        lock.unlock()
        let track = pathPoints
        let breaks = self.breaks
        let planSize = floorplanImage?.size
        let dir = docsDir()
        let append = appendMode
        let site = siteName
        let oldPlanURL = siteFile("plan.png")
        let floorRaw = ARMeshClassification.floor.rawValue
        let wallRaw = ARMeshClassification.wall.rawValue
        let ceilingRaw = ARMeshClassification.ceiling.rawValue
        let d = UserDefaults.standard

        group.enter()
        planQueue.async {
            defer {
                group.leave()
                DispatchQueue.main.async { self.rendering = false }
            }
            func toMap(_ x: Float, _ z: Float) -> CGPoint {
                let dx = Double(x) * k, dy = Double(z) * k
                return CGPoint(x: offX + dx * cosA - dy * sinA, y: offY + dx * sinA + dy * cosA)
            }
            func world(_ t: simd_float4x4, _ p: SIMD3<Float>) -> SIMD3<Float> {
                let w = t * SIMD4<Float>(p.x, p.y, p.z, 1); return SIMD3<Float>(w.x, w.y, w.z)
            }
            // 1. Вершины сетки в мировых координатах, уровень пола
            var worldVerts: [[SIMD3<Float>]] = []
            var floorYs: [Float] = []
            for a in meshes {
                let vs = a.geometry.vertices
                let vptr = vs.buffer.contents()
                var wv = [SIMD3<Float>](); wv.reserveCapacity(vs.count)
                for i in 0..<vs.count {
                    let p = vptr.advanced(by: vs.offset + vs.stride * i).assumingMemoryBound(to: (Float, Float, Float).self).pointee
                    wv.append(world(a.transform, SIMD3<Float>(p.0, p.1, p.2)))
                }
                worldVerts.append(wv)
                if let cls = a.geometry.classification {
                    let fs = a.geometry.faces
                    for f in stride(from: 0, to: fs.count, by: 4) where LidarMagRecorder.faceClass(cls, f) == floorRaw {
                        floorYs.append(wv[LidarMagRecorder.faceIndices(fs, f).0].y)
                    }
                }
            }
            let floors = planes.filter { $0.alignment == .horizontal && $0.classification == .floor }
            let estimated = floorYs.count < 12 && floors.isEmpty
            var floorY: Float
            if floorYs.count >= 12 {
                floorY = LidarMagRecorder.median(floorYs)
            } else if !floors.isEmpty {
                floorY = LidarMagRecorder.median(floors.map { $0.transform.columns.3.y })
            } else {
                floorY = camH.isEmpty ? -1.35 : Float(LidarMagRecorder.median(camH)) - 1.35
            }

            if let known = survey.floor, preview || estimated {
                floorY = known
            } else if !estimated && survey.floor == nil {
                survey.floor = floorY
                survey.canvas = nil
                survey.votes = nil
                survey.bounds = .null
            }
            let uncertain = survey.floor == nil
            // 2. Размер холста: как у плана / как в прошлый раз (дорисовка) / по габаритам
            var ox = 0.0, oy = 0.0, W = 0, H = 0
            if preview {
                let center = toMap(camera.x,camera.z)
                W = 512; H = 512
                ox = Double(center.x.rounded())-256
                oy = Double(center.y.rounded())-256
                if append && survey.base == nil, let image = UIImage(contentsOfFile:oldPlanURL.path) {
                    let origin = CGPoint(x:d.double(forKey:site+".ox"),y:d.double(forKey:site+".oy"))
                    survey.base = PlanPreview(image:image,origin:origin,estimatedFloor:false)
                }
            } else if append, d.integer(forKey: site + ".w") > 0 {
                W = d.integer(forKey: site + ".w"); H = d.integer(forKey: site + ".h")
                ox = d.double(forKey: site + ".ox"); oy = d.double(forKey: site + ".oy")
            } else if let s = planSize, s.width > 0 {
                W = Int(s.width.rounded()); H = Int(s.height.rounded())
            } else {
                var bounds = CGRect.null
                func include(_ point: CGPoint) {
                    bounds = bounds.union(CGRect(origin: point, size: .zero))
                }
                for point in track { include(point) }
                for vertices in worldVerts {
                    for v in vertices where abs(v.y-floorY) < 0.06 || slice.intersects(v.y-floorY,v.y-floorY) {
                        include(toMap(v.x,v.z))
                    }
                }
                if bounds.isNull { include(.zero) }
                ox = Double(bounds.minX) - 40
                oy = Double(bounds.minY) - 40
                W = Int(bounds.width + 80)
                H = Int(bounds.height + 80)
            }
            W = min(max(W, 1), 8000); H = min(max(H, 1), 8000)

            let free = LidarMagRecorder.grayContext(W, H)
            let obs = LidarMagRecorder.grayContext(W, H)
            for c in [free, obs] {
                c.setFillColor(gray: 0, alpha: 1); c.fill(CGRect(x: 0, y: 0, width: W, height: H))
                c.translateBy(x: -ox, y: -oy)
                c.setFillColor(gray: 1, alpha: 1); c.setStrokeColor(gray: 1, alpha: 1)
                c.setLineCap(.round)
            }
            obs.setLineWidth(3)
            var directions = Directions()
            // 3. Сетка: пол → проход, выбранный слой над полом → препятствие
            for (ai, a) in meshes.enumerated() {
                let wv = worldVerts[ai], fs = a.geometry.faces, cls = a.geometry.classification
                for f in 0..<fs.count {
                    let (i0, i1, i2) = LidarMagRecorder.faceIndices(fs, f)
                    guard i0 < wv.count, i1 < wv.count, i2 < wv.count else { continue }
                    let c = cls.map { LidarMagRecorder.faceClass($0, f) } ?? 0
                    let h = (wv[i0].y + wv[i1].y + wv[i2].y) / 3 - floorY
                    let u = wv[i0], v = wv[i1], w = wv[i2]
                    if c == floorRaw || (abs(h) < 0.06 && c != wallRaw) {
                        free.move(to: toMap(u.x,u.z))
                        free.addLine(to: toMap(v.x,v.z))
                        free.addLine(to: toMap(w.x,w.z))
                        free.closePath()
                        free.fillPath()
                        continue
                    }
                    let bottom = min(u.y,v.y,w.y) - floorY
                    let top = max(u.y,v.y,w.y) - floorY
                    guard c != ceilingRaw, slice.intersects(bottom,top) else { continue }
                    let polygon = bottom >= slice.low && top <= slice.high
                        ? [u,v,w] : slice.clip([u,v,w], floor: floorY)
                    guard polygon.count >= 3 else { continue }
                    if c == wallRaw {
                        var longest: Segment?
                        for j in polygon.indices {
                            let p = polygon[j], q = polygon[(j+1)%polygon.count]
                            let edge = Segment(a: toMap(p.x,p.z), b: toMap(q.x,q.z))
                            if CGFloat(abs(p.y-q.y))*CGFloat(k) <= edge.length*0.1764 {
                                directions.add(edge, wall: false)
                            }
                            if edge.length > (longest?.length ?? 0) { longest = edge }
                        }
                        if let edge = longest, edge.length >= 1 { directions.walls.append(edge) }
                    } else {
                        obs.addLines(between: polygon.map { toMap($0.x,$0.z) })
                        obs.closePath()
                        obs.drawPath(using: .fillStroke)
                    }
                }
            }
            for p in planes where p.alignment == .vertical {
                let boundary = p.geometry.boundaryVertices.map { world(p.transform, $0) }
                let ws = slice.clip(boundary, floor: floorY)
                guard ws.count >= 3 else { continue }
                let n = p.transform.columns.1
                let dx = -n.z, dz = n.x
                let ts = ws.map { $0.x * dx + $0.z * dz }
                guard let lo = ts.indices.min(by: { ts[$0] < ts[$1] }),
                      let hi = ts.indices.max(by: { ts[$0] < ts[$1] }) else { continue }
                let a = toMap(ws[lo].x,ws[lo].z), b = toMap(ws[hi].x,ws[hi].z)
                directions.add(Segment(a:a,b:b), wall: p.classification == .wall)
                if p.classification != .wall && p.classification != .door && p.classification != .window {
                    obs.setLineWidth(4)
                    obs.move(to:a); obs.addLine(to:b); obs.strokePath()
                }
            }
            let axis = survey.align(directions)
            let locked = survey.axis != nil
            let corridor = LidarMagRecorder.grayContext(W,H)
            corridor.setFillColor(gray:0,alpha:1)
            corridor.fill(CGRect(x:0,y:0,width:W,height:H))
            corridor.translateBy(x:-ox,y:-oy)
            if track.count > 1 {
                for ctx in [free,corridor] {
                    ctx.setStrokeColor(gray:1,alpha:1)
                    ctx.setLineWidth(20)
                    ctx.setLineJoin(.round)
                    ctx.setLineCap(.round)
                    for (i,p) in track.enumerated() {
                        if i == 0 || breaks.contains(i) { ctx.move(to:p) }
                        else { ctx.addLine(to:p) }
                    }
                    ctx.strokePath()
                }
            }
            LidarMagRecorder.close(free, 7)
            survey.filterFurniture(obs,floorY:floorY,slice:slice,ox:ox,oy:oy,project:toMap)
            LidarMagRecorder.close(obs, 5)
            LidarMagRecorder.open(obs, 3)

            let out = LidarMagRecorder.grayContext(W, H)
            out.setFillColor(gray: 0, alpha: 1); out.fill(CGRect(x: 0, y: 0, width: W, height: H))
            if append && !preview {
                guard let old = UIImage(contentsOfFile: oldPlanURL.path)?.cgImage,
                      old.width == W, old.height == H else {
                    if !preview { DispatchQueue.main.async { self.mapStatus = "Не удалось прочитать прежний PNG в размере карты" } }
                    return
                }
                out.saveGState(); out.translateBy(x: 0, y: CGFloat(H)); out.scaleBy(x: 1, y: -1)
                out.draw(old, in: CGRect(x: 0, y: 0, width: W, height: H))
                out.restoreGState()
            }
            defer { withExtendedLifetime((free, corridor)) {} }
            let fp = free.data!.assumingMemoryBound(to: UInt8.self)
            let rp = out.data!.assumingMemoryBound(to: UInt8.self)
            for y in 0..<H {
                let fr = fp + y * free.bytesPerRow, rr = rp + y * out.bytesPerRow
                for x in 0..<W { rr[x] = fr[x] > 127 || rr[x] > 244 ? 255 : (rr[x] >= 200 ? 0 : rr[x]) }
            }
            // Заполняем только небольшие дыры до нанесения подтверждённых препятствий.
            LidarMagRecorder.regions(out, value: 0, removeBelow: 0.03*k*k)
            out.setFillColor(gray:0.48,alpha:1)
            LidarMagRecorder.furniture(obs, into: out, axis: axis, scale:k)
            out.saveGState()
            out.translateBy(x:-ox,y:-oy)
            out.setStrokeColor(gray:0.10,alpha:1)
            directions.drawWalls(out, axis:axis, scale:k)
            out.restoreGState()
            let cp = corridor.data!.assumingMemoryBound(to: UInt8.self)
            for y in 0..<H {
                let cr = cp + y*corridor.bytesPerRow, rr = rp + y*out.bytesPerRow
                for x in 0..<W where cr[x] > 127 { rr[x] = 255 }
            }
            LidarMagRecorder.regions(out, value: 255, removeBelow: 0.2*k*k)
            // После очистки маски неизвестные зоны отделяем от стен и стеллажей.
            for y in 0..<H {
                let row = rp + y*out.bytesPerRow
                for x in 0..<W where row[x] == 0 { row[x] = 222 }
            }
            if preview {
                if let plan = survey.merge(out,origin:CGPoint(x:ox,y:oy),estimated:uncertain) {
                    DispatchQueue.main.async {
                        guard self.generation == token else { return }
                        self.livePlan = plan
                        self.aligned = locked
                    }
                }
                return
            }
            // Сохраняем снятые участки, если ARKit выгрузил дальнюю геометрию.
            // Последнее наблюдение приоритетно везде, где оно есть.
            if let cached = survey.canvas, survey.floor != nil {
                let dx = Int((ox-Double(survey.bounds.minX)).rounded())
                let dy = Int((oy-Double(survey.bounds.minY)).rounded())
                let left = max(0,-dx), right = min(W,cached.width-dx)
                let top = max(0,-dy), bottom = min(H,cached.height-dy)
                if left < right && top < bottom {
                    let src = cached.data!.assumingMemoryBound(to:UInt8.self)
                    let pending = survey.votes?.data?.assumingMemoryBound(to:UInt8.self)
                    let stride = survey.votes?.bytesPerRow ?? 0
                    for y in top..<bottom {
                        let row = rp + y*out.bytesPerRow
                        let offset = (y+dy)*cached.bytesPerRow+dx
                        for x in left..<right {
                            let vote = pending?[(y+dy)*stride+dx+x] ?? 0
                            // Не переносим в итог одиночный новый силуэт из последнего кадра.
                            let transient = row[x] >= 80 && row[x] < 200 && vote/16 == 3
                            if row[x] == 222 || transient { row[x] = src[offset+x] }
                        }
                    }
                }
            }
            survey.observations.removeAll()
            survey.canvas = nil
            survey.votes = nil
            survey.base = nil
            if let cg = out.makeImage() {
                let plan = PlanPreview(image: UIImage(cgImage: cg), origin: CGPoint(x: ox,y: oy),
                                       estimatedFloor: uncertain)
                DispatchQueue.main.async {
                    if self.generation == token { self.livePlan = plan }
                }
            }
            let check = out.makeImage().flatMap { PlanMask.read($0) }?.inspect(PlanMask.widthCM).zones
            let report = check.map { "Зон прохода • " + String($0) } ?? "Нет проверки"
            var saved: [URL] = []
            if let cg = out.makeImage(), let data = UIImage(cgImage: cg).pngData() {
                let url = dir.appendingPathComponent(baseName + "_plan.png")
                if (try? data.write(to: url, options: .atomic)) != nil { saved.append(url) }
                if (try? data.write(to: stagedPlan, options: .atomic)) != nil {
                    let width = W, height = H, originX = ox, originY = oy
                    DispatchQueue.main.async { canvas = (width,height,originX,originY) }
                }
            }
            DispatchQueue.main.async {
                self.exportURLs.append(contentsOf: saved)
                self.mapStatus = saved.isEmpty ? "Карта: ошибка сохранения" : "Карта готова: \(W)×\(H) px · \(report)"
            }
        }
        if preview { return }
        group.notify(queue: .main) {
            defer { self.savingMap = false }
            guard let (width,height,originX,originY) = canvas else {
                try? FileManager.default.removeItem(at: stagedMap)
                self.mapStatus += " • Карта сайта не обновлена"
                return
            }
            defer {
                try? FileManager.default.removeItem(at: stagedPlan)
                try? FileManager.default.removeItem(at: stagedMap)
            }
            do {
                let fm = FileManager.default
                guard fm.fileExists(atPath: stagedMap.path) else {
                    self.mapStatus += " • ARKit не сохранил привязку, карта сайта не обновлена"
                    return
                }
                func install(_ source: URL, _ target: URL) throws {
                    if fm.fileExists(atPath: target.path) {
                        _ = try fm.replaceItemAt(target, withItemAt: source)
                    } else { try fm.moveItem(at: source, to: target) }
                }
                try install(stagedMap, worldURL)
                try install(stagedPlan, oldPlanURL)
                d.set(width, forKey: site + ".w"); d.set(height, forKey: site + ".h")
                d.set(originX, forKey: site + ".ox"); d.set(originY, forKey: site + ".oy")
                d.set(offX, forKey: site + ".sx"); d.set(offY, forKey: site + ".sy")
                d.set(ang * 180.0 / .pi, forKey: site + ".rot")
                self.refreshSiteMap()
            } catch {
                self.mapStatus += " • Ошибка сохранения карты сайта"
            }
        }
    }
}

enum MapTapMode: Int, CaseIterable {
case setStart = 0
case setDirection = 1
}
struct FloorplanCanvasView: View {
@ObservedObject var recorder: LidarMagRecorder
@Binding var tapMode: MapTapMode
@State private var zoomScale: CGFloat = 1.0
@State private var lastZoomScale: CGFloat = 1.0
@State private var panOffset: CGSize = .zero
@State private var lastPanOffset: CGSize = .zero
var body: some View {
GeometryReader { geo in
if let img = recorder.floorplanImage {
let imgW = img.size.width
let imgH = img.size.height
let baseScale = min(geo.size.width / imgW, geo.size.height / imgH)
let dispW = imgW * baseScale
let dispH = imgH * baseScale
let baseOffsetX = (geo.size.width - dispW) / 2.0
let baseOffsetY = (geo.size.height - dispH) / 2.0
ZStack(alignment: .topTrailing) {
ZStack(alignment: .topLeading) {
Image(uiImage: img)
.resizable()
.frame(width: dispW, height: dispH)
.position(x: geo.size.width / 2, y: geo.size.height / 2)
.onTapGesture { location in
guard !recorder.isRecording else { return }
let px = (location.x - baseOffsetX) / baseScale
let py = (location.y - baseOffsetY) / baseScale
guard px >= 0, px <= imgW, py >= 0, py <= imgH else { return }
if tapMode == .setStart {
recorder.startEstX = round(px)
recorder.startEstY = round(py)
recorder.pathPoints = [CGPoint(x: recorder.startEstX, y: recorder.startEstY)]
recorder.currentPos = "estX: \(Int(recorder.startEstX)) | estY: \(Int(recorder.startEstY))"
tapMode = .setDirection
} else {
let vx = px - recorder.startEstX
let vy = py - recorder.startEstY
var deg = atan2(vy, vx) * 180.0 / .pi + 90.0
if deg < 0 { deg += 360.0 }
if deg >= 360.0 { deg -= 360.0 }
recorder.mapRotationDeg = round(deg)
}
}
if recorder.pathPoints.count > 1 {
Path { path in
for (i, pt) in recorder.pathPoints.enumerated() {
let screenPt = CGPoint(x: baseOffsetX + pt.x * baseScale,
y: baseOffsetY + pt.y * baseScale)
if i == 0 {
path.move(to: screenPt)
} else {
path.addLine(to: screenPt)
}
}
}
.stroke(Color.red, style: StrokeStyle(lineWidth: 3 / zoomScale, lineCap: .round, lineJoin: .round))
}
let startScreen = CGPoint(x: baseOffsetX + recorder.startEstX * baseScale,
y: baseOffsetY + recorder.startEstY * baseScale)
let forwardRad = (recorder.mapRotationDeg - 90.0) * .pi / 180.0
let arrowLen: CGFloat = 34.0 / zoomScale
let arrowEnd = CGPoint(x: startScreen.x + cos(forwardRad) * arrowLen,
y: startScreen.y + sin(forwardRad) * arrowLen)
Path { p in
p.move(to: startScreen)
p.addLine(to: arrowEnd)
}
.stroke(Color.blue, lineWidth: 3 / zoomScale)
Circle()
.fill(Color.green)
.frame(width: 12 / zoomScale, height: 12 / zoomScale)
.position(startScreen)
if let last = recorder.pathPoints.last {
Circle()
.fill(Color.blue)
.frame(width: 10 / zoomScale, height: 10 / zoomScale)
.position(x: baseOffsetX + last.x * baseScale,
y: baseOffsetY + last.y * baseScale)
}
}
.scaleEffect(zoomScale)
.offset(panOffset)
.gesture(
SimultaneousGesture(
MagnificationGesture()
.onChanged { val in
let next = lastZoomScale * val
zoomScale = min(max(next, 1.0), 8.0)
}
.onEnded { _ in
lastZoomScale = zoomScale
},
DragGesture(minimumDistance: 8)
.onChanged { val in
panOffset = CGSize(width: lastPanOffset.width + val.translation.width,
height: lastPanOffset.height + val.translation.height)
}
.onEnded { _ in
lastPanOffset = panOffset
}
)
)
if zoomScale > 1.01 || panOffset != .zero {
Button(action: {
withAnimation(.easeOut(duration: 0.2)) {
zoomScale = 1.0
lastZoomScale = 1.0
panOffset = .zero
lastPanOffset = .zero
}
}) {
let zoomText = String(format: "%.1fx", Double(zoomScale))
Text("Сброс зума (\(zoomText))")
.font(.caption2).bold()
.padding(.horizontal, 8).padding(.vertical, 4)
.background(Color.black.opacity(0.65))
.foregroundColor(.white)
.cornerRadius(8)
}
.padding(6)
}
}
.clipped()
} else {
VStack(spacing: 8) {
Image(systemName: "map")
.font(.largeTitle)
.foregroundColor(.secondary)
Text("Нажмите «Загрузить план», чтобы выбрать схему магазина")
.font(.caption)
.foregroundColor(.secondary)
.multilineTextAlignment(.center)
}
.frame(maxWidth: .infinity, maxHeight: .infinity)
.background(Color.secondary.opacity(0.1))
.cornerRadius(12)
}
}
}
}
private struct LivePlanView: View {
    @ObservedObject var recorder: LidarMagRecorder
    var full = false
    @State private var scale: CGFloat = 1
    @State private var focus: CGPoint?
    @GestureState private var translation = CGSize.zero
    @GestureState private var magnification: CGFloat = 1

    private func limited(_ value: CGFloat) -> CGFloat { min(5,max(0.035,value)) }

    private func fit(_ size: CGSize) {
        guard let plan = recorder.livePlan else { return }
        let w = plan.image.size.width, h = plan.image.size.height
        focus = CGPoint(x:plan.origin.x+w/2,y:plan.origin.y+h/2)
        scale = limited(min(size.width/w,size.height/h)*0.9)
    }

    var body: some View {
        GeometryReader { geo in
            let zoom = limited(scale * magnification)
            let start = CGPoint(x:recorder.startEstX,y:recorder.startEstY)
            let anchor = focus ?? recorder.position ?? start
            let mid = CGPoint(x:geo.size.width/2+translation.width,y:geo.size.height/2+translation.height)
            ZStack(alignment:.bottomTrailing) {
                surface(anchor:anchor,mid:mid,zoom:zoom)
                    .contentShape(Rectangle())
                    .gesture(DragGesture(minimumDistance:5)
                        .updating($translation) { value,state,_ in state = value.translation }
                        .onEnded { value in
                            focus = CGPoint(x:anchor.x-value.translation.width/zoom,
                                            y:anchor.y-value.translation.height/zoom)
                        })
                    .simultaneousGesture(MagnificationGesture()
                        .updating($magnification) { value,state,_ in state = value }
                        .onEnded { value in scale = limited(scale*value) })
                if recorder.livePlan == nil {
                    Label("Плавно покажите пол и стены",systemImage:"viewfinder")
                        .font(.subheadline.bold()).padding(12).background(.regularMaterial,in:Capsule())
                        .frame(maxWidth:.infinity,maxHeight:.infinity).allowsHitTesting(false)
                }
                HStack(alignment:.bottom) {
                    let meters = zoom < 0.25 ? 10 : (zoom < 1 ? 3 : 1)
                    VStack(spacing:4) {
                        Text("\(meters) м").font(.caption.bold())
                        Rectangle().frame(width:CGFloat(meters)*39.37007874*zoom,height:2)
                    }.padding(9).background(.regularMaterial,in:RoundedRectangle(cornerRadius:10))
                    Spacer()
                    VStack(spacing:0) {
                        Button { fit(geo.size) } label: {
                            Image(systemName:"arrow.up.left.and.arrow.down.right").frame(width:46,height:46)
                        }.accessibilityLabel("Весь план")
                        Divider().frame(width:32)
                        Button { focus = nil; scale = 1.45 } label: {
                            Image(systemName:focus == nil ? "location.fill" : "location").frame(width:46,height:46)
                        }.accessibilityLabel("К телефону")
                    }.background(.regularMaterial,in:RoundedRectangle(cornerRadius:14))
                }.padding(12)
            }
            .clipped()
            .onAppear { if !full { fit(geo.size) } }
        }
        .frame(height:full ? nil : 320)
        .clipShape(RoundedRectangle(cornerRadius:full ? 0 : 16))
    }

    private func surface(anchor: CGPoint, mid: CGPoint, zoom: CGFloat) -> some View {
        Canvas { context,size in
            func screen(_ p: CGPoint) -> CGPoint {
                CGPoint(x:mid.x+(p.x-anchor.x)*zoom,y:mid.y+(p.y-anchor.y)*zoom)
            }
            context.fill(Path(CGRect(origin:.zero,size:size)),with:.color(Color(white:222.0/255)))
            if let plan = recorder.livePlan {
                let rect = CGRect(origin:screen(plan.origin),size:CGSize(
                    width:plan.image.size.width*zoom,height:plan.image.size.height*zoom))
                context.draw(Image(uiImage:plan.image).interpolation(.none),in:rect)
            }
            if recorder.showRoute {
                var line = Path()
                for (i,p) in recorder.pathPoints.enumerated() {
                    if i == 0 { line.move(to:screen(p)) } else { line.addLine(to:screen(p)) }
                }
                context.stroke(line,with:.color(.white),lineWidth:5)
                context.stroke(line,with:.color(.blue),lineWidth:3)
            }
            if let point = recorder.position, recorder.isRecording {
                let p = screen(point)
                let color = recorder.isTrackingGood && !recorder.paused ? Color.blue : Color.orange
                if let a = recorder.cameraAngle {
                    func radial(_ angle: Double,_ length: CGFloat) -> CGPoint {
                        CGPoint(x:p.x+CGFloat(cos(angle))*length,y:p.y+CGFloat(sin(angle))*length)
                    }
                    var arrow = Path()
                    arrow.move(to:radial(a,22))
                    arrow.addLine(to:radial(a+2.35,14))
                    arrow.addLine(to:p)
                    arrow.addLine(to:radial(a-2.35,14))
                    arrow.closeSubpath()
                    context.stroke(arrow,with:.color(.white),lineWidth:4)
                    context.fill(arrow,with:.color(color))
                } else {
                    let dot = Path(ellipseIn:CGRect(x:p.x-7,y:p.y-7,width:14,height:14))
                    context.fill(dot,with:.color(color))
                    context.stroke(dot,with:.color(.white),lineWidth:2)
                }
            }
        }
    }
}

private extension PlanMask {
    static func read(_ cg:CGImage) -> PlanMask? {
        let w = cg.width, h = cg.height
        guard w<=8000,h<=8000,
              let ctx = CGContext(data:nil,width:w,height:h,bitsPerComponent:8,bytesPerRow:w,
                                  space:CGColorSpaceCreateDeviceGray(),bitmapInfo:CGImageAlphaInfo.none.rawValue),
              let ptr = ctx.data else { return nil }
        ctx.draw(cg,in:CGRect(x:0,y:0,width:w,height:h))
        let bytes = UnsafeBufferPointer(start:ptr.assumingMemoryBound(to:UInt8.self),count:w*h)
        return PlanMask(w:w,h:h,pixels:Array(bytes))
    }

    func image(overlay:[UInt8]? = nil) -> UIImage? {
        var space = CGColorSpaceCreateDeviceGray()
        if overlay != nil {
            let palette:[UInt8] = [25,34,49, 255,255,255, 182,213,218, 251,110,100, 255,219,140, 99,115,133]
            guard let indexed = CGColorSpace(indexedBaseSpace:CGColorSpaceCreateDeviceRGB(),
                                             last:5,colorTable:palette) else { return nil }
            space = indexed
        }
        guard let provider = CGDataProvider(data:Data(overlay ?? pixels) as CFData),
              let cg = CGImage(width:w,height:h,bitsPerComponent:8,bitsPerPixel:8,bytesPerRow:w,
                               space:space,bitmapInfo:CGBitmapInfo(rawValue:0),provider:provider,
                               decode:nil,shouldInterpolate:false,intent:.defaultIntent) else { return nil }
        return UIImage(cgImage:cg)
    }
}

private struct PlanEditor: View {
    let url:URL
    @Environment(\.dismiss) private var dismiss
    @AppStorage("navigation.bodyWidthCM") private var width = 45
    @State private var original:PlanMask?
    @State private var image:UIImage?
    @State private var mode = 0
    @State private var zoom = 1.0
    @State private var overlay = true
    @State private var edits = [(CGRect,UInt8)]()
    @State private var selection:CGRect?
    @State private var status = "Загружаю план…"
    @State private var busy = true
    @State private var confirm = false

    private func render(save:Bool = false) {
        busy = true
        let base = original, changes = edits, cm = width, show = overlay, file = url
        DispatchQueue.global(qos:.userInitiated).async {
            do {
                let loaded = base ?? (UIImage(contentsOfFile:file.path)?.cgImage).flatMap { PlanMask.read($0) }
                guard let source = loaded else { throw CocoaError(.fileReadCorruptFile) }
                var map = source
                for (r,c) in changes { map.paint(r,c) }
                if save {
                    guard let png = map.image()?.pngData() else { throw CocoaError(.fileWriteUnknown) }
                    let backup = file.deletingLastPathComponent().appendingPathComponent("backup_"+UUID().uuidString+".png")
                    try FileManager.default.copyItem(at:file,to:backup)
                    try png.write(to:file,options:.atomic)
                    DispatchQueue.main.async { busy = false; dismiss() }
                } else {
                    let check = map.inspect(cm)
                    guard let preview = map.image(overlay:show ? check.overlay : nil) else { throw CocoaError(.fileReadUnknown) }
                    DispatchQueue.main.async {
                        original = source; image = preview; busy = false
                        status = check.zones == 0 ? "Нет доступных проходов" :
                            (check.zones == 1 ? "Все проходы связаны" : "Отдельных зон • \(check.zones)")
                    }
                }
            } catch {
                DispatchQueue.main.async { busy = false; status = error.localizedDescription }
            }
        }
    }

    private func canvas(_ image:UIImage) -> some View {
        GeometryReader { proxy in
            let scale = max(0.001,min(proxy.size.width/image.size.width,proxy.size.height/image.size.height)*zoom)
            ScrollView([.horizontal,.vertical]) {
                Image(uiImage:image).interpolation(.none).resizable()
                    .frame(width:image.size.width*scale,height:image.size.height*scale)
                    .overlay {
                        if let r = selection {
                            Rectangle().stroke(Color.blue,lineWidth:2)
                                .frame(width:r.width,height:r.height).position(x:r.midX,y:r.midY)
                        }
                    }
                    .contentShape(Rectangle())
                    .gesture(DragGesture(minimumDistance:0)
                        .onChanged { v in
                            let a = v.startLocation, b = v.location
                            selection = CGRect(x:min(a.x,b.x),y:min(a.y,b.y),
                                width:max(scale,abs(a.x-b.x)),height:max(scale,abs(a.y-b.y)))
                        }
                        .onEnded { _ in
                            guard let r = selection, mode != 0 else { return }
                            selection = nil
                            edits.append((r.applying(CGAffineTransform(scaleX:1/scale,y:1/scale)),mode == 1 ? 26 : 255))
                            render()
                        },including:mode == 0 ? .none : .all)
            }.scrollDisabled(mode != 0)
        }
    }

    var body: some View {
        VStack(spacing:12) {
            Text(status).font(.headline)
            if let image = image { canvas(image) }
            if busy { ProgressView() }
            if overlay {
                Text("Жёлтый — не обследовано · Красный — вне основной зоны · Голубой — запас по ширине").font(.caption)
            }
            Toggle("Проверка проходов",isOn:$overlay).onChange(of:overlay) { _ in render() }
            Stepper("Ширина человека · \(width) см",value:$width,in:0...90,step:5)
                .onChange(of:width) { _ in render() }
            HStack {
                Image(systemName:"magnifyingglass")
                Slider(value:$zoom,in:1...12)
                Button("Отменить") { edits.removeLast(); render() }.disabled(edits.isEmpty)
            }
            Picker("Работа с планом",selection:$mode) {
                Text("Просмотр").tag(0)
                Text("Преграда").tag(1)
                Text("Проход").tag(2)
            }.pickerStyle(.segmented)
            Text(mode == 0 ? "Увеличьте план и перемещайте его пальцем" : "Выделите прямоугольник пальцем").font(.caption)
            Button("Сохранить план") { confirm = true }.buttonStyle(.borderedProminent).disabled(edits.isEmpty)
        }.padding().disabled(busy).navigationTitle("Проверка карты").navigationBarTitleDisplayMode(.inline)
        .onAppear { render() }
        .confirmationDialog("Обновить карту объекта? Исходный PNG останется в «Планах».",isPresented:$confirm,titleVisibility:.visible) {
            Button("Сохранить с копией") { render(save:true) }
        }
    }
}

private struct FileHistory: View {
    let plans: Bool
    let use: (URL) -> Void
    @State private var files: [URL] = []
    @State private var preview: URL?
    @State private var error = ""
    @Environment(\.scenePhase) private var phase

    private func reload() {
        do {
            let folder = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            let all = try FileManager.default.contentsOfDirectory(at: folder,
                includingPropertiesForKeys: [.contentModificationDateKey,.fileSizeKey], options: .skipsHiddenFiles)
            files = all.filter { $0.pathExtension.lowercased() == (plans ? "png" : "csv") }
                .sorted { date($0) > date($1) }
            error = ""
        } catch { self.error = error.localizedDescription }
    }

    private func date(_ url: URL) -> Date {
        (try? url.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate) ?? .distantPast
    }

    var body: some View {
        NavigationStack {
            List {
                if files.isEmpty {
                    Text(error.isEmpty ? (plans ? "Здесь появятся планы PNG" : "Здесь появятся записи CSV") : error)
                        .foregroundColor(.secondary)
                }
                ForEach(files,id: \.self) { url in
                    let current = url.lastPathComponent.hasPrefix("site_") && url.lastPathComponent.hasSuffix(".plan.png")
                    let bytes = (try? url.resourceValues(forKeys: [.fileSizeKey]).fileSize) ?? 0
                    VStack(alignment: .leading,spacing: 10) {
                        HStack {
                            Button { preview = url } label: {
                                HStack(spacing: 12) {
                                    Image(systemName: plans ? "map.fill" : "waveform.path.ecg")
                                        .font(.title3).foregroundColor(.teal)
                                    VStack(alignment: .leading,spacing: 4) {
                                        Text(url.lastPathComponent).font(.subheadline.bold()).foregroundColor(.primary)
                                        Text(date(url).formatted(date:.abbreviated,time:.standard))
                                        Text(ByteCountFormatter.string(fromByteCount:Int64(bytes), countStyle:.file))
                                    }.font(.caption).foregroundColor(.secondary)
                                }
                            }
                            Spacer()
                            ShareLink(item:url) { Image(systemName:"square.and.arrow.up") }
                        }
                        if current {
                            NavigationLink(destination:PlanEditor(url:url)) {
                                Label("Проверить и исправить проходы",systemImage:"slider.horizontal.3")
                            }.font(.subheadline)
                        }
                        if plans {
                            Button(current ? "Маршрут по карте объекта" : "Выбрать для маршрута вручную") { use(url) }
                                .font(.subheadline.weight(.medium))
                        }
                    }.buttonStyle(.borderless).padding(.vertical,6)
                }
            }
            .navigationTitle(plans ? "Планы" : "Записи")
            .quickLookPreview($preview)
            .onAppear { reload() }
            .onChange(of: phase) { if $0 == .active { reload() } }
            .refreshable { reload() }
        }
    }
}

struct ContentView: View {
    @StateObject private var recorder = LidarMagRecorder()
    @State private var selectedItem: PhotosPickerItem?
    @State private var tapMode: MapTapMode = .setStart
    @State private var tab = 0
    @FocusState private var editing: Bool
    private var busy: Bool { recorder.isRecording || recorder.savingMap }

    private func usePlan(_ url: URL) {
        guard !busy, let image = UIImage(contentsOfFile:url.path) else { return }
        let name = url.lastPathComponent
        let current = name.hasPrefix("site_") && name.hasSuffix(".plan.png")
        if current { recorder.siteName = String(name.dropFirst(5).dropLast(9)) }
        recorder.floorplanImage = nil
        recorder.selectMode(plan:false, automatic:current)
        if !recorder.appendMode {
            recorder.floorplanImage = image
            recorder.startEstX = 0
            recorder.startEstY = 0
            recorder.mapRotationDeg = 0
            tapMode = .setStart
        }
        tab = 0
    }

    var body: some View {
        TabView(selection: Binding(get:{tab},set:{ if !busy { tab = $0 } })) {
            scanner.tabItem { Label("Сканер",systemImage:"viewfinder") }.tag(0)
            FileHistory(plans:true,use:usePlan)
                .tabItem { Label("Планы",systemImage:"map") }.tag(1)
            FileHistory(plans:false,use:usePlan)
                .tabItem { Label("Записи",systemImage:"waveform") }.tag(2)
            NavigationPanel(recorder:recorder).tabItem { Label("Навигация",systemImage:"location") }.tag(3)
        }
        .tint(.teal)
        .onChange(of:tab) { value in
            if value != 0 { recorder.arSession.pause() }
        }
    }

    private var activeScan: some View {
        VStack(spacing:0) {
            HStack(spacing:12) {
                Image(systemName:recorder.paused ? "pause.circle.fill" : "location.north.circle.fill")
                    .font(.title).foregroundColor(recorder.isTrackingGood && !recorder.paused ? .teal : .orange)
                VStack(alignment:.leading,spacing:3) {
                    Text(recorder.siteName).font(.headline).lineLimit(1)
                    Text(recorder.paused ? "Пауза · Возобновите на том же месте" : recorder.trackingStatus)
                        .font(.caption).lineLimit(2)
                }
                Spacer()
                if recorder.buildMap {
                    Text(recorder.aligned ? "Оси найдены" : "Ищу оси").font(.caption.bold())
                } else { Text("\(recorder.pointsCount) строк").font(.caption.monospacedDigit()) }
            }.padding(12)
            LivePlanView(recorder:recorder,full:true)
            if recorder.buildMap {
                if recorder.livePlan?.estimatedFloor == true {
                    Text("Уточняю высоту · Покажите пол").font(.caption.bold()).foregroundColor(.orange).padding(.top,8)
                }
                Text("Слой \(recorder.lowerCM)–\(recorder.upperCM) см · " + (recorder.supportsPeopleFilter ? "Фильтр людей включён" : "Проверка по кадрам"))
                    .font(.caption.bold()).padding(.top,6)
                Text("Стены — графит · Мебель — серый · Проход — белый")
                    .font(.caption2).padding(.top,8)
            }
            HStack(spacing:0) {
                if recorder.buildMap {
                    Button { recorder.togglePause() } label: {
                        Image(systemName:recorder.paused ? "play.fill" : "pause.fill").frame(width:48,height:48)
                    }.background(.thinMaterial,in:RoundedRectangle(cornerRadius:14))
                    .padding(.leading,12)
                    .accessibilityLabel(recorder.paused ? "Продолжить" : "Пауза")
                }
                actionBar
            }
        }
        .toolbar(.hidden,for:.tabBar)
    }


    private var scanner: some View {
        ZStack {
            if recorder.isRecording && (recorder.buildMap || recorder.showRoute) {
                activeScan
            } else { setup }
        }
        .onAppear {
            UIApplication.shared.isIdleTimerDisabled = true
            if !busy { recorder.startPreview() }
        }
        .onDisappear { UIApplication.shared.isIdleTimerDisabled = false }
    }

    private var setup: some View {
        ScrollView {
            VStack(spacing:14) {
                Picker("Режим",selection:Binding(get:{recorder.buildMap},set:{ value in
                    recorder.floorplanImage = nil
                    recorder.selectMode(plan:value,automatic:!value)
                    tapMode = .setStart
                })) {
                    Text("План · LiDAR").tag(true)
                    Text("Маршрут · CSV").tag(false)
                }.pickerStyle(.segmented).disabled(busy)
                if !busy {
                    HStack {
                        Label("Объект",systemImage:"building.2")
                        TextField("Название",text:$recorder.siteName)
                            .textFieldStyle(.roundedBorder).focused($editing)
                            .autocorrectionDisabled().textInputAutocapitalization(.never)
                    }
                    if recorder.hasSiteMap {
                        Toggle(recorder.buildMap ? "Дорисовать текущий план" : "Привязать к карте объекта",
                               isOn:Binding(get:{recorder.appendMode},set:{ enabled in
                                   recorder.selectMode(plan:recorder.buildMap,automatic:enabled)
                               }))
                    }
                }
                if recorder.buildMap && !busy { layerSettings }
                Label(recorder.trackingStatus,systemImage:recorder.isTrackingGood ? "checkmark.circle.fill" : "viewfinder")
                    .font(.caption.bold()).foregroundColor(recorder.isTrackingGood ? .teal : .orange)
                if recorder.showRoute || (recorder.buildMap && (busy || recorder.livePlan != nil)) {
                    LivePlanView(recorder:recorder)
                } else if recorder.floorplanImage != nil {
                    if !busy {
                        Picker("Разметка",selection:$tapMode) {
                            Text("1 · Старт").tag(MapTapMode.setStart)
                            Text("2 · Направление").tag(MapTapMode.setDirection)
                        }.pickerStyle(.segmented)
                    }
                    FloorplanCanvasView(recorder:recorder,tapMode:$tapMode).frame(height:280)
                } else {
                    Text(recorder.buildMap ? "Снимите стены, пол и стеллажи. План появится во время сканирования." :
                            "Выберите подложку во вкладке «Планы» или запишите маршрут без неё.")
                        .font(.subheadline).foregroundColor(.secondary).frame(maxWidth:.infinity,alignment:.leading)
                }
                if !busy && !recorder.appendMode { manualSettings }
                if busy || recorder.pointsCount > 0 {
                    HStack {
                        Text(recorder.currentPos)
                        Spacer()
                        Text(recorder.buildMap ? "Плоскости · \(recorder.planesCount)" : "Строки · \(recorder.pointsCount)")
                    }.font(.caption.monospacedDigit())
                }
                if !recorder.mapStatus.isEmpty { Text(recorder.mapStatus).font(.caption) }
                if !busy, let file = recorder.exportURLs.first {
                    ShareLink(item:file) {
                        Label("Поделиться " + file.pathExtension.uppercased(),systemImage:"square.and.arrow.up")
                    }.buttonStyle(.bordered)
                }
            }.padding()
        }
        .scrollDismissesKeyboard(.immediately)
        .safeAreaInset(edge:.bottom) { actionBar }

    }

    private var layerSettings: some View {
        VStack(alignment:.leading,spacing:12) {
            HStack {
                Label("Высота над полом",systemImage:"arrow.up.and.down").font(.headline)
                Spacer()
                Button("Сбросить") { recorder.lowerCM = 50; recorder.upperCM = 180 }
                    .font(.subheadline)
            }
            Stepper("От  \(recorder.lowerCM) см",value:$recorder.lowerCM,
                    in:0...(recorder.upperCM-5),step:5)
            Stepper("До  \(recorder.upperCM) см",value:$recorder.upperCM,
                    in:(recorder.lowerCM+5)...350,step:5)
            Divider()
            Label(recorder.supportsPeopleFilter ? "Фильтр людей · ARKit" : "Только проверка по повторным кадрам",
                  systemImage:recorder.supportsPeopleFilter ? "person.crop.circle.badge.minus" : "clock")
                .font(.subheadline)
            Text(recorder.appendMode ? "Высота применяется к новому скану. Прежний PNG сохраняет свой слой." :
                    "В план попадут части стен и мебели в этом диапазоне. Пол определяется отдельно.")
                .font(.caption).foregroundColor(.secondary)
        }.monospacedDigit().padding().background(.thinMaterial,in:RoundedRectangle(cornerRadius:16))
    }

    private var manualSettings: some View {
        DisclosureGroup("Подложка и координаты") {
            PhotosPicker(selection:$selectedItem,matching:.images) {
                Label("Загрузить план",systemImage:"photo")
            }.onChange(of:selectedItem) { item in
                Task {
                    if let data = try? await item?.loadTransferable(type:Data.self),
                       let image = UIImage(data:data), !busy && !recorder.appendMode {
                        recorder.floorplanImage = image
                        recorder.clearPreview()
                        tapMode = .setStart
                    }
                }
            }
            HStack {
                Text("X")
                TextField("0",value:$recorder.startEstX,format:.number)
                Text("Y")
                TextField("0",value:$recorder.startEstY,format:.number)
            }.keyboardType(.numbersAndPunctuation).textFieldStyle(.roundedBorder)
            HStack {
                Text("Угол \(Int(recorder.mapRotationDeg))°")
                Slider(value:$recorder.mapRotationDeg,in:0...359,step:1)
            }
        }.padding().background(.thinMaterial,in:RoundedRectangle(cornerRadius:16))
    }

    private var actionBar: some View {
        Button {
            editing = false
            UIApplication.shared.sendAction(#selector(UIResponder.resignFirstResponder),to:nil,from:nil,for:nil)
            recorder.isRecording ? recorder.stop() : recorder.start()
        } label: {
            HStack {
                if recorder.savingMap { ProgressView() }
                else { Image(systemName:recorder.isRecording ? "stop.fill" : "record.circle") }
                Text(recorder.savingMap ? "Сохраняю план…" : recorder.isRecording ? "Остановить и сохранить" :
                        recorder.buildMap ? "Сканировать план" : "Записать маршрут")
            }.font(.headline).frame(maxWidth:.infinity).padding(.vertical,8)
        }
        .buttonStyle(.borderedProminent).tint(recorder.isRecording ? .red : .teal)
        .disabled(recorder.savingMap || (!recorder.isRecording && ((recorder.appendMode && !recorder.isTrackingGood) ||
            recorder.siteName.trimmingCharacters(in:.whitespacesAndNewlines).isEmpty || recorder.siteName.contains("/"))))
        .padding(.horizontal).padding(.vertical,8).background(.regularMaterial)
    }
}

// Persistent site library. Missing source files never remove imported samples.
private enum MagneticIndex {
    enum Failure: Error { case sqlite }
    private static let lock = NSLock()
    static func load(folder:URL, site:String, only:URL? = nil) throws -> [[MagneticDTW.Sample]] {
        lock.lock()
        defer { lock.unlock() }
        let files = try FileManager.default.contentsOfDirectory(at:folder,
            includingPropertiesForKeys:[.contentModificationDateKey,.fileSizeKey])
        let path = folder.appendingPathComponent("site_\(site).mag.sqlite").path
        var db: OpaquePointer?
        defer { sqlite3_close(db) }
        guard sqlite3_open(path,&db) == SQLITE_OK else { throw Failure.sqlite }
        func run(_ sql:String) throws {
            guard sqlite3_exec(db,sql,nil,nil,nil) == SQLITE_OK else { throw Failure.sqlite }
        }
        func statement(_ sql:String) throws -> OpaquePointer {
            var s: OpaquePointer?
            guard sqlite3_prepare_v2(db,sql,-1,&s,nil) == SQLITE_OK, let s = s else { throw Failure.sqlite }
            return s
        }
        try run("""
            PRAGMA foreign_keys=ON;
            BEGIN IMMEDIATE;
            CREATE TABLE IF NOT EXISTS routes(id INTEGER PRIMARY KEY, name TEXT UNIQUE, modified REAL, bytes INTEGER);
            CREATE TABLE IF NOT EXISTS samples(route INTEGER REFERENCES routes ON DELETE CASCADE,
                seq INTEGER, x REAL, y REAL, field_uT REAL, inclination_deg REAL, PRIMARY KEY(route,seq)) WITHOUT ROWID;
            CREATE TEMP TABLE current(name TEXT PRIMARY KEY, modified REAL, bytes INTEGER);
            """)
        let mark = try statement("INSERT INTO current VALUES(?,?,?)")
        defer { sqlite3_finalize(mark) }
        for file in files where file.pathExtension.lowercased()=="csv" && !file.lastPathComponent.hasPrefix("NavTest_") && (only == nil || only?.lastPathComponent == file.lastPathComponent) {
            let info = try file.resourceValues(forKeys:[.contentModificationDateKey,.fileSizeKey])
            guard let date = info.contentModificationDate, let size = info.fileSize else { throw Failure.sqlite }
            guard sqlite3_bind_text(mark,1,file.lastPathComponent,-1,unsafeBitCast(-1,to:sqlite3_destructor_type.self)) == SQLITE_OK,
                  sqlite3_bind_double(mark,2,date.timeIntervalSince1970) == SQLITE_OK,
                  sqlite3_bind_int64(mark,3,Int64(size)) == SQLITE_OK,
                  sqlite3_step(mark) == SQLITE_DONE else { throw Failure.sqlite }
            sqlite3_reset(mark)
        }
        let pending = try statement("""
            SELECT name FROM current c WHERE NOT EXISTS
            (SELECT 1 FROM routes r WHERE r.name=c.name AND r.modified=c.modified AND r.bytes=c.bytes)
            """)
        defer { sqlite3_finalize(pending) }
        var names = [String]()
        var code = sqlite3_step(pending)
        while code == SQLITE_ROW {
            names.append(String(cString:sqlite3_column_text(pending,0)))
            code = sqlite3_step(pending)
        }
        guard code == SQLITE_DONE else { throw Failure.sqlite }
        let add = try statement("INSERT OR REPLACE INTO routes(name,modified,bytes) SELECT * FROM current WHERE name=?")
        defer { sqlite3_finalize(add) }
        let insert = try statement("INSERT INTO samples VALUES(?,?,?,?,?,?)")
        defer { sqlite3_finalize(insert) }
        for name in names {
            let route = MagneticDTW.read(folder.appendingPathComponent(name),site:site)
            guard !route.isEmpty else { continue }
            guard sqlite3_bind_text(add,1,name,-1,unsafeBitCast(-1,to:sqlite3_destructor_type.self)) == SQLITE_OK,
                  sqlite3_step(add) == SQLITE_DONE else { throw Failure.sqlite }
            sqlite3_reset(add)
            let id = sqlite3_last_insert_rowid(db)
            for (i,s) in route.enumerated() {
                guard sqlite3_bind_int64(insert,1,id) == SQLITE_OK,
                      sqlite3_bind_int64(insert,2,Int64(i)) == SQLITE_OK,
                      sqlite3_bind_double(insert,3,s.point.x) == SQLITE_OK,
                      sqlite3_bind_double(insert,4,s.point.y) == SQLITE_OK,
                      sqlite3_bind_double(insert,5,s.field.x) == SQLITE_OK,
                      sqlite3_bind_double(insert,6,s.field.y) == SQLITE_OK,
                      sqlite3_step(insert) == SQLITE_DONE else { throw Failure.sqlite }
                sqlite3_reset(insert)
            }
        }
        try run("COMMIT")
        if only != nil { return [] }
        let read = try statement("SELECT route,x,y,field_uT,inclination_deg FROM samples ORDER BY route,seq")
        defer { sqlite3_finalize(read) }
        var routes = [[MagneticDTW.Sample]](), last:Int64?
        code = sqlite3_step(read)
        while code == SQLITE_ROW {
            let id = sqlite3_column_int64(read,0)
            if id != last { routes.append([]); last = id }
            let point = CGPoint(x:sqlite3_column_double(read,1),y:sqlite3_column_double(read,2))
            let f = SIMD2(sqlite3_column_double(read,3),sqlite3_column_double(read,4))
            routes[routes.count-1].append(.init(field:f,point:point))
            code = sqlite3_step(read)
        }
        guard code == SQLITE_DONE else { throw Failure.sqlite }
        return routes
    }
}

// Локальный поиск подотрезка маршрута. Один отсчёт каждые 200 мс.
private enum MagneticDTW {
    struct Sample {
        let field: SIMD2<Double>
        let point: CGPoint
        var instability = 0.0
    }

    // Each recording casts one vote per 12-inch cell, independent of dwell time.
    static func assess(_ routes:inout [[Sample]]) {
        typealias Key = SIMD2<Int>
        func key(_ p:CGPoint) -> Key { Key(Int(floor(p.x/12)),Int(floor(p.y/12))) }
        var cells = [Key:[SIMD2<Double>]]()
        for route in routes {
            var sums = [Key:SIMD2<Double>](), counts = [Key:Double]()
            for s in route {
                let k = key(s.point)
                sums[k,default:.zero] += s.field
                counts[k,default:0] += 1
            }
            for (k,v) in sums { cells[k,default:[]].append(v/counts[k,default:1]) }
        }
        let penalties = cells.mapValues { values -> Double in
            guard values.count > 1 else { return 0 }
            let mean = values.reduce(.zero,+)/Double(values.count)
            var variance = 0.0
            for v in values {
                let d = (v-mean)/SIMD2<Double>(4,6)
                variance += d.x*d.x+d.y*d.y
            }
            return min(1,sqrt(variance/Double(values.count)))
        }
        for i in routes.indices {
            for j in routes[i].indices {
                let k = key(routes[i][j].point)
                routes[i][j].instability = penalties[k] ?? 0
            }
        }
    }

    static func features(_ x: Double,_ y: Double,_ z: Double,
                         _ gx: Double,_ gy: Double,_ gz: Double) -> SIMD2<Double> {
        let f = sqrt(x*x+y*y+z*z)
        let gravity = sqrt(gx*gx+gy*gy+gz*gz)
        guard gravity > 0.5, f > 1, f < 2000 else { return .zero }
        let v = (x*gx+y*gy+z*gz)/gravity
        let horizontal = sqrt(max(0,f*f-v*v))
        return SIMD2(f,atan2(v,horizontal)*180/Double.pi)
    }

    static func read(_ url: URL, site: String) -> [Sample] {
        guard let text = try? String(contentsOf:url,encoding:.utf8) else { return [] }
        let rows = text.split(whereSeparator: { $0.isNewline })
        guard let header = rows.first, header.hasSuffix("(Site: \(site))"),
              header.contains("calMagX"), header.contains("qW,estX,estY") else { return [] }
        var result = [Sample]()
        for i in stride(from:1,to:rows.count,by:10) {
            let row = rows[i].split(separator:",",omittingEmptySubsequences:false)
            guard row.count >= 27 else { continue }
            let v = [15,16,17,1,2,3,4,5,6,25,26].compactMap { Double(row[$0]) }
            guard v.count == 11, abs(v[9]) < 1e8, abs(v[10]) < 1e8, v.allSatisfy({ $0.isFinite }) else { continue }
            let f = features(v[0],v[1],v[2],v[3]-v[6],v[4]-v[7],v[5]-v[8])
            if f.x > 1 && f.y.isFinite {
                result.append(Sample(field:f,point:CGPoint(x:v[9],y:v[10])))
            }
        }
        return result.count >= 25 ? result : []
    }

    struct Fix {
        let point: CGPoint
        let course: Double
        let error: Double
        var residual = SIMD2<Double>.zero
    }

    // Coarse stage for large libraries. Compare nine samples in both directions,
    // then run full DTW around each of the strongest starts per route and speed.
    static func shortlist(_ query:[SIMD2<Double>],_ route:[Sample],_ span:Int) -> [Int] {
        let end = route.count-span
        if end < 80 { return Array(0...end) }
        let qi = (0...8).map { $0*(query.count-1)/8 }
        let ri = (0...8).map { $0*(span-1)/8 }
        var rank = [(Int,Double)]()
        for start in stride(from:0,through:end,by:3) {
            var f = 0.0, b = 0.0
            for k in 0...8 {
                let a = route[start+ri[k]].field
                let d = a-query[qi[k]], r = a-query[qi[8-k]]
                f += abs(d.x)+abs(d.y)
                b += abs(r.x)+abs(r.y)
            }
            rank.append((start,min(f,b)))
        }
        var result = Set<Int>()
        for (i,_) in rank.sorted(by:{ $0.1<$1.1 }).prefix(10) {
            for j in max(0,i-2)...min(end,i+2) { result.insert(j) }
        }
        return result.sorted()
    }

    // Weight channels by variation above a noise floor (µT, degrees).
    static func normalize(_ a: inout [SIMD2<Double>]) -> SIMD2<Double>? {
        let mean = a.reduce(SIMD2<Double>.zero,+) / Double(a.count)
        var energy = SIMD2<Double>.zero
        for i in a.indices {
            a[i] -= mean
            energy += a[i]*a[i]
        }
        energy /= Double(a.count)
        guard energy.x > 0.72 || energy.y > 1.44 else { return nil }
        let floor = SIMD2<Double>(0.49,1.0)
        let variance = energy+floor
        let scale = SIMD2(sqrt(variance.x),sqrt(variance.y))
        for i in a.indices { a[i] /= scale }
        return energy/variance
    }

    static func slopes(_ values:[SIMD2<Double>], into result:inout [SIMD2<Double>]) {
        for i in values.indices {
            let l = max(0,i-1), r = min(values.count-1,i+1)
            result[i] = (values[r]-values[l])/Double(r-l)
        }
    }

    static func locate(_ query: [SIMD2<Double>], in routes: [[Sample]], grid: WalkGrid? = nil, prior: CGPoint? = nil) -> Fix? {
        let all = matches(query,in:routes,grid:grid,prior:prior)
        return all.count == 1 ? all.first : nil
    }

    static func matches(_ query:[SIMD2<Double>], in routes:[[Sample]], grid:WalkGrid? = nil, prior:CGPoint? = nil) -> [Fix] {
        var q = query
        let n = q.count
        guard n >= 25, let quality = normalize(&q) else { return [] }
        let mean = query.reduce(.zero,+)/Double(n)
        var dq = q, dr = q
        slopes(q,into:&dq)
        var candidates = [Fix]()
        var ref = q
        var prev = [Double](repeating:.infinity,count:n+1), row = prev
        let large = routes.reduce(0) { $0+$1.count } > 12000
        // Compare the same signature at three walking speeds in both directions.
        for route in routes {
            for span in [n,n-n/4,n+n/4] where route.count >= span {
                let ratio = Double(span-1)/Double(n-1)
                let starts = large && prior == nil ? shortlist(query,route,span) : Array(0...(route.count-span))
                for start in starts {
                    if let p = prior, distance(route[start].point,p)>80,
                       distance(route[start+span-1].point,p)>80 { continue }
                    var level = SIMD2<Double>.zero, instability = 0.0
                    for i in 0..<n {
                        let x = Double(i)*ratio
                        let k = min(span-1,Int(x))
                        let v = route[start+k].field
                        let next = route[start+min(k+1,span-1)].field
                        ref[i] = v+(next-v)*(x-Double(k))
                        level += ref[i]
                        instability += route[start+k].instability
                    }
                    // Preserve absolute inclination and a weaker, gain-tolerant magnitude cue.
                    let delta = level/Double(n)-mean
                    let angleCost = min(0.48,max(0,abs(delta.y)-3)*0.024)
                    let fieldCost = min(0.10,max(0,abs(delta.x)-8)*0.005)
                    let penalty = angleCost+fieldCost+0.14*instability/Double(n)
                    if penalty > 0.6 { continue }
                    guard let strength = normalize(&ref) else { continue }
                    slopes(ref,into:&dr)
                    let weights = quality*strength+SIMD2<Double>(repeating:0.12)
                    let w = weights*1.45/(weights.x+weights.y)
                    for reverse in [false,true] {
                        let end = reverse ? start : start+span-1
                        let p = route[end].point, a = route[end+(reverse ? 8 : -8)].point
                        guard distance(p,a)>10 else { continue }
                        if let prior = prior, distance(p,prior)>80 { continue }
                        if let grid = grid, !grid.clear(prior ?? p,p) { continue }
                        for j in 0...n { prev[j] = j == 0 ? 0 : .infinity }
                        var rejected = false
                        for i in 1...n {
                            var minimum = Double.infinity
                            let lo = max(1,i-4), hi = min(n,i+4)
                            row[lo-1] = .infinity
                            if hi < n { row[hi+1] = .infinity }
                            for j in lo...hi {
                                let k = reverse ? n-j : j-1
                                let d = ref[k]-q[i-1]
                                let slope = (reverse ? -dr[k] : dr[k])-dq[i-1]
                                let cost = w.x*(abs(d.x)+0.35*abs(slope.x))
                                    + w.y*(abs(d.y)+0.35*abs(slope.y))
                                row[j] = cost+min(prev[j-1],min(prev[j],row[j-1])+0.12)
                                minimum = min(minimum,row[j])
                            }
                            if minimum > 0.65*Double(n) { rejected = true; break }
                            swap(&prev,&row)
                        }
                        if rejected { continue }
                        let error = prev[n]/Double(n)+penalty
                        guard error < 0.65 else { continue }
                        candidates.append(Fix(point:p,course:atan2(p.y-a.y,p.x-a.x),error:error,residual:delta))
                    }
                }
            }
        }
        guard let best = candidates.min(by:{ $0.error < $1.error }), best.error < 0.4 else { return [] }
        var distinct = [Fix]()
        for f in candidates.filter({ $0.error < best.error*1.25+0.09 }).sorted(by:{ $0.error < $1.error }) {
            let same = distinct.contains { other in
                distance(other.point,f.point)<30 && cos(other.course-f.course)>0 && (grid?.clear(other.point,f.point) ?? true)
            }
            if !same { distinct.append(f) }
            if distinct.count == 5 { break }
        }
        return distinct
    }
}

private func distance(_ a: CGPoint,_ b: CGPoint) -> Double { hypot(a.x-b.x,a.y-b.y) }

// Block-diagonal EKF: relative yaw, residual gyro bias and log stride scale.
// Map orientation remains a hypothesis of each particle.
// Residuals after Core Motion calibration, in device axes (g and rad/s).
private struct StaticBias {
    typealias V = SIMD3<Double>
    var gyro = V.zero, accel = V.zero
    var ready = false
    private var n = 0, last = 0.0, since = 0.0
    private var sumG = V.zero, sumA = V.zero, startGravity = V.zero
    private var energyG = 0.0, energyA = 0.0
    private func norm2(_ v:V) -> Double { v.x*v.x+v.y*v.y+v.z*v.z }

    mutating func update(_ t:Double,_ g:V,_ a:V,_ gravity:V, idle:Bool) -> Bool {
        defer { last = t }
        guard idle, t > last, t-last < 0.08, norm2(g)<0.025*0.025,
              norm2(a)<0.035*0.035 else { n = 0; return false }
        if n == 0 {
            sumG = .zero; sumA = .zero; since = t; startGravity = gravity
            energyG = 0; energyA = 0
        }
        guard norm2(gravity-startGravity)<0.0001 else { n = 0; return false }
        n += 1; sumG += g; sumA += a
        energyG += norm2(g); energyA += norm2(a)
        guard n >= 60, t-since >= 1.5 else { return false }
        let k = Double(n), meanG = sumG/k, meanA = sumA/k
        n = 0
        guard energyG/k-norm2(meanG)<0.000036, energyA/k-norm2(meanA)<0.000064,
              norm2(meanG)<0.000144, norm2(meanA)<0.0004 else { return false }
        let alpha = ready ? 0.2 : 1.0
        gyro += (meanG-gyro)*alpha
        accel += (meanA-accel)*alpha
        ready = true
        return true
    }
}

private struct NavigationEKF {
    mutating func recalibrated() { bias = 0; yb = 0; bb = 0.000016 }
    var yaw = 0.0, bias = 0.0
    private var yy = 0.04, yb = 0.0, bb = 0.0004
    private var logScale = 0.0, variance = 0.01
    private var anchor: (point: CGPoint, step: Int, yaw: Double)?
    var scale: Double { exp(logScale) }

    mutating func predict(_ dt:Double,_ rate:Double,_ bearing:Double?) {
        guard dt > 0, dt < 0.25 else {
            yaw = bearing ?? yaw
            yy = 0.04; yb = 0; anchor = nil
            return
        }
        yaw += (rate-bias)*dt
        yy += dt*(dt*bb-2*yb+0.0002)
        yb -= dt*bb
        bb += dt*0.0000001
        if let a = anchor, abs(yaw-a.yaw)>0.32 { anchor = nil }
        guard let b = bearing else { return }
        // Core Motion and rate share sensors. Give attitude a low weight.
        let residual = atan2(sin(b-yaw),cos(b-yaw))
        guard abs(residual)<0.7 else { return }
        let s = yy+0.16
        let ky = yy/s, kb = yb/s
        yaw += ky*residual
        bias = min(0.06,max(-0.06,bias+kb*residual))
        bb -= kb*yb
        yb *= 1-ky
        yy *= 1-ky
    }

    mutating func resetAnchor() { anchor = nil }

    mutating func observe(_ fix:MagneticDTW.Fix, step:Int, nominal:Double, grid:WalkGrid) {
        guard fix.error < 0.22 else { return }
        guard let a = anchor else { anchor = (fix.point,step,yaw); return }
        let count = step-a.step
        guard count >= 8 else { return }
        anchor = (fix.point,step,yaw)
        guard count <= 20, grid.clear(a.point,fix.point) else { return }
        // Distance model h = N * nominal * exp(logScale), Jacobian H = h.
        let h = Double(count)*nominal*scale
        let innovation = distance(a.point,fix.point)-h
        guard abs(innovation)<0.25*h else { return }
        variance += 0.0005
        let gain = variance*h/(h*h*variance+2*pow(14+35*fix.error,2))
        logScale = min(log(1.15),max(log(0.85),logScale+gain*innovation))
        variance *= 1-gain*h
    }
}

// Confirm a cadence before releasing the first steps. Reject pure vertical
// bobbing and vigorous wrist rotations. Thresholds assume handheld use.
private struct StepGate {
    private var previous = -10.0, cadence = 0.0
    private var lateral = 0.0, rotation = 0.0
    private var streak = 0
    mutating func observe(_ t:Double,_ peak:Bool,_ horizontal:Double,_ spin:Double) -> Int {
        if t-previous > 1.15 { streak = 0; cadence = 0; lateral = 0; rotation = 0 }
        lateral = max(lateral,horizontal); rotation = max(rotation,spin)
        guard peak else { return 0 }
        let dt = t-previous
        previous = t
        defer { lateral = 0; rotation = 0 }
        guard dt >= 0.30, dt <= 1.15, lateral > 0.014, rotation < 2.7,
              cadence == 0 || abs(dt-cadence)<max(0.16,0.4*cadence) else {
            streak = 1; cadence = 0; return 0
        }
        cadence = cadence == 0 ? dt : 0.7*cadence+0.3*dt
        streak += 1
        return streak == 3 ? 3 : (streak > 3 ? 1 : 0)
    }
}

private struct Gait {
    var ekf = NavigationEKF()
    var heading: Double { ekf.yaw }
    var last = 0.0, peak = -1.0, step = -1.0
    var fast = 0.0, slow = 0.0
    mutating func update(_ time: Double,_ vertical: Double,_ rate: Double,_ rotation: Double,_ bearing: Double?) -> Bool {
        let dt = time-last
        last = time
        ekf.predict(dt,rate,bearing)
        guard dt > 0, dt < 0.25 else {
            fast = 0; slow = 0; peak = -1
            return false
        }
        fast += (1-exp(-dt/0.045))*(vertical-fast)
        slow += (1-exp(-dt/0.4))*(vertical-slow)
        let signal = fast-slow
        if rotation > 2.7 || time-step < 0.29 { peak = -1; return false }
        if signal > 0.075 && time-peak > 0.42 { peak = time }
        guard signal < -0.045, (0.07...0.42).contains(time-peak) else { return false }
        step = time; peak = -1
        return true
    }
}

// One map pixel is one inch. The navigation mask never changes the source PNG.
private struct PlanMask {
    let w:Int, h:Int
    var pixels:[UInt8]
    static let widthKey = "navigation.bodyWidthCM"
    static var widthCM:Int { UserDefaults.standard.object(forKey:widthKey) as? Int ?? 45 }

    // Two-pass chamfer transform (5 axial, 7 diagonal). Canvas edges are blocked.
    func clearance(_ cm:Int) -> [UInt8] {
        let limit = min(240,Int(ceil(Double(cm)*5/5.08)))
        var d = pixels.map { $0 >= 245 ? UInt8(250) : 0 }
        for y in 0..<h {
            for x in 0..<w {
                let i = y*w+x
                if d[i] == 0 { continue }
                var v = min(x+1,y+1,w-x,h-y)*5
                if x>0 { v = min(v,Int(d[i-1])+5) }
                if y>0 {
                    v = min(v,Int(d[i-w])+5)
                    if x>0 { v = min(v,Int(d[i-w-1])+7) }
                    if x+1<w { v = min(v,Int(d[i-w+1])+7) }
                }
                d[i] = UInt8(min(v,250))
            }
        }
        for y in (0..<h).reversed() {
            for x in (0..<w).reversed() {
                let i = y*w+x
                if d[i] == 0 { continue }
                var v = Int(d[i])
                if x+1<w { v = min(v,Int(d[i+1])+5) }
                if y+1<h {
                    v = min(v,Int(d[i+w])+5)
                    if x>0 { v = min(v,Int(d[i+w-1])+7) }
                    if x+1<w { v = min(v,Int(d[i+w+1])+7) }
                }
                d[i] = UInt8(v)
            }
        }
        for i in d.indices { d[i] = Int(d[i]) > limit ? 255 : 0 }
        return d
    }

    // Four-neighbour connectivity matches WalkGrid's diagonal corner rule.
    func inspect(_ cm:Int) -> (zones:Int, overlay:[UInt8]) {
        var mask = clearance(cm)
        var largest = 0, seed = -1, zones = 0
        var stack = [Int]()
        func flood(_ first:Int,_ from:UInt8,_ to:UInt8) -> Int {
            var count = 0
            func push(_ i:Int) {
                if mask[i] == from { mask[i] = to; stack.append(i) }
            }
            push(first)
            while let i = stack.popLast() {
                count += 1
                if i%w>0 { push(i-1) }
                if i%w+1<w { push(i+1) }
                if i>=w { push(i-w) }
                if i+w<mask.count { push(i+w) }
            }
            return count
        }
        for i in mask.indices where mask[i] == 255 {
            let count = flood(i,255,3)
            zones += 1
            if count>largest { largest = count; seed = i }
        }
        if seed>=0 { _ = flood(seed,3,1) }
        for i in mask.indices where mask[i] == 0 {
            let p = pixels[i]
            mask[i] = p>=245 ? 2 : (p>=200 ? 4 : (p>=80 ? 5 : 0))
        }
        return (zones,mask)
    }

    mutating func paint(_ rect:CGRect,_ color:UInt8) {
        let r = rect.standardized.integral.intersection(CGRect(x:0,y:0,width:w,height:h))
        guard !r.isEmpty else { return }
        for y in Int(r.minY)..<Int(r.maxY) {
            for x in Int(r.minX)..<Int(r.maxX) { pixels[y*w+x] = color }
        }
    }
}

private struct WalkGrid {
    let w: Int, h: Int, pixels: [UInt8], origin: CGPoint
    func clear(_ a: CGPoint,_ b: CGPoint) -> Bool {
        func free(_ x:Int,_ y:Int) -> Bool {
            x >= 0 && y >= 0 && x < w && y < h && pixels[y*w+x] >= 245
        }
        let length = distance(a,b)
        guard length.isFinite, length <= Double(w+h), abs(a.x-origin.x) <= CGFloat(w),
              abs(a.y-origin.y) <= CGFloat(h) else { return false }
        let n = max(1,Int(ceil(length*2)))
        var x = Int(floor(a.x-origin.x)), y = Int(floor(a.y-origin.y))
        guard free(x,y) else { return false }
        for i in 1...n {
            let t = CGFloat(i)/CGFloat(n)
            let u = Int(floor(a.x-origin.x+(b.x-a.x)*t)), v = Int(floor(a.y-origin.y+(b.y-a.y)*t))
            guard free(u,v), free(x,v), free(u,y) else { return false }
            x = u; y = v
        }
        return true
    }
}

private struct PedestrianFilter {
    struct Particle { var p: CGPoint; var angle: Double }
    let grid: WalkGrid
    var network: RouteGraph? = nil
    var cameraMotion = false
    var cloud = [Particle]()
    var position: CGPoint?
    var previousHeading = 0.0
    var age = 0

    mutating func advance(_ heading:Double,_ stride:Double) {
        defer { previousHeading = heading }
        guard !cloud.isEmpty else { return }
        age += 1
        let turn = heading-previousHeading
        cloud = cloud.compactMap { item in
            let spread = cameraMotion ? 0.012 : 0.09
            let angle = item.angle+turn+Double.random(in:(-spread)...spread)
            let length = stride*(cameraMotion ? Double.random(in:0.985...1.015) : Double.random(in:0.83...1.17))
            let p = CGPoint(x:item.p.x+length*cos(angle),y:item.p.y+length*sin(angle))
            return grid.clear(item.p,p) ? Particle(p:p,angle:angle) : nil
        }
        if age > 45 || cloud.count < 12 { cloud = []; position = nil; return }
        resample(nil)
    }

    mutating func correct(_ fix:MagneticDTW.Fix,_ heading:Double) -> Bool {
        guard grid.clear(fix.point,fix.point) else { return false }
        if let p = position {
            guard distance(p,fix.point) < 80, grid.clear(p,fix.point),
                  cloud.contains(where:{ distance($0.p,fix.point) < 42 && grid.clear($0.p,fix.point) }) else { return false }
            for i in cloud.indices {
                cloud[i].angle += heading-previousHeading
                let delta = fix.course-cloud[i].angle
                let error = atan2(sin(delta),cos(delta))
                // Do not pull a turn back toward the preceding straight segment.
                if fix.error < 0.22 && abs(error)<0.65 {
                    cloud[i].angle += 0.2*error
                }
            }
        } else {
            for i in 0..<360 {
                let spread = cameraMotion ? 0.22 : 0.55
                let a = fix.course+Double.random(in:(-spread)...spread)
                let p = CGPoint(x:fix.point.x+Double.random(in:-10...10),y:fix.point.y+Double.random(in:-10...10))
                cloud.append(Particle(p:grid.clear(fix.point,p) ? p : fix.point,angle:!cameraMotion && i%5 == 0 ? Double.random(in:-3.14...3.14) : a))
            }
        }
        previousHeading = heading; age = 0
        resample(fix)
        return position != nil
    }

    mutating func resample(_ fix: MagneticDTW.Fix?) {
        var sum = 0.0
        let cumulative = cloud.map { item -> Double in
            var weight = 1.0
            if let f = fix {
                let z = distance(item.p,f.point)/(12+35*f.error)
                weight = grid.clear(item.p,f.point) ? exp(-0.5*z*z) : 0
            }
            if let graph = network { weight *= graph.support(item.p,item.angle) }
            sum += weight
            return sum
        }
        guard sum > 0 else { cloud = []; position = nil; return }
        var j = 0, sample = [Particle]()
        let offset = Double.random(in:0..<1)
        for i in 0..<360 {
            let target = (Double(i)+offset)*sum/360
            while j+1 < cloud.count && cumulative[j] <= target { j += 1 }
            sample.append(cloud[j])
        }
        cloud = sample
        // Return an actual walkable hypothesis near the dominant cluster.
        var best = 0.0, chosen: CGPoint?
        for i in stride(from:0,to:cloud.count,by:9) {
            let p = cloud[i].p
            if let old = position, !grid.clear(old,p) { continue }
            let votes = cloud.reduce(0.0) { $0 + max(0,1-distance(p,$1.p)/40) }
            if votes > best { best = votes; chosen = p }
        }
        position = best >= 65 ? chosen : nil
        if position == nil { cloud = [] }
    }
}

private struct RouteGraph {
    var nodes = [CGPoint]()
    var edges = [Set<Int>]()
    let grid: WalkGrid
    var tiles = [(CGPoint,Int)]()
    var coverage = [Int:Int]()
    mutating func measure(_ routes:[[MagneticDTW.Sample]]) {
        // One visit per recording, regardless of time spent standing still.
        for route in routes {
            var seen = Set<Int>()
            for sample in route {
                let p = sample.point
                guard grid.clear(p,p) else { continue }
                let x = Int(p.x-grid.origin.x)/24, y = Int(p.y-grid.origin.y)/24
                seen.insert(y*grid.w+x)
            }
            for k in seen { coverage[k,default:0] += 1 }
        }
        tiles = []
        for y in stride(from:0,to:grid.h,by:24) {
            for x in stride(from:0,to:grid.w,by:24) {
                let key = (y/24)*grid.w+x/24
                let cx = min(grid.w-1,x+12), cy = min(grid.h-1,y+12)
                if coverage[key] != nil || grid.pixels[cy*grid.w+cx]>=245 {
                    tiles.append((CGPoint(x:grid.origin.x+CGFloat(x),y:grid.origin.y+CGFloat(y)),coverage[key] ?? 0))
                }
            }
        }
    }
    var buckets = [SIMD2<Int>:[Int]]()
    func cell(_ p:CGPoint) -> SIMD2<Int> { SIMD2(Int(floor(p.x/40)),Int(floor(p.y/40))) }
    func support(_ p:CGPoint,_ angle:Double) -> Double {
        let c = cell(p)
        var best = 0.65
        for dx in -1...1 {
            for dy in -1...1 {
                guard let ids = buckets[SIMD2(c.x+dx,c.y+dy)] else { continue }
                for i in ids {
                    let q = nodes[i], d = distance(p,q)
                    guard d < 36, grid.clear(p,q) else { continue }
                    for j in edges[i] {
                        let dir = atan2(nodes[j].y-q.y,nodes[j].x-q.x)
                        best = max(best,0.65+0.35*(1-d/36)*abs(cos(dir-angle)))
                    }
                }
            }
        }
        return best
    }
    func nearest(_ p:CGPoint, limit:Double) -> Int? {
        var best = limit, index:Int?
        let c = cell(p), radius = Int(ceil(limit/40))
        for dx in -radius...radius {
            for dy in -radius...radius {
                guard let ids = buckets[SIMD2(c.x+dx,c.y+dy)] else { continue }
                for i in ids {
                    let d = distance(nodes[i],p)
                    if d < best && grid.clear(nodes[i],p) { best = d; index = i }
                }
            }
        }
        return index
    }
    mutating func add(_ route:[MagneticDTW.Sample]) {
        var last:Int?, previous:CGPoint?
        for (i,s) in route.enumerated() {
            let p = s.point
            guard grid.clear(p,p) else { last = nil; previous = nil; continue }
            if let a = previous, distance(a,p)>36 || !grid.clear(a,p) { last = nil }
            previous = p
            if let k = last, distance(nodes[k],p)<22 && i+1<route.count && grid.clear(nodes[k],p) { continue }
            let id = nearest(p,limit:12) ?? nodes.count
            if id == nodes.count {
                let c = cell(p)
                buckets[c,default:[]].append(id)
                nodes.append(p); edges.append([])
            }
            if let k = last, k != id, grid.clear(nodes[k],nodes[id]) {
                edges[k].insert(id); edges[id].insert(k)
            }
            last = id
        }
    }
    func path(_ start:CGPoint,_ goal:CGPoint) -> [CGPoint] {
        guard let a = nearest(start,limit:48), let b = nearest(goal,limit:48) else { return [] }
        var cost = Array(repeating:Double.infinity,count:nodes.count)
        var parent = Array(repeating:-1,count:nodes.count), open:Set<Int> = [a]
        cost[a] = 0
        while let i = open.min(by:{ cost[$0] < cost[$1] }) {
            open.remove(i)
            if i == b { break }
            for j in edges[i] {
                let d = cost[i]+distance(nodes[i],nodes[j])
                if d < cost[j] { cost[j] = d; parent[j] = i; open.insert(j) }
            }
        }
        guard cost[b].isFinite else { return [] }
        var back = [goal], i = b
        while i >= 0 { back.append(nodes[i]); i = parent[i] }
        var result = [start]
        while let p = back.popLast() {
            if result.count >= 2 {
                let u = result[result.count-2], v = result[result.count-1]
                let cross = (v.x-u.x)*(p.y-u.y)-(v.y-u.y)*(p.x-u.x)
                if abs(cross) <= 6*distance(u,p), grid.clear(u,p) { result.removeLast() }
            }
            result.append(p)
        }
        return result
    }
}

// Separate clouds prevent a popular aisle from erasing another plausible location.
private struct Tracker {
    struct Track {
        var filter: PedestrianFilter
        var previous: Anchor
        var hits = 1
        var misses = 0
    }
    let graph: RouteGraph
    var cameraMotion = false
    var tracks = [Track]()
    var ambiguous = false
    var position: CGPoint? {
        guard !ambiguous, tracks.count == 1, tracks[0].hits >= 2 else { return nil }
        return tracks[0].filter.position
    }
    var strong: Bool {
        position != nil && tracks[0].hits >= 3 && tracks[0].filter.age <= 3 && tracks[0].misses == 0
    }
    mutating func advance(_ yaw:Double,_ length:Double) {
        odometer += length
        for i in tracks.indices { tracks[i].filter.advance(yaw,length) }
        tracks.removeAll { $0.filter.position == nil }
    }
    // Keep the last accepted magnetic position even if all particles disappear.
    // Distances are in inches, angles in radians, time in monotonic seconds.
    struct Anchor {
        let fix: MagneticDTW.Fix
        let yaw: Double
        let time: Double
        let odometer: Double
    }
    var anchor: Anchor?
    var odometer = 0.0
    var rejected = false
    var accepted: MagneticDTW.Fix?
    var pending: Anchor?

    func reachable(_ f:MagneticDTW.Fix, from a:Anchor, yaw:Double, time:Double) -> Bool {
        let elapsed = max(0,time-a.time)
        let walked = max(0,odometer-a.odometer)
        let budget = min(walked*(cameraMotion ? 1.18 : 1.40),elapsed*105)+24
        let d = distance(a.fix.point,f.point)
        guard d <= budget else { return false }
        if !graph.grid.clear(a.fix.point,f.point) {
            let path = graph.path(a.fix.point,f.point)
            guard path.count >= 2 else { return false }
            var length = 0.0
            for i in 1..<path.count {
                length += distance(path[i-1],path[i])
                if length > budget { return false }
            }
        }
        // Compare relative turns, not absolute phone azimuth. Widen after gaps.
        let turn = yaw-a.yaw
        if walked < 160 && elapsed < 5 {
            let angle = f.course-a.fix.course-turn
            if cos(angle) < -0.25 { return false }
            if d > 24 && cos(turn)>0.85 {
                let heading = a.fix.course+turn
                let dx = f.point.x-a.fix.point.x, dy = f.point.y-a.fix.point.y
                let forward = dx*cos(heading)+dy*sin(heading)
                let lateral = abs(dx*sin(heading)-dy*cos(heading))
                if forward < -12 || lateral > 21+0.38*walked { return false }
            }
        }
        return true
    }

    mutating func update(_ raw:[MagneticDTW.Fix], yaw:Double,
                         time:Double = ProcessInfo.processInfo.systemUptime) {
        accepted = nil
        rejected = false
        var fixes = raw
        if let a = anchor {
            fixes = raw.filter { reachable($0,from:a,yaw:yaw,time:time) }
            rejected = !raw.isEmpty && fixes.isEmpty
            // Keep dead reckoning intact while investigating a displaced match.
            if let p = position {
                let close = fixes.filter { distance(p,$0.point)<40 && graph.grid.clear(p,$0.point) }
                if !close.isEmpty {
                    fixes = close
                    pending = nil
                } else if fixes.count == 1, let candidate = fixes.first {
                    if let old = pending, time-old.time < 4, odometer-old.odometer >= 12,
                       reachable(candidate,from:old,yaw:yaw,time:time) {
                        tracks.removeAll()
                        pending = nil
                    } else {
                        pending = Anchor(fix:candidate,yaw:yaw,time:time,odometer:odometer)
                        fixes = []; rejected = true
                    }
                } else {
                    pending = nil
                    rejected = !raw.isEmpty
                    fixes = []
                }
            }
        }
        fuse(fixes,yaw:yaw,time:time)
        guard fixes.count == 1, let f = fixes.first, position != nil,
              tracks[0].misses == 0 else { return }
        accepted = f
        anchor = Anchor(fix:f,yaw:yaw,time:time,odometer:odometer)
        pending = nil
    }

    private mutating func fuse(_ fixes:[MagneticDTW.Fix], yaw:Double,time:Double) {

        ambiguous = fixes.count > 1
        var used = Set<Int>()
        for i in tracks.indices {
            guard let p = tracks[i].filter.position else { continue }
            let previous = tracks[i].previous
            let options = fixes.indices.filter {
                !used.contains($0) && graph.grid.clear(p,fixes[$0].point)
                    && reachable(fixes[$0],from:previous,yaw:yaw,time:time)
            }
            let closest = options.min { distance(p,fixes[$0].point)<distance(p,fixes[$1].point) }
            if let j = closest, distance(p,fixes[j].point)<40,
               tracks[i].filter.correct(fixes[j],yaw) {
                tracks[i].previous = Anchor(fix:fixes[j],yaw:yaw,time:time,odometer:odometer)
                tracks[i].hits += 1; tracks[i].misses = 0; used.insert(j)
            } else {
                tracks[i].misses += 1
            }
        }
        tracks.removeAll { $0.misses >= 7 || ($0.misses >= 3 && (!fixes.isEmpty || $0.hits < 2)) }
        for j in fixes.indices where !used.contains(j) && tracks.count < 5 {
            var f = PedestrianFilter(grid:graph.grid,network:graph,cameraMotion:cameraMotion)
            if f.correct(fixes[j],yaw) {
                let initial = Anchor(fix:fixes[j],yaw:yaw,time:time,odometer:odometer)
                tracks.append(Track(filter:f,previous:initial))
            }
        }
    }
}

// The two taps are PNG pixels. Convert to the CSV coordinate system once,
// then rotate ARKit displacement about the first tracked camera position.
private struct ManualAlignment {
    let start: CGPoint
    let direction: CGPoint
    private var anchor: CGPoint?
    private var angle = 0.0

    init(pixel:CGPoint, toward:CGPoint, origin:CGPoint) {
        start = CGPoint(x:origin.x+pixel.x,y:origin.y+pixel.y)
        direction = CGPoint(x:toward.x-pixel.x,y:toward.y-pixel.y)
    }

    mutating func project(_ position:CGPoint,forward:CGPoint) -> CGPoint? {
        if anchor == nil {
            guard hypot(forward.x,forward.y)>0.25, hypot(direction.x,direction.y)>0 else { return nil }
            angle = atan2(Double(direction.y),Double(direction.x))-atan2(Double(forward.y),Double(forward.x))
            anchor = position
        }
        guard let a = anchor else { return nil }
        let dx = Double(position.x-a.x)*39.37007874, dy = Double(position.y-a.y)*39.37007874
        return CGPoint(x:start.x+dx*cos(angle)-dy*sin(angle),y:start.y+dx*sin(angle)+dy*cos(angle))
    }
}

private struct RelativeMotion {
    var anchor: CGPoint?
    var last = 0.0
    var zero: Double?
    mutating func consume(_ p:CGPoint,_ t:Double) -> (Double,Double)? {
        defer { last = t }
        guard let a = anchor, t-last < 0.55, t>last else { anchor = p; return nil }
        let length = distance(p,a)
        guard length >= 0.24 else { return nil }
        anchor = p
        guard length <= 1.1 else { return nil }
        let direction: Double = atan2(Double(p.y-a.y),Double(p.x-a.x))
        if zero == nil { zero = direction }
        let delta = direction-(zero ?? direction)
        return (atan2(sin(delta),cos(delta)),length*39.37007874)
    }
}

private struct NavInput: Codable {
    let timestamp: Double
    let gravity, acceleration, gyro, field: SIMD3<Double>
    let x, y: Double
    let calibrated: Bool
    let reference: CGPoint?
    let delta: SIMD2<Double>?
    let lost: Bool
}

private struct NavEvent: Codable {
    let timestamp: Double
    let candidates: [CGPoint]
    let accepted, filtered, reference: CGPoint?
    let decision: String
    let rawMeters, filteredMeters: Double?
}

private final class NavLog {
    struct Settings: Codable {
        let site: String
        let assisted: Bool
        let cm: Int
        let origin: CGPoint
        let width, height: Int
    }
    let url: URL
    private let csv, journal: FileHandle
    private let encoder = JSONEncoder()
    private var rows = Data(), entries = Data()
    private let clock = DateFormatter()

    init(folder:URL, settings:Settings, header:String) throws {
        let name = "NavTest_" + UUID().uuidString
        url = folder.appendingPathComponent(name+".jsonl")
        let table = url.deletingPathExtension().appendingPathExtension("csv")
        try Data((header+",ARKitXY\n").utf8).write(to:table)
        try (encoder.encode(settings)+Data([10])).write(to:url)
        csv = try FileHandle(forWritingTo:table)
        journal = try FileHandle(forWritingTo:url)
        try csv.seekToEnd()
        try journal.seekToEnd()
        clock.locale = Locale(identifier:"en_US_POSIX")
        clock.dateFormat = "dd-MMM-yyyy HH:mm:ss.SSS"
    }

    func append<T:Encodable>(_ value:T) throws {
        entries.append(try encoder.encode(value))
        entries.append(10)
    }

    func record(_ input:NavInput, angles:[Double], quaternion:[Double], point:CGPoint?) throws {
        try append(input)
        var cells = [clock.string(from:Date())]
        for v in [input.gravity+input.acceleration,input.acceleration,input.gyro] {
            cells += [String(v.x),String(v.y),String(v.z)]
        }
        cells += angles.map { String($0) }
        let b = input.field
        cells += ["","",String(b.x),String(b.y),String(b.z),"","",""]
        cells += quaternion.map { String($0) }
        cells += [point.map { String(Double($0.x)) } ?? "",point.map { String(Double($0.y)) } ?? "","","",""]
        cells.append(input.reference.map { "\($0.x)|\($0.y)" } ?? "")
        rows.append(contentsOf:(cells.joined(separator:",")+"\n").utf8)
        if entries.count >= 16384 { try flush() }
    }

    func flush() throws {
        try csv.write(contentsOf:rows)
        rows.removeAll(keepingCapacity:true)
        try journal.write(contentsOf:entries)
        entries.removeAll(keepingCapacity:true)
    }

    static func read(_ url:URL,site:String,origin:CGPoint,width:Int,height:Int) throws -> (Settings,[NavInput]) {
        let decoder = JSONDecoder()
        let lines = try Data(contentsOf:url).split(separator:10)
        guard let first = lines.first else { throw CocoaError(.fileReadCorruptFile) }
        let settings = try decoder.decode(Settings.self,from:first)
        guard settings.site == site, settings.origin == origin, settings.width == width,
              settings.height == height else { throw CocoaError(.fileReadCorruptFile) }
        var inputs = [NavInput]()
        for line in lines.dropFirst() {
            if let input = try? decoder.decode(NavInput.self,from:line) { inputs.append(input) }
            else { _ = try decoder.decode(NavEvent.self,from:line) }
        }
        guard !inputs.isEmpty else { throw CocoaError(.fileReadCorruptFile) }
        return (settings,inputs)
    }
}

private final class Navigator: ObservableObject {
    private var log: NavLog?
    private var cameraLost = false
    private var playback: Timer?
    @Published var reference: CGPoint?
    @Published var playing = false
    @Published var lastLog: URL?
    @Published var logStatus = ""

    func findLog(_ site:String) {
        lastLog = UserDefaults.standard.string(forKey:site+".navTest").flatMap { name in
            let folder = FileManager.default.urls(for:.documentDirectory,in:.userDomainMask)[0]
            let file = folder.appendingPathComponent(name)
            return FileManager.default.fileExists(atPath:file.path) ? file : nil
        }
    }

    private func play(_ inputs:[NavInput],_ routes:[[MagneticDTW.Sample]],_ id:UUID) {
        var index = 0, pairs = 0
        var sum = 0.0
        playback = Timer.scheduledTimer(withTimeInterval:0.04,repeats:true) { [weak self] timer in
            guard let self = self, self.token == id else { timer.invalidate(); return }
            guard !self.working else { return }
            if index == inputs.count {
                self.stop()
                self.message = pairs == 0 ? "Повтор завершён · нет пар" :
                    String(format:"Повтор · средняя ошибка %.2f м (%d пар)",sum/Double(pairs),pairs)
                return
            }
            for _ in 0..<8 where index < inputs.count {
                let input = inputs[index]
                index += 1
                if input.lost { self.lostCamera() }
                if self.reference != input.reference { self.reference = input.reference }
                self.update(input,routes,id)
                if index % 10 == 0, let p = self.point, let q = input.reference {
                    sum += distance(p,q)*0.0254
                    pairs += 1
                }
                if self.working { break }
            }
        }
    }

    @Published var traveled = 0.0
    var assisted = false
    var relativeStep: (Double,Double)?
    var compare: (([MagneticDTW.Fix]) -> Void)?
    func lostCamera() {
        cameraLost = true
        guard assisted else { return }
        relativeStep = nil
        if moving || point != nil {
            moving = false; epoch += 1; interval = []; window = []
            point = nil; strong = false; tracker?.tracks = []; route()
        }
        message = "Жду привязку камеры"
    }

    @Published var running = false
    @Published var message = "Выберите длину шага и начните движение"
    @Published var point: CGPoint?
    @Published var count = 0
    @Published var steps = 0
    @Published var cm = 70
    @Published var graph: RouteGraph?
    @Published var goal: CGPoint?
    @Published var line = [CGPoint]()
    @Published var calibrated = false
    @Published var strong = false
    private var correction = SIMD2<Double>.zero
    private var searches = 0
    private var tracker: Tracker?
    private var bias = StaticBias()
    private var gate = StepGate()
    private var lastWalk = -10.0
    private var replay = [(Double,Double)]()
    private var gait = Gait()
    private var token = UUID()
    private let motion = CMMotionManager()
    private let queue = DispatchQueue(label:"scanner.dtw",qos:.userInitiated)
    private var window = [SIMD2<Double>]()
    private var working = false
    private var interval = [SIMD2<Double>]()
    private var moving = false
    private var lastSample = 0.0
    private var size = 25
    private var nextSearch = 25
    private var samples = 0
    private var epoch = 0

    func route() {
        if let p = point, let target = goal { line = graph?.path(p,target) ?? [] }
        else { line = [] }
    }

    func stop() {
        playback?.invalidate()
        playback = nil
        playing = false
        reference = nil
        cameraLost = false
        do { try log?.flush() } catch { logStatus = "Ошибка сохранения теста" }
        log = nil
        token = UUID()
        running = false
        motion.stopDeviceMotionUpdates()
        interval = []; window = []; gait = Gait(); steps = 0
        relativeStep = nil; traveled = 0
        correction = .zero; searches = 0
        bias = StaticBias(); gate = StepGate(); lastWalk = -10; replay = []
        calibrated = false; strong = false
        graph = nil; tracker = nil; point = nil; goal = nil; line = []
        moving = false; working = false; lastSample = 0
        size = 25; nextSearch = 25; samples = 0
        message = "Поиск остановлен"
    }

    func start(site:String,folder:URL,image:UIImage,header:String? = nil,source:URL? = nil) {
        stop()
        logStatus = ""
        guard source != nil || (motion.isDeviceMotionAvailable && motion.isMagnetometerAvailable), let cg = image.cgImage else {
            message = "Нет карты или датчиков"; return
        }
        let d = UserDefaults.standard
        let origin = CGPoint(x:d.double(forKey:site+".ox"),y:d.double(forKey:site+".oy"))
        count = 0
        running = true
        playing = source != nil
        let bodyWidth = PlanMask.widthCM
        message = "Проверяю проходы и строю граф…"
        let id = token
        queue.async {
            guard let map = PlanMask.read(cg) else {
                DispatchQueue.main.async {
                    if self.token == id { self.stop(); self.message = "Ошибка чтения плана" }
                }
                return
            }
            let grid = WalkGrid(w:map.w,h:map.h,pixels:map.clearance(bodyWidth),origin:origin)
            let recording: (NavLog.Settings,[NavInput])?
            do {
                recording = try source.map { try NavLog.read($0,site:site,origin:origin,width:map.w,height:map.h) }
            } catch {
                DispatchQueue.main.async {
                    if self.token == id { self.stop(); self.message = "Проверьте журнал и размеры плана" }
                }
                return
            }
            let routes: [[MagneticDTW.Sample]]
            do {
                var indexed = try MagneticIndex.load(folder:folder,site:site)
                MagneticDTW.assess(&indexed)
                routes = indexed
            } catch {
                DispatchQueue.main.async {
                    guard self.token == id else { return }
                    self.stop()
                    self.message = "Не удалось обновить магнитную базу SQLite"
                }
                return
            }
            var network = RouteGraph(grid:grid)
            for r in routes { network.add(r) }
            network.measure(routes)
            let built = network
            DispatchQueue.main.async {
                guard self.token == id else { return }
                self.count = routes.count
                guard !built.nodes.isEmpty else {
                    self.stop()
                    self.message = "Нет доступных маршрутов. Проверьте CSV и ширину проходов."
                    return
                }
                if let settings = recording?.0 {
                    self.assisted = settings.assisted
                    self.cm = settings.cm
                }
                self.graph = built
                self.tracker = Tracker(graph:built,cameraMotion:self.assisted)
                self.message = "Идите по записанному маршруту"
                if let recording = recording {
                    self.play(recording.1,routes,id)
                    return
                }
                if let header = header {
                    do {
                        let settings = NavLog.Settings(site:site,assisted:self.assisted,cm:self.cm,origin:origin,width:map.w,height:map.h)
                        let log = try NavLog(folder:folder,settings:settings,header:header)
                        self.log = log
                        self.lastLog = log.url
                        UserDefaults.standard.set(log.url.lastPathComponent,forKey:site+".navTest")
                    } catch { self.stop(); self.message = "Не удалось создать CSV теста"; return }
                }
                self.motion.deviceMotionUpdateInterval = 0.02
                self.motion.startDeviceMotionUpdates(using:.xArbitraryCorrectedZVertical,to:.main) { [weak self] data,_ in
                    guard let self = self, self.token == id, let data = data else { return }
                    let g = data.gravity, a = data.userAcceleration, r = data.rotationRate
                    let attitude = data.attitude, m = attitude.rotationMatrix, q = attitude.quaternion
                    let b = data.magneticField.field
                    let input = NavInput(timestamp:data.timestamp,gravity:SIMD3(g.x,g.y,g.z),
                        acceleration:SIMD3(a.x,a.y,a.z),gyro:SIMD3(r.x,r.y,r.z),field:SIMD3(b.x,b.y,b.z),
                        x:m.m21-m.m31,y:m.m22-m.m32,calibrated:data.magneticField.accuracy != .uncalibrated,
                        reference:self.reference,delta:self.relativeStep.map { SIMD2($0.0,$0.1) },lost:self.cameraLost)
                    self.relativeStep = nil
                    self.cameraLost = false
                    self.update(input,routes,id)
                    do {
                        try self.log?.record(input,angles:[attitude.roll,attitude.pitch,attitude.yaw],
                            quaternion:[q.x,q.y,q.z,q.w],point:self.point)
                    } catch { self.stop(); self.logStatus = "Ошибка записи теста" }
                }
            }
        }
    }

    private func update(_ data:NavInput,_ routes:[[MagneticDTW.Sample]],_ id:UUID) {
        let g = data.gravity, gravity = g, acceleration = data.acceleration, gyro = data.gyro
        let t = data.timestamp, x = data.x, y = data.y
        if bias.update(t,gyro,acceleration,gravity,idle:!moving && t-gait.step>1.15) {
            gait.ekf.recalibrated()
            if !calibrated { calibrated = true }
        }
        let u = acceleration-bias.accel, w = gyro-bias.gyro
        let vertical = -(u.x*g.x+u.y*g.y+u.z*g.z)
        let rate = w.x*g.x+w.y*g.y+w.z*g.z
        let spin = sqrt(w.x*w.x+w.y*w.y+w.z*w.z)
        let lateral = sqrt(max(0,u.x*u.x+u.y*u.y+u.z*u.z-vertical*vertical))
        let peak = gait.update(t,vertical,rate,spin,hypot(x,y)>0.5 ? atan2(-y,x) : nil)
        let delta = data.delta.map { ($0.x,$0.y) }
        let accepted = assisted ? (delta == nil ? 0 : 1) : gate.observe(t,peak,lateral,spin)
        if t-lastWalk > 1.15 && moving {
            interval = []; moving = false; epoch += 1
            message = "Стоим · позиция зафиксирована"
        }
        if accepted > 0 {
            lastWalk = t
            window += interval
            samples += interval.count
            interval = []
            if window.count > 75 { window.removeFirst(window.count-75) }
            if !assisted { steps += accepted }
            moving = true
            let yaw = delta?.0 ?? gait.heading
            let length = delta?.1 ?? (Double(cm)*gait.ekf.scale/2.54)
            traveled += length*0.0254*Double(accepted)
            for _ in 0..<accepted {
                tracker?.advance(yaw,length)
                if working { replay.append((yaw,length)) }
            }
            if tracker?.position == nil { gait.ekf.resetAnchor() }
            point = tracker?.position
            strong = tracker?.strong ?? false
            route()
            message = point == nil ? "Поиск · окно \(size/5) с" : (assisted ? "Движение по ARKit" : "Движение по шагам")
            guard !working, window.count >= size, samples >= nextSearch, let snapshot = tracker else { return }
            let query = window.suffix(size).map { $0 + correction }, generation = epoch
            let grid = snapshot.graph.grid
            // Periodic global search allows recovery from a wrong aisle.
            searches += 1
            let prior = compare == nil && strong && searches % 5 != 0 ? point : nil
            let evaluate = compare
            working = true; replay = []; nextSearch = samples+5
            queue.async {
                let fixes = MagneticDTW.matches(query,in:routes,grid:grid,prior:prior)
                var result = snapshot
                result.update(fixes,yaw:yaw,time:t)
                let corrected = result
                DispatchQueue.main.async {
                    guard self.token == id else { return }
                    self.working = false
                    let valid = self.epoch == generation && self.moving && self.replay.count <= 12
                    if let log = self.log {
                        func meters(_ p:CGPoint?) -> Double? {
                            guard let p = p, let q = data.reference else { return nil }
                            return distance(p,q)*0.0254
                        }
                        let decision = !valid ? "stale" : corrected.rejected ? "path_conflict_or_pending" :
                            corrected.accepted != nil ? "accepted" : fixes.isEmpty ? "no_match" : "unconfirmed"
                        let event = NavEvent(timestamp:t,candidates:fixes.map { $0.point },
                            accepted:valid ? corrected.accepted?.point : nil,filtered:valid ? corrected.position : nil,
                            reference:data.reference,decision:decision,rawMeters:fixes.count == 1 ? meters(fixes.first?.point) : nil,
                            filteredMeters:valid ? meters(corrected.position) : nil)
                        do { try log.append(event) } catch { self.logStatus = "Ошибка журнала DTW" }
                    }
                    guard valid else { return }
                    evaluate?(fixes)
                    self.tracker = corrected
                    for (angle,stride) in self.replay { self.tracker?.advance(angle,stride) }
                    self.point = self.tracker?.position
                    self.strong = self.tracker?.strong ?? false
                    self.route()
                    // Estimate residual differences against the reference phone only
                    // from confirmed, unambiguous global matches. Session-local.
                    if prior == nil, fixes.count == 1, let f = corrected.accepted, self.strong, f.error < 0.22 {
                        let adjusted = self.correction + f.residual*0.2
                        self.correction = SIMD2(min(8,max(-8,adjusted.x)),min(5,max(-5,adjusted.y)))
                    }
                    if !self.assisted, fixes.count == 1, let f = corrected.accepted, self.strong, self.replay.isEmpty {
                        self.gait.ekf.observe(f,step:self.steps,nominal:Double(self.cm)/2.54,grid:grid)
                    }
                    if corrected.rejected {
                        self.size = 25
                        self.message = "DTW противоречит пути · перепроверяю"
                    } else if fixes.count != 1 && corrected.accepted == nil {
                        let longest = routes.map(\.count).max() ?? 25
                        self.size = self.size >= min(75,longest) && fixes.isEmpty ? 25 : min(75,longest,self.size+25)
                        self.message = fixes.isEmpty ? "Нет совпадения · окно \(self.size/5) с" :
                            "Вариантов · \(fixes.count) · окно \(self.size/5) с"
                    } else {
                        self.size = 25
                        self.message = self.strong ? "Магнитная привязка" : "Проверяю совпадение"
                    }
                }
            }
        }
        guard moving, t-lastSample >= 0.19 else { return }
        lastSample = t
        guard data.calibrated else {
            interval = []; window = []; epoch += 1
            message = "Ожидаю калибровку компаса"; return
        }
        let b = data.field
        let sample = MagneticDTW.features(b.x,b.y,b.z,g.x,g.y,g.z)
        if sample.x > 1 && sample.y.isFinite { interval.append(sample) }

    }
}

private struct MapCamera {
    let origin: CGPoint
    let scale: CGFloat
    let rect: CGRect

    init(size:CGSize, plan:CGSize, origin:CGPoint, focus:CGPoint?, meters:CGFloat) {
        self.origin = origin
        let fit = min(size.width/plan.width,size.height/plan.height)
        let k = max(0.0001,fit,focus == nil ? 0 : size.width/(meters*39.37))
        scale = k
        let p = focus ?? CGPoint(x:origin.x+plan.width/2,y:origin.y+plan.height/2)
        rect = CGRect(x:size.width/2-(p.x-origin.x)*k,y:size.height/2-(p.y-origin.y)*k,
                      width:plan.width*k,height:plan.height*k)
    }
    func screen(_ p:CGPoint) -> CGPoint {
        CGPoint(x:rect.minX+(p.x-origin.x)*scale,y:rect.minY+(p.y-origin.y)*scale)
    }
    func world(_ p:CGPoint) -> CGPoint {
        CGPoint(x:origin.x+(p.x-rect.minX)/scale,y:origin.y+(p.y-rect.minY)/scale)
    }
}

// Interpolate the camera only. Sensor updates and route calculations stay discrete.
private struct MovingPlan: View, Animatable {
    let image: UIImage
    let reference: CGPoint?
    let setupStart: CGPoint?
    let setupEnd: CGPoint?
    let coverage: Bool
    let graph: RouteGraph?
    let goal: CGPoint?
    let line: [CGPoint]
    let position: CGPoint?
    let following: Bool
    let meters: CGFloat
    var focus: CGPoint
    let select: (CGPoint) -> Void

    var animatableData: AnimatablePair<CGFloat,CGFloat> {
        get { AnimatablePair(focus.x,focus.y) }
        set { focus = CGPoint(x:newValue.first,y:newValue.second) }
    }

    var body: some View {
        GeometryReader { proxy in
            let camera = MapCamera(size:proxy.size,plan:image.size,origin:graph?.grid.origin ?? .zero,
                                   focus:following ? focus : nil,meters:meters)
            Canvas { context,size in
                context.draw(Image(uiImage:image),in:camera.rect)
                if let graph = graph {
                    if coverage {
                        for tile in graph.tiles {
                            let corner = camera.screen(tile.0)
                            let side = 24*camera.scale
                            let rect = CGRect(x:corner.x,y:corner.y,width:side,height:side)
                            if rect.intersects(CGRect(origin:.zero,size:size)) {
                                let color:Color = tile.1 == 0 ? .red : (tile.1 == 1 ? .orange : .green)
                                context.fill(Path(rect.intersection(camera.rect)),with:.color(color.opacity(0.42)))
                            }
                        }
                    }
                    var network = Path()
                    let bounds = CGRect(origin:.zero,size:size).insetBy(dx:-3,dy:-3)
                    for i in graph.nodes.indices {
                        let a = camera.screen(graph.nodes[i])
                        for j in graph.edges[i] where j > i {
                            let b = camera.screen(graph.nodes[j])
                            let box = CGRect(x:min(a.x,b.x),y:min(a.y,b.y),
                                             width:abs(a.x-b.x)+1,height:abs(a.y-b.y)+1)
                            if bounds.intersects(box) {
                                network.move(to:a)
                                network.addLine(to:b)
                            }
                        }
                    }
                    context.stroke(network,with:.color(.teal.opacity(0.5)),lineWidth:2)
                    var path = Path()
                    path.addLines(line.map { camera.screen($0) })
                    context.stroke(path,with:.color(.orange),style:StrokeStyle(lineWidth:4,lineCap:.round,lineJoin:.round))
                    if let goal = goal {
                        let p = camera.screen(goal)
                        context.fill(Path(ellipseIn:CGRect(x:p.x-6,y:p.y-6,width:12,height:12)),with:.color(.red))
                    }
                }
                if let start = setupStart {
                    let a = camera.screen(start)
                    if let end = setupEnd {
                        let b = camera.screen(end)
                        let angle = atan2(b.y-a.y,b.x-a.x)
                        var arrow = Path()
                        arrow.move(to:a); arrow.addLine(to:b)
                        for offset in [CGFloat(-0.5),CGFloat(0.5)] {
                            arrow.move(to:b)
                            arrow.addLine(to:CGPoint(x:b.x-12*cos(angle+offset),y:b.y-12*sin(angle+offset)))
                        }
                        context.stroke(arrow,with:.color(.green),lineWidth:4)
                    }
                    let marker = Path(ellipseIn:CGRect(x:a.x-7,y:a.y-7,width:14,height:14))
                    context.fill(marker,with:.color(.green))
                    context.stroke(marker,with:.color(.white),lineWidth:2)
                }
                if let ref = reference {
                    let a = camera.screen(ref)
                    if let position = position {
                        var connector = Path()
                        connector.move(to:a)
                        connector.addLine(to:camera.screen(following ? focus : position))
                        context.stroke(connector,with:.color(.red),lineWidth:2)
                    }
                    let ring = CGRect(x:a.x-11,y:a.y-11,width:22,height:22)
                    context.stroke(Path(ellipseIn:ring),with:.color(.green),lineWidth:4)
                }
                if let position = position {
                    let p = following ? CGPoint(x:size.width/2,y:size.height/2) : camera.screen(position)
                    let dot = CGRect(x:p.x-8,y:p.y-8,width:16,height:16)
                    context.fill(Path(ellipseIn:dot.insetBy(dx:-7,dy:-7)),with:.color(.blue.opacity(0.20)))
                    context.fill(Path(ellipseIn:dot),with:.color(.blue))
                    context.stroke(Path(ellipseIn:dot),with:.color(.white),lineWidth:3)
                }
            }
            .contentShape(Rectangle())
            .onTapGesture { p in
                if camera.rect.contains(p) { select(camera.world(p)) }
            }
        }
        .background(Color.secondary.opacity(0.10))
        .clipShape(RoundedRectangle(cornerRadius:14))
    }
}

// Absolute AR coordinates are reserved for evaluation. Assisted mode shares only changes in motion.
private final class FieldTest: ObservableObject {
    @Published var reference: CGPoint?
    @Published var raw = ""
    private var relative = RelativeMotion()
    private var matches = 0, failed = 0, rejected = 0
    private var rawSum = 0.0
    func evaluator() -> ([MagneticDTW.Fix]) -> Void {
        let expected = reference
        return { [weak self] fixes in
            guard let self = self, let p = expected else { return }
            guard fixes.count == 1, let f = fixes.first else {
                self.rejected += 1
                self.raw = "DTW • нет однозначной точки"
                return
            }
            let error = distance(p,f.point)*0.0254
            self.matches += 1; self.rawSum += error
            if error > 2 { self.failed += 1 }
            self.raw = String(format:"DTW до фильтра • %.2f м",error)
        }
    }
    @Published var status = ""
    @Published var report = ""
    private var session: ARSession?
    private var start = 0.0, first:Double?, last = 0.0
    private var alignment: ManualAlignment?
    private var total = 0, pairs = 0, close = 0
    private var sum = 0.0, maximum = 0.0

    func begin(site:String,pixel:CGPoint,toward:CGPoint) {
        report = ""
        let d = UserDefaults.standard
        let origin = CGPoint(x:d.double(forKey:site+".ox"),y:d.double(forKey:site+".oy"))
        alignment = ManualAlignment(pixel:pixel,toward:toward,origin:origin)
        raw = ""; relative = RelativeMotion(); matches = 0; failed = 0; rejected = 0; rawSum = 0
        total = 0; pairs = 0; close = 0; sum = 0; maximum = 0; first = nil; last = 0
        let config = ARWorldTrackingConfiguration()
        config.worldAlignment = .gravity
        let ar = ARSession()
        session = ar
        start = ProcessInfo.processInfo.systemUptime
        status = "Стойте на старте, направьте телефон по стрелке"
        ar.run(config,options:[.resetTracking,.removeExistingAnchors])
    }

    func sample(_ locator:Navigator) {
        let grid = locator.graph?.grid
        guard let ar = session else { return }
        let now = ProcessInfo.processInfo.systemUptime

        guard let frame = ar.currentFrame, case .normal = frame.camera.trackingState,
              now-frame.timestamp < 0.5 else {
            relative = RelativeMotion()
            reference = nil; locator.lostCamera()
            status = "ARKit · ждём отслеживания, оставайтесь на месте"
            return
        }
        guard frame.timestamp > last else { return }
        last = frame.timestamp
        let columns = frame.camera.transform.columns
        let t = columns.3
        let position = CGPoint(x:Double(t.x),y:Double(t.z))
        // Optical axis in portrait. For a nearly horizontal screen use its top edge.
        var forward = CGPoint(x:-Double(columns.2.x),y:-Double(columns.2.z))
        if hypot(forward.x,forward.y)<0.4 {
            forward = CGPoint(x:Double(columns.1.x),y:Double(columns.1.z))
        }
        guard let p = alignment?.project(position,forward:forward), let grid = grid else { return }
        if locator.assisted {
            locator.relativeStep = relative.consume(CGPoint(x:Double(t.x),y:Double(t.z)),frame.timestamp)
        }
        let point = locator.point
        if point != nil && first == nil { first = now-start }
        reference = p; total += 1
        guard let point = point else { status = "ARKit готов · ждём синюю точку"; return }
        let error = distance(point,p)*0.0254
        sum += error; maximum = max(maximum,error); pairs += 1
        if error<=1 && grid.clear(point,p) { close += 1 }
        status = String(format:"ARKit • сейчас %.2f м · средняя %.2f м",error,sum/Double(pairs))
    }

    func finish() {
        guard let ar = session else { return }
        ar.pause(); session = nil; reference = nil; status = ""
        let summary = matches == 0 ? "DTW • нет точек, пропусков \(rejected)" :
            String(format:"DTW • средняя %.2f м · >2 м %d из %d · пропусков %d",rawSum/Double(matches),failed,matches,rejected)
        raw = ""
        guard pairs>0 else { report = "Нет пар ARKit и навигации\n"+summary; return }
        report = String(format:"Средняя %.2f м · макс. %.2f м\nПервая позиция %.1f с · пар %d из %d\nДо 1 м без преград · %d%% пар",
                        sum/Double(pairs),maximum,first ?? 0,pairs,total,100*close/pairs)+"\n"+summary
    }
}

private struct NavigationPanel: View {
    @StateObject private var test = FieldTest()
    @State private var mode = 0
    @State private var startPixel:CGPoint?
    @State private var toward:CGPoint?
    private var setup:Bool { testing && !locator.running }
    private var instruction:String {
        if startPixel == nil { return "1. Коснитесь места старта на плане" }
        if toward == nil { return "2. Укажите точку впереди по направлению телефона" }
        return "Встаньте на старт и направьте телефон по стрелке"
    }
    private var testing:Bool { mode != 0 }
    @State private var coverage = false
    private let tick = Timer.publish(every:0.2,on:.main,in:.common).autoconnect()

    @State private var follow = true
    @State private var meters: CGFloat = 10
    @GestureState private var pinch: CGFloat = 1

    private func map(_ image:UIImage) -> some View {
        let tracking = follow && locator.point != nil
        let span = min(40,max(3,meters/pinch))
        return MovingPlan(image:image,reference:locator.reference,
                          setupStart:setup ? startPixel : nil,setupEnd:setup ? toward : nil,coverage:coverage,graph:locator.graph,goal:locator.goal,line:locator.line,
                          position:locator.point,following:tracking,meters:span,focus:locator.point ?? .zero) { target in
            if setup {
                if let start = startPixel {
                    if distance(start,target)>2 { toward = target }
                } else { startPixel = target }
                return
            }
            guard let graph = locator.graph, let i = graph.nearest(target,limit:48) else { return }
            locator.goal = graph.nodes[i]
            locator.route()
        }
        .animation(.easeOut(duration:0.28),value:locator.point)
        .id(tracking)
        .simultaneousGesture(MagnificationGesture()
            .updating($pinch) { value,state,_ in if tracking { state = value } }
            .onEnded { value in if tracking { meters = min(40,max(3,meters/value)) } })
        .overlay(alignment:.topTrailing) {
            if tracking {
                VStack(spacing:0) {
                    Button { meters = max(3,meters/1.5) } label: {
                        Image(systemName:"plus").frame(width:44,height:44)
                    }.accessibilityLabel("Приблизить")
                    Divider().frame(width:32)
                    Button { meters = min(40,meters*1.5) } label: {
                        Image(systemName:"minus").frame(width:44,height:44)
                    }.accessibilityLabel("Отдалить")
                }.background(.regularMaterial,in:RoundedRectangle(cornerRadius:12)).padding(8)
            }
        }
    }

    @ObservedObject var recorder: LidarMagRecorder
    @StateObject private var locator = Navigator()
    @AppStorage("navigation.bodyWidthCM") private var bodyWidth = 45
    @State private var image: UIImage?
    @Environment(\.scenePhase) private var phase
    var body: some View {
        VStack(spacing:10) {
            HStack {
                Text("Навигация").font(.title2.bold())
                Spacer()
                Text(recorder.siteName).font(.headline).lineLimit(1)
            }
            if let image = image {
                if locator.running {
                    Picker("Вид карты",selection:$follow) {
                        Text("Весь план").tag(false)
                        Text("За мной").tag(true)
                    }.pickerStyle(.segmented)
                }
                map(image)
                if locator.running {
                    HStack {
                        Text(locator.assisted ? String(format:"Путь %.1f м",locator.traveled) : "Шаги · \(locator.steps)")
                        Spacer()
                        Button(coverage ? "Скрыть покрытие" : "Покрытие базы") {
                            coverage.toggle()
                            if coverage { follow = false }
                        }
                    }
                    if coverage { Text("Красный — нет записей · Оранжевый — 1 · Зелёный — 2+").font(.caption) }
                    Text(locator.goal == nil ? "Коснитесь линии графа для выбора цели" :
                        (locator.point == nil ? "Цель выбрана · ждём позицию" :
                            (locator.line.isEmpty ? "Нет связного пути" : "Путь к цели выделен оранжевым"))).font(.caption)
                } else {
                    Picker("Режим",selection:$mode) {
                        Text("Без камеры").tag(0)
                        Text("Проверка").tag(1)
                        Text("ARKit + DTW").tag(2)
                    }.pickerStyle(.segmented)
                    if testing {
                        HStack {
                            Text(instruction)
                            Spacer()
                            Button("Сбросить") { startPixel = nil; toward = nil }
                        }.font(.subheadline)
                        Text(mode == 2 ? "ARKit измеряет движение · синий старт по DTW" : "Синий маршрут независим от ARKit").font(.caption)
                    }
                    Stepper("Ширина человека · \(bodyWidth) см",value:$bodyWidth,in:0...90,step:5)
                    if mode != 2 { Stepper("Длина шага · \(locator.cm) см",value:$locator.cm,in:40...100,step:5) }
                }
                if locator.running {
                    Label(locator.point == nil ? "Поиск" : (locator.strong ? "Уверенная привязка" : "Приблизительно"),
                          systemImage:"circle.fill")
                        .foregroundColor(locator.point == nil ? .red : (locator.strong ? .green : .orange))
                    if testing || locator.playing { Text("Зелёный • ARKit    Синий • навигация").font(.caption) }
                    else { Text(locator.calibrated ? "Смещения датчиков учтены" : "Для калибровки замрите на 3 секунды")
                        .font(.caption) }
                }
                Text(locator.message).font(.headline)
                if !locator.logStatus.isEmpty { Text(locator.logStatus).foregroundColor(.red) }
                if locator.playing { Text("Повтор по текущей базе · до 4×") }
                if !locator.running, let file = locator.lastLog {
                    HStack {
                        Button("Повторить тест") {
                            test.report = ""
                            locator.compare = { _ in }
                            locator.start(site:recorder.siteName,folder:file.deletingLastPathComponent(),image:image,source:file)
                        }
                        ShareLink("CSV",item:file.deletingPathExtension().appendingPathExtension("csv"))
                        ShareLink("Журнал",item:file)
                    }.buttonStyle(.bordered)
                }
                if !test.raw.isEmpty { Text(test.raw).font(.caption) }
                if !test.status.isEmpty { Text(test.status).font(.caption.bold()) }
                if !locator.running && !test.report.isEmpty { Text(test.report).font(.footnote).textSelection(.enabled) }
                if locator.running { Text("Маршрутов в SQLite · \(locator.count)").font(.caption) }
                Button(locator.running ? "Остановить" : "Определить положение") {
                    if locator.running { test.finish(); locator.stop() }
                    else {
                        if testing {
                            guard let p = startPixel, let b = toward else { return }
                            test.begin(site:recorder.siteName,pixel:p,toward:b)
                        }
                        if !testing { test.status = ""; test.report = "" }
                        locator.assisted = mode == 2
                        locator.compare = testing ? test.evaluator() : nil
                        coverage = false; follow = !testing; locator.start(site:recorder.siteName,folder:recorder.siteFile("plan.png").deletingLastPathComponent(),image:image,header:testing ? recorder.navigationHeader() : nil)
                        if !locator.running { test.finish() }
                    }
                }.buttonStyle(.borderedProminent).disabled(setup && toward == nil)
                if !locator.running {
                    Text("Телефон перед собой · CSV должны быть привязаны к плану").font(.caption).foregroundColor(.secondary)
                }
            } else {
                Text("Выберите объект с сохранённой картой на вкладке «Сканер».")
            }
        }.multilineTextAlignment(.center).padding()
        .onAppear {
            locator.findLog(recorder.siteName)
            startPixel = nil; toward = nil
            image = UIImage(contentsOfFile:recorder.siteFile("plan.png").path)
        }
        .onReceive(tick) { _ in
            if locator.running && testing && !locator.playing {
                test.sample(locator)
                locator.reference = test.reference
                locator.compare = test.evaluator()
            }
        }
        .onChange(of:locator.running) { active in if !active { test.finish() } }
        .onDisappear { test.finish(); locator.stop() }
        .onChange(of:phase) { if $0 != .active { test.finish(); locator.stop() } }
    }
}

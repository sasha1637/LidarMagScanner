import QuickLook
import SwiftUI
import ARKit
import RealityKit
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
    @Published var showLidarMesh = true
    @Published var pointsCount = 0
    @Published var currentPos = "estX: 0 | estY: 0"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    // Все файлы последней записи (CSV + карта + сетка) для экспорта
    @Published var exportURLs: [URL] = []

    // Режим построения карты препятствий из сетки LiDAR
    @Published var buildMap = true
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
        if isRecording && frame.timestamp - lastPlanPoint >= 0.095 {
            lastPlanPoint = frame.timestamp
            let angle = mapRotationDeg * .pi/180
            if buildMap, case .normal = frame.camera.trackingState {
                let px = startEstX + (x*cos(angle)-z*sin(angle))*metersToInches
                let py = startEstY + (x*sin(angle)+z*cos(angle))*metersToInches
                pathPoints.append(CGPoint(x:px,y:py))
                cameraHeights.append(y)
                currentPos = "X \(Int(px.rounded()))  Y \(Int(py.rounded()))"
            }
            let forward = frame.camera.transform.columns.2
            let dx = -Double(forward.x), dy = -Double(forward.z)
            cameraAngle = hypot(dx,dy) > 0.15 ? atan2(dy,dx) + mapRotationDeg * .pi/180 : nil
            if buildMap && !rendering && frame.timestamp >= nextPreview {
                nextPreview = frame.timestamp + 0.85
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

    private enum Slice {
        static let low: Float = 0.50
        static let high: Float = 1.80

        static func intersects(_ bottom: Float, _ top: Float) -> Bool {
            top >= low && bottom <= high
        }

        // Отсекаем части треугольников и плоскостей за пределами слоя.
        static func clip(_ vertices: [SIMD3<Float>], floor: Float) -> [SIMD3<Float>] {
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
        let meshes = frame.anchors.compactMap { $0 as? ARMeshAnchor }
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
            let floorY: Float
            if floorYs.count >= 12 {
                floorY = LidarMagRecorder.median(floorYs)
            } else if !floors.isEmpty {
                floorY = LidarMagRecorder.median(floors.map { $0.transform.columns.3.y })
            } else {
                floorY = camH.isEmpty ? -1.35 : Float(LidarMagRecorder.median(camH)) - 1.35
            }

            // 2. Размер холста: как у плана / как в прошлый раз (дорисовка) / по габаритам
            var ox = 0.0, oy = 0.0, W = 0, H = 0
            if append, d.integer(forKey: site + ".w") > 0 {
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
                    for v in vertices where preview || abs(v.y-floorY) < 0.06 {
                        include(toMap(v.x,v.z))
                    }
                }
                if preview {
                    for plane in planes where plane.alignment == .vertical {
                        for vertex in plane.geometry.boundaryVertices {
                            let p = world(plane.transform,vertex)
                            include(toMap(p.x,p.z))
                        }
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
            // 3. Сетка: пол → проход, 0.50–1.80 м над полом → препятствие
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
                    guard c != ceilingRaw, Slice.intersects(bottom,top) else { continue }
                    let polygon = bottom >= Slice.low && top <= Slice.high
                        ? [u,v,w] : Slice.clip([u,v,w], floor: floorY)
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
                let ws = Slice.clip(boundary, floor: floorY)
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
            let axis = directions.axis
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
                    ctx.addLines(between:track)
                    ctx.strokePath()
                }
            }
            LidarMagRecorder.close(free, 7)
            LidarMagRecorder.close(obs, 5)
            LidarMagRecorder.open(obs, 3)

            let out = LidarMagRecorder.grayContext(W, H)
            out.setFillColor(gray: 0, alpha: 1); out.fill(CGRect(x: 0, y: 0, width: W, height: H))
            if append {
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
            if let cg = out.makeImage() {
                let plan = PlanPreview(image: UIImage(cgImage: cg), origin: CGPoint(x: ox,y: oy),
                                       estimatedFloor: estimated)
                DispatchQueue.main.async {
                    if self.generation == token { self.livePlan = plan }
                }
            }
            if preview { return }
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
                self.mapStatus = saved.isEmpty ? "Карта: ошибка сохранения" : "Карта готова: \(W)×\(H) px, плоскостей \(planes.count)"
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

struct ARCameraPreviewView: UIViewRepresentable {
let session: ARSession
let showMesh: Bool
func makeUIView(context: Context) -> ARView {
let arView = ARView(frame: .zero)
arView.automaticallyConfigureSession = false
arView.session = session
if showMesh {
arView.debugOptions.insert([.showSceneUnderstanding, .showAnchorGeometry])
}
return arView
}
func updateUIView(_ uiView: ARView, context: Context) {
if showMesh {
if !uiView.debugOptions.contains(.showSceneUnderstanding) {
uiView.debugOptions.insert([.showSceneUnderstanding, .showAnchorGeometry])
}
} else {
uiView.debugOptions.remove([.showSceneUnderstanding, .showAnchorGeometry])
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
    @State private var nearby = false

    var body: some View {
        VStack(spacing: 6) {
            HStack {
                Label("План сверху", systemImage: "map.fill").font(.headline)
                Spacer()
                Picker("Масштаб", selection: $nearby) {
                    Text("Весь").tag(false)
                    Text("Рядом").tag(true)
                }
                .pickerStyle(.segmented)
                .frame(width: 156)
            }
            if let plan = recorder.livePlan {
                Canvas { context, size in
                    let image = plan.image
                    let center = CGPoint(x: size.width/2, y: size.height/2)
                    let origin = plan.origin
                    let point = recorder.pathPoints.last ?? origin
                    let fit = min(size.width/image.size.width, size.height/image.size.height)
                    let scale = nearby ? min(size.width,size.height)/(6*39.37007874) : fit
                    let focus = nearby ? CGPoint(x: point.x-origin.x, y: point.y-origin.y)
                        : CGPoint(x: image.size.width/2, y: image.size.height/2)
                    let rect = CGRect(x: center.x-focus.x*scale, y: center.y-focus.y*scale,
                                      width: image.size.width*scale, height: image.size.height*scale)
                    context.draw(Image(uiImage: image).interpolation(.none), in: rect)
                    if recorder.showRoute && recorder.pathPoints.count > 1 {
                        var line = Path()
                        for (index,p) in recorder.pathPoints.enumerated() {
                            let q = CGPoint(x: rect.minX+(p.x-origin.x)*scale,
                                            y: rect.minY+(p.y-origin.y)*scale)
                            if index == 0 { line.move(to:q) } else { line.addLine(to:q) }
                        }
                        context.stroke(line, with:.color(.white),lineWidth:5)
                        context.stroke(line, with:.color(.blue),lineWidth:3)
                    }
                    if recorder.isRecording && !recorder.pathPoints.isEmpty {
                        let x = rect.minX + (point.x-origin.x)*scale
                        let y = rect.minY + (point.y-origin.y)*scale
                        if let angle = recorder.cameraAngle {
                            var arrow = Path()
                            arrow.move(to: CGPoint(x:x,y:y))
                            for a in [angle-0.35,angle+0.35] {
                                arrow.addLine(to: CGPoint(x:x+CGFloat(cos(a))*24,y:y+CGFloat(sin(a))*24))
                            }
                            arrow.closeSubpath()
                            context.fill(arrow, with: .color(.blue))
                        }
                        let dot = Path(ellipseIn: CGRect(x:x-6,y:y-6,width:12,height:12))
                        context.fill(dot, with: .color(.blue))
                        context.stroke(dot, with: .color(.white), lineWidth: 2)
                    }
                    let meter = scale * 39.37007874
                    if meter < size.width-64 {
                        let bar = CGRect(x:12,y:size.height-22,width:meter,height:3)
                        context.fill(Path(bar.insetBy(dx:-2,dy:-2)), with: .color(.white))
                        context.fill(Path(bar), with: .color(.black))
                        context.draw(Text("1 м").font(.caption.bold()).foregroundColor(.blue),
                                     at: CGPoint(x:bar.maxX+20,y:bar.midY))
                    }
                }
                .frame(height: 300)
                .background(Color(white: 0.87))
                .clipShape(RoundedRectangle(cornerRadius: 12))
                HStack(spacing: 10) {
                    ForEach(["Стены", "Мебель", "Не снято", "Проход"], id: \.self) { label in
                        HStack(spacing: 4) {
                            RoundedRectangle(cornerRadius: 3)
                                .fill(Color(white: label == "Стены" ? 0.10 : label == "Мебель" ? 0.48 : label == "Проход" ? 1 : 0.87))
                                .frame(width: 12,height: 12)
                                .overlay(RoundedRectangle(cornerRadius: 3).stroke(.gray.opacity(0.5)))
                            Text(label)
                        }
                    }
                }.font(.caption2)
                if plan.estimatedFloor {
                    Text("Высота пола приблизительная. Покажите пол камере.")
                        .font(.caption).foregroundColor(.orange)
                }
            } else {
                ProgressView("Покажите пол и стены")
                    .frame(maxWidth: .infinity, minHeight: 300)
            }
            Text(recorder.buildMap ? "Слой препятствий 50–180 см над полом" : "Синяя линия — маршрут · План защищён от изменений").font(.caption).foregroundColor(.secondary)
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
        }
        .tint(.teal)
        .onChange(of:tab) { value in
            if value != 0 { recorder.arSession.pause() }
        }
    }

    private var scanner: some View {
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
                ZStack(alignment:.topTrailing) {
                    ARCameraPreviewView(session:recorder.arSession,showMesh:recorder.buildMap && recorder.showLidarMesh)
                        .frame(height:busy ? 105 : 145).cornerRadius(16)
                    if recorder.buildMap {
                        Button { recorder.showLidarMesh.toggle() } label: {
                            Label("Сетка",systemImage:recorder.showLidarMesh ? "eye" : "eye.slash")
                                .font(.caption.bold()).padding(9).background(.black.opacity(0.62),in:Capsule())
                                .foregroundColor(.white)
                        }.padding(8)
                    }
                }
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
        .onAppear {
            UIApplication.shared.isIdleTimerDisabled = true
            if !busy { recorder.startPreview() }
        }
        .onDisappear { UIApplication.shared.isIdleTimerDisabled = false }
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

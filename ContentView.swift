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
    private var cameraHeights: [Double] = []
    
    // Стартовые координаты на карте в пикселях/дюймах и поворот маршрута
    @Published var startEstX: Double = 0
    @Published var startEstY: Double = 0
    @Published var mapRotationDeg: Double = 0
    @Published var siteName: String = "my" {
        didSet {
            if oldValue != siteName {
                appendMode = false
                refreshSiteMap()
            }
        }
    }
    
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
            // Дорисовка: ARKit узнаёт место по сохранённой карте и продолжает в той же системе координат
            if appendMode {
                isTrackingGood = false
                guard let data = try? Data(contentsOf: siteFile("worldmap")),
                      let map = try? NSKeyedUnarchiver.unarchivedObject(ofClass: ARWorldMap.self, from: data) else {
                    appendMode = false
                    mapStatus = "Не удалось загрузить карту ARKit"
                    return
                }
                config.initialWorldMap = map
                let d = UserDefaults.standard
                startEstX = d.double(forKey: siteName + ".sx")
                startEstY = d.double(forKey: siteName + ".sy")
                mapRotationDeg = d.double(forKey: siteName + ".rot")
            }
        }
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func siteFile(_ ext: String) -> URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent("site_\(siteName).\(ext)")
    }

    func start() {
        locationManager.requestWhenInUseAuthorization()
        locationManager.startUpdatingHeading()
        
        let deviceModel = getDeviceIdentifier()
        let header = "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,Pressure(kPa), relative Alt(m),(Device: \(deviceModel)) (Site: \(siteName))"
        
        logLines = [header]
        pointsCount = 0
        fileURL = nil
        exportURLs = []
        mapStatus = ""
        cameraHeights = []
        
        let offsetX = startEstX
        let offsetY = startEstY
        let angleRad = mapRotationDeg * .pi / 180.0
        let cosA = cos(angleRad)
        let sinA = sin(angleRad)
        
        pathPoints = [CGPoint(x: offsetX, y: offsetY)]
        
        // Перезапуск ARKit + LiDAR с нуля в точке старта (в режиме дорисовки сессия уже привязана к карте)
        if !(appendMode && buildMap) { startPreview() }
        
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

                // Высота камеры (для оценки уровня пола, если LiDAR не распознал пол)
                if count % 10 == 0 { self.cameraHeights.append(pos.y) }
                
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
        if buildMap {
            buildObstacleMap()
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

    private func saveToFile() {
        let csvString = logLines.joined(separator: "\n")
        let baseName = "ALB_\(Int(Date().timeIntervalSince1970))"
        lastBaseName = baseName
        let url = docsDir().appendingPathComponent(baseName + ".csv")
        do {
            try csvString.write(to: url, atomically: true, encoding: .utf8)
            DispatchQueue.main.async {
                self.fileURL = url
                self.exportURLs.insert(url, at: 0)
            }
        } catch {
            print("Ошибка сохранения: \(error.localizedDescription)")
        }
    }

    // MARK: - Чистая карта (PNG) из сетки и плоскостей LiDAR
    // Белое — проход, чёрное — стены/стеллажи/неизвестно. 1 px = 1 дюйм, координаты как у estX/estY.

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

    private func buildObstacleMap() {
        guard let frame = arSession.currentFrame else { mapStatus = "Карта: нет данных ARKit"; return }
        let meshes = frame.anchors.compactMap { $0 as? ARMeshAnchor }
        let planes = frame.anchors.compactMap { $0 as? ARPlaneAnchor }
        guard !meshes.isEmpty || !planes.isEmpty else { mapStatus = "Карта: LiDAR ничего не увидел"; return }
        mapStatus = "Строю карту..."
        savingMap = true
        let group = DispatchGroup()
        var canvas: (Int, Int, Double, Double)?
        let worldURL = siteFile("worldmap")
        let stagedMap = docsDir().appendingPathComponent(UUID().uuidString + ".tmp")
        let stagedPlan = docsDir().appendingPathComponent(UUID().uuidString + ".tmp")
        group.enter()
        arSession.getCurrentWorldMap { map, _ in
            defer { group.leave() }
            if let map = map, let data = try? NSKeyedArchiver.archivedData(withRootObject: map, requiringSecureCoding: true) {
                try? data.write(to: stagedMap, options: .atomic)
            }
        }

        let offX = startEstX, offY = startEstY
        let ang = mapRotationDeg * .pi / 180.0
        let cosA = cos(ang), sinA = sin(ang)
        let k = metersToInches
        let baseName = lastBaseName
        let camH = cameraHeights
        let track = appendMode ? Array(pathPoints.dropFirst()) : pathPoints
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
        DispatchQueue.global(qos: .userInitiated).async {
            defer { group.leave() }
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
            let floorY: Float = floorYs.count > 50 ? LidarMagRecorder.median(floorYs)
                : (!camH.isEmpty ? Float(LidarMagRecorder.median(camH)) - 1.35 : 0)

            // 2. Размер холста: как у плана / как в прошлый раз (дорисовка) / по габаритам
            var ox = 0.0, oy = 0.0, W = 0, H = 0
            if append, d.integer(forKey: site + ".w") > 0 {
                W = d.integer(forKey: site + ".w"); H = d.integer(forKey: site + ".h")
                ox = d.double(forKey: site + ".ox"); oy = d.double(forKey: site + ".oy")
            } else if let s = planSize, s.width > 0 {
                W = Int(s.width.rounded()); H = Int(s.height.rounded())
            } else {
                var xs = track.map { Double($0.x) }, ys = track.map { Double($0.y) }
                for wv in worldVerts { for v in wv where abs(v.y - floorY) < 0.06 { let m = toMap(v.x, v.z); xs.append(Double(m.x)); ys.append(Double(m.y)) } }
                ox = (xs.min() ?? 0) - 40; oy = (ys.min() ?? 0) - 40
                W = Int((xs.max() ?? 0) - ox + 40); H = Int((ys.max() ?? 0) - oy + 40)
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
            var directions = Directions()
            // 3. Сетка: пол → проход, 0.10–1.9 м над полом → препятствие
            for (ai, a) in meshes.enumerated() {
                let wv = worldVerts[ai], fs = a.geometry.faces, cls = a.geometry.classification
                for f in 0..<fs.count {
                    let (i0, i1, i2) = LidarMagRecorder.faceIndices(fs, f)
                    guard i0 < wv.count, i1 < wv.count, i2 < wv.count else { continue }
                    let c = cls.map { LidarMagRecorder.faceClass($0, f) } ?? 0
                    let h = (wv[i0].y + wv[i1].y + wv[i2].y) / 3 - floorY
                    if c == wallRaw {
                        let ids = [i0,i1,i2]
                        var longest: Segment?
                        for j in 0..<3 {
                            let u = wv[ids[j]], v = wv[ids[(j+1)%3]]
                            let edge = Segment(a: toMap(u.x,u.z), b: toMap(v.x,v.z))
                            // Вклад в гистограмму дают почти горизонтальные рёбра.
                            if CGFloat(abs(u.y-v.y))*CGFloat(k) <= edge.length*0.1764 {
                                directions.add(edge, wall: false)
                            }
                            if edge.length > (longest?.length ?? 0) { longest = edge }
                        }
                        if let edge = longest, edge.length >= 1, h > 0.06, h < 1.9 {
                            directions.walls.append(edge)
                        }
                        continue
                    }
                    let tgt: CGContext
                    if c == floorRaw || abs(h) < 0.06 { tgt = free }
                    else if h > 0.10 && h < 1.9 && c != ceilingRaw { tgt = obs }
                    else { continue }
                    tgt.move(to: toMap(wv[i0].x, wv[i0].z)); tgt.addLine(to: toMap(wv[i1].x, wv[i1].z))
                    tgt.addLine(to: toMap(wv[i2].x, wv[i2].z)); tgt.closePath()
                    if tgt === obs {
                        tgt.setLineWidth(2)
                        tgt.drawPath(using: .fillStroke)
                    } else { tgt.fillPath() }
                }
            }
            // Вертикальные плоскости задают направление даже без классификации.
            for p in planes where p.alignment == .vertical {
                let ws = p.geometry.boundaryVertices.map { world(p.transform, $0) }
                guard ws.count > 2 else { continue }
                let hs = ws.map { $0.y - floorY }
                let n = p.transform.columns.1
                var dx = -n.z, dz = n.x
                let len = (dx * dx + dz * dz).squareRoot(); guard len > 0.1 else { continue }
                dx /= len; dz /= len
                let ts = ws.map { $0.x * dx + $0.z * dz }
                let cx = ws.map { $0.x }.reduce(0, +) / Float(ws.count), cz = ws.map { $0.z }.reduce(0, +) / Float(ws.count)
                let t0 = cx * dx + cz * dz
                let a = toMap(cx + dx * ((ts.min() ?? 0) - t0), cz + dz * ((ts.min() ?? 0) - t0))
                let b = toMap(cx + dx * ((ts.max() ?? 0) - t0), cz + dz * ((ts.max() ?? 0) - t0))
                let visible = (hs.max() ?? 0) > 0.15 && (hs.min() ?? 9) < 1.9
                directions.add(Segment(a:a,b:b), wall: visible && p.classification == .wall)
                if visible && p.classification != .wall && p.classification != .door && p.classification != .window {
                    obs.setLineWidth(3)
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
                    DispatchQueue.main.async { self.mapStatus = "Не удалось прочитать прежний PNG в размере карты" }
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
                for x in 0..<W { rr[x] = fr[x] > 127 || rr[x] > 127 ? 255 : 0 }
            }
            // Заполняем только небольшие дыры до нанесения подтверждённых препятствий.
            LidarMagRecorder.regions(out, value: 0, removeBelow: 0.03*k*k)
            out.setFillColor(gray:0,alpha:1)
            LidarMagRecorder.furniture(obs, into: out, axis: axis, scale:k)
            out.saveGState()
            out.translateBy(x:-ox,y:-oy)
            out.setStrokeColor(gray:0,alpha:1)
            directions.drawWalls(out, axis:axis, scale:k)
            out.restoreGState()
            let cp = corridor.data!.assumingMemoryBound(to: UInt8.self)
            for y in 0..<H {
                let cr = cp + y*corridor.bytesPerRow, rr = rp + y*out.bytesPerRow
                for x in 0..<W where cr[x] > 127 { rr[x] = 255 }
            }
            LidarMagRecorder.regions(out, value: 255, removeBelow: 0.2*k*k)
            var saved: [URL] = []
            if let cg = out.makeImage(), let data = UIImage(cgImage: cg).pngData() {
                let url = dir.appendingPathComponent(baseName + "_plan.png")
                if (try? data.write(to: url)) != nil { saved.append(url) }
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
struct ContentView: View {
@StateObject private var recorder = LidarMagRecorder()
@State private var selectedItem: PhotosPickerItem?
@State private var tapMode: MapTapMode = .setStart
var body: some View {
ScrollView {
VStack(spacing: 10) {
ZStack(alignment: .topTrailing) {
ARCameraPreviewView(session: recorder.arSession, showMesh: recorder.showLidarMesh)
.frame(height: 140)
.cornerRadius(12)
.overlay(
RoundedRectangle(cornerRadius: 12)
.stroke(recorder.isTrackingGood ? Color.green : Color.orange, lineWidth: 2)
)
Button(action: { recorder.showLidarMesh.toggle() }) {
Text(recorder.showLidarMesh ? "Сетка LiDAR: ВКЛ" : "Сетка LiDAR: ВЫКЛ")
.font(.caption2).bold()
.padding(.horizontal, 8).padding(.vertical, 4)
.background(Color.black.opacity(0.65))
.foregroundColor(.white)
.cornerRadius(8)
}
.padding(6)
}
Text(recorder.trackingStatus)
.font(.caption).bold()
.padding(.horizontal, 10).padding(.vertical, 4)
.background(recorder.isTrackingGood ? Color.green.opacity(0.2) : Color.orange.opacity(0.2))
.foregroundColor(recorder.isTrackingGood ? .green : .orange)
.cornerRadius(8)
if recorder.floorplanImage != nil && !recorder.isRecording {
Picker("Режим клика", selection: $tapMode) {
Text("1. Ткнуть СТАРТ").tag(MapTapMode.setStart)
Text("2. Ткнуть НАПРАВЛЕНИЕ").tag(MapTapMode.setDirection)
}
.pickerStyle(.segmented)
}
FloorplanCanvasView(recorder: recorder, tapMode: $tapMode)
.frame(height: 250)
.background(Color.black.opacity(0.03))
.cornerRadius(12)
.overlay(
RoundedRectangle(cornerRadius: 12)
.stroke(Color.gray.opacity(0.3), lineWidth: 1)
)
HStack {
PhotosPicker(selection: $selectedItem, matching: .images) {
Label("Загрузить план", systemImage: "photo")
.font(.caption).bold()
.padding(.horizontal, 10).padding(.vertical, 6)
.background(Color.blue.opacity(0.15))
.cornerRadius(8)
}
.disabled(recorder.isRecording || recorder.savingMap)
.onChange(of: selectedItem) { newItem in
Task {
if let data = try? await newItem?.loadTransferable(type: Data.self),
let uiImage = UIImage(data: data) {
await MainActor.run {
recorder.floorplanImage = uiImage
tapMode = .setStart
}
}
}
}
Spacer()
Text("Угол: \(Int(recorder.mapRotationDeg))°")
.font(.caption).monospacedDigit()
Slider(value: $recorder.mapRotationDeg, in: 0...359, step: 1)
.frame(width: 125)
.disabled(recorder.isRecording || recorder.savingMap)
}
HStack(spacing: 8) {
VStack(alignment: .leading) {
Text("Start X (px)").font(.caption2).foregroundColor(.secondary)
TextField("0", value: $recorder.startEstX, format: .number)
.keyboardType(.numbersAndPunctuation)
.textFieldStyle(RoundedBorderTextFieldStyle())
}
VStack(alignment: .leading) {
Text("Start Y (px)").font(.caption2).foregroundColor(.secondary)
TextField("0", value: $recorder.startEstY, format: .number)
.keyboardType(.numbersAndPunctuation)
.textFieldStyle(RoundedBorderTextFieldStyle())
}
VStack(alignment: .leading) {
Text("Site").font(.caption2).foregroundColor(.secondary)
TextField("Site", text: $recorder.siteName)
.textFieldStyle(RoundedBorderTextFieldStyle())
}
}
.disabled(recorder.isRecording || recorder.savingMap)
Toggle(isOn: $recorder.buildMap) {
Text("Строить карту препятствий (LiDAR)")
.font(.caption).bold()
}
.disabled(recorder.isRecording || recorder.savingMap)
.onChange(of: recorder.buildMap) { _ in
if !recorder.buildMap { recorder.appendMode = false }
recorder.startPreview()
}
if recorder.buildMap {
Toggle(isOn: $recorder.appendMode) {
Text(recorder.hasSiteMap ? "Дорисовать карту «\(recorder.siteName)»" : "Дорисовать: карты «\(recorder.siteName)» ещё нет")
.font(.caption).bold()
}
.disabled(recorder.isRecording || recorder.savingMap || !recorder.hasSiteMap)
.onChange(of: recorder.appendMode) { _ in
recorder.startPreview()
}
Text("Плоскостей найдено: \(recorder.planesCount)")
.font(.caption2)
.foregroundColor(.secondary)
}
HStack {
Text(recorder.currentPos)
.font(.system(.subheadline, design: .monospaced)).bold()
Spacer()
Text("Строк: \(recorder.pointsCount)")
.font(.caption)
.foregroundColor(.secondary)
}
Button(action: {
UIApplication.shared.sendAction(#selector(UIResponder.resignFirstResponder), to: nil, from: nil, for: nil)
recorder.isRecording ? recorder.stop() : recorder.start()
}) {
Text(recorder.isRecording ? "ОСТАНОВИТЬ И СОХРАНИТЬ" : "НАЧАТЬ ЗАПИСЬ")
.bold()
.frame(maxWidth: .infinity)
.padding(.vertical, 12)
.background(recorder.isRecording ? Color.red : Color.blue)
.foregroundColor(.white)
.cornerRadius(12)
}
// В режиме дорисовки начинать только после того, как ARKit узнал место
.disabled(recorder.savingMap || (!recorder.isRecording && recorder.appendMode && !recorder.isTrackingGood))
if !recorder.mapStatus.isEmpty {
Text(recorder.mapStatus)
.font(.caption)
.foregroundColor(.secondary)
}
if !recorder.exportURLs.isEmpty, !recorder.isRecording {
ShareLink(items: recorder.exportURLs) {
Text(recorder.exportURLs.count > 1 ? "Экспортировать файлы на ПК (\(recorder.exportURLs.count))" : "Экспортировать CSV на ПК")
}
.padding(.vertical, 10)
.frame(maxWidth: .infinity)
.background(Color.green.opacity(0.15))
.cornerRadius(10)
}
}
.padding()
}
.onAppear {
UIApplication.shared.isIdleTimerDisabled = true
recorder.startPreview()
}
}
}

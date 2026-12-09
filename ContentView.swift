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
        let url = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
.appendingPathComponent(fileName)
do {
try csvString.write(to: url, atomically: true, encoding: .utf8)
DispatchQueue.main.async {
self.fileURL = url
}
} catch {
print("Ошибка сохранения: (error)")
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
arView.debugOptions.insert(.showSceneUnderstanding)
}
return arView
}
func updateUIView(_ uiView: ARView, context: Context) {
if showMesh {
if !uiView.debugOptions.contains(.showSceneUnderstanding) {
uiView.debugOptions.insert(.showSceneUnderstanding)
}
} else {
uiView.debugOptions.remove(.showSceneUnderstanding)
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
// Состояния зума и сдвига карты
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
// Зумируемый и сдвигаемый слой с картой и треком
ZStack(alignment: .topLeading) {
Image(uiImage: img)
.resizable()
.frame(width: dispW, height: dispH)
.position(x: geo.size.width / 2, y: geo.size.height / 2)
.onTapGesture { location in
guard !recorder.isRecording else { return }
// Пересчёт экранного клика в пиксели исходного изображения
let px = (location.x - baseOffsetX) / baseScale
let py = (location.y - baseOffsetY) / baseScale
guard px >= 0, px <= imgW, py >= 0, py <= imgH else { return }
if tapMode == .setStart {
recorder.startEstX = round(px)
recorder.startEstY = round(py)
recorder.pathPoints = [CGPoint(x: recorder.startEstX, y: recorder.startEstY)]
recorder.currentPos = "estX: (Int(recorder.startEstX)) | estY: (Int(recorder.startEstY))"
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
// Линия пройденного пути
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
// Точка старта + синяя стрелка направления движения вперёд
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
// Текущая позиция (красная точка)
if let last = recorder.pathPoints.last {
Circle()
.fill(Color.red)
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
// Кнопка сброса зума (1x)
if zoomScale > 1.01 || panOffset != .zero {
Button(action: {
withAnimation(.easeOut(duration: 0.2)) {
zoomScale = 1.0
lastZoomScale = 1.0
panOffset = .zero
lastPanOffset = .zero
}
}) {
Text("Сброс зума ((String(format: "%.1fx", zoomScale)))")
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
// 1. Окно камеры + 3D-сетка LiDAR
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
// Переключатель режима касания по карте (Старт / Направление)
if recorder.floorplanImage != nil && !recorder.isRecording {
Picker("Режим клика", selection: $tapMode) {
Text("1. Ткнуть СТАРТ").tag(MapTapMode.setStart)
Text("2. Ткнуть НАПРАВЛЕНИЕ").tag(MapTapMode.setDirection)
}
.pickerStyle(.segmented)
}
// 2. Зумируемый план магазина + живая отрисовка маршрута
FloorplanCanvasView(recorder: recorder, tapMode: $tapMode)
.frame(height: 250)
.background(Color.black.opacity(0.03))
.cornerRadius(12)
.overlay(
RoundedRectangle(cornerRadius: 12)
.stroke(Color.gray.opacity(0.3), lineWidth: 1)
)
// Кнопка загрузки плана и ползунок точной подстройки угла
HStack {
PhotosPicker(selection: $selectedItem, matching: .images) {
Label("Загрузить план", systemImage: "photo")
.font(.caption).bold()
.padding(.horizontal, 10).padding(.vertical, 6)
.background(Color.blue.opacity(0.15))
.cornerRadius(8)
}
.disabled(recorder.isRecording)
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
Text("Угол: (Int(recorder.mapRotationDeg))°")
.font(.caption).monospacedDigit()
Slider(value: $recorder.mapRotationDeg, in: 0...359, step: 1)
.frame(width: 125)
.disabled(recorder.isRecording)
}
// Координаты старта и название точки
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
.disabled(recorder.isRecording)
HStack {
Text(recorder.currentPos)
.font(.system(.subheadline, design: .monospaced)).bold()
Spacer()
Text("Строк: (recorder.pointsCount)")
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
if let url = recorder.fileURL, !recorder.isRecording {
ShareLink("Экспортировать CSV на ПК", item: url)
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

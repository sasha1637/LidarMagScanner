import SwiftUI
import ARKit
import RealityKit
import CoreMotion
import CoreLocation
import QuickLook
import PhotosUI
import UniformTypeIdentifiers
import Combine

enum TrackingCourseMode: String, CaseIterable, Identifiable {
    case roomCourse = "Курс помещения"
    case arkitAxes = "Оси ARKit"
    var id: String { rawValue }
}

class LidarMagRecorder: NSObject, ObservableObject, ARSessionDelegate, CLLocationManagerDelegate {
    let arSession = ARSession()
    private let motionManager = CMMotionManager()
    private let locationManager = CLLocationManager()
    private let motionQueue = OperationQueue()

    // 1 м = 39.37007874 дюйма (= 39.37007874 px на плане)
    private let metersToInches = 39.37007874

    // Пороги детектора шага + страховка по смещению ARKit
    private let minStepDistance: Double = 0.40       // м: отсекает топтание на месте
    private let maxStepDistance: Double = 1.10       // м: страховка от пропуска мягкого шага
    private let accelThresholdG: Double = 0.30       // g: проекция userAcceleration на гравитацию
    private let minStepInterval: TimeInterval = 0.35 // с: защита от двойного срабатывания

    @Published var isRecording = false
    @Published var pointsCount = 0
    @Published var stepsCount = 0
    @Published var currentPos = "estX: 0 | estY: 0"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    @Published private(set) var saveError: String?

    // Частота записи датчиков (50 или 100 Гц) и режим расчёта курса
    @Published var sampleRateHz: Double = 50
    @Published var courseMode: TrackingCourseMode = .roomCourse

    // Привязка исходных координат ARKit к системе координат площадки
    @Published var startEstX: Double = 0
    @Published var startEstY: Double = 0
    @Published var mapRotationDeg: Double = 0
    @Published var siteName: String = "my"

    // Точки обхода помещения (в координатах плана, дюймы/пиксели)
    @Published var hasPlan = false
    @Published var waypoints: [CGPoint] = []
    @Published var activeWaypointIndex = 0
    @Published var recordedTrack: [CGPoint] = []

    private var logLines: [String] = []
    private var activeRecording: UUID?
    private var latestPose: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var heldPose: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var lastStepTime: TimeInterval = -1
    private var rawMag: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var headings: (trueH: Double, magH: Double) = (0, 0)
    private var lockedWaypointIndex: Int = -1

    // Состояние курсового интегратора (курс помещения)
    private var roomX: Double = 0
    private var roomY: Double = 0
    private var basePlanHeadingRad: Double = -.pi / 2
    private var segmentStartYaw: Double?
    private var latestYaw: Double = 0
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
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    /// Угол отрезка плана в радианах (экранная система: +X вправо, +Y вниз)
    private func segmentHeadingRad(forTargetIndex idx: Int,
                                   startPoint: CGPoint,
                                   planWaypoints: [CGPoint],
                                   fallbackDeg: Double) -> Double {
        guard idx >= 0, idx < planWaypoints.count else {
            return (fallbackDeg - 90.0) * .pi / 180.0
        }
        let origin = idx == 0 ? startPoint : planWaypoints[idx - 1]
        let target = planWaypoints[idx]
        let dx = Double(target.x - origin.x)
        let dy = Double(target.y - origin.y)
        guard hypot(dx, dy) > 1 else {
            return (fallbackDeg - 90.0) * .pi / 180.0
        }
        return atan2(dy, dx)
    }

    /// Синхронизирует отображаемый угол mapRotationDeg с первым отрезком плана
    func syncRotationFromFirstWaypoint() {
        guard hasPlan, let first = waypoints.first else { return }
        let dx = Double(first.x) - startEstX
        let dy = Double(first.y) - startEstY
        guard hypot(dx, dy) > 1 else { return }
        let degrees = (atan2(dy, dx) * 180.0 / .pi + 90.0).rounded()
        mapRotationDeg = (degrees + 360.0).truncatingRemainder(dividingBy: 360.0)
    }

    /// Переход к следующей точке обхода прямо во время записи с перезахватом угла отрезка
    func advanceWaypoint() {
        guard hasPlan, !waypoints.isEmpty else { return }
        let next = min(activeWaypointIndex + 1, waypoints.count - 1)
        activeWaypointIndex = next
        let startPt = CGPoint(x: startEstX, y: startEstY)
        let wpCopy = waypoints
        let fallback = mapRotationDeg

        lock.lock()
        lockedWaypointIndex = next
        basePlanHeadingRad = segmentHeadingRad(forTargetIndex: next,
                                               startPoint: startPt,
                                               planWaypoints: wpCopy,
                                               fallbackDeg: fallback)
        segmentStartYaw = latestYaw
        lock.unlock()
    }

    func undoLastWaypoint() {
        guard !waypoints.isEmpty else { return }
        waypoints.removeLast()
        activeWaypointIndex = min(activeWaypointIndex, max(0, waypoints.count - 1))
        syncRotationFromFirstWaypoint()
    }

    func clearWaypoints() {
        waypoints.removeAll()
        activeWaypointIndex = 0
    }

    func start() {
        guard !isRecording else { return }
        locationManager.requestWhenInUseAuthorization()
        locationManager.startUpdatingHeading()

        let usePlan = hasPlan
        let wpCopy = waypoints
        let initialWp = (usePlan && !wpCopy.isEmpty) ? 0 : -1
        activeWaypointIndex = max(0, initialWp)
        recordedTrack = usePlan ? [CGPoint(x: startEstX, y: startEstY)] : []

        if usePlan && !wpCopy.isEmpty {
            syncRotationFromFirstWaypoint()
        }

        let offsetX = startEstX
        let offsetY = startEstY
        let selectedCourseMode = courseMode
        let startPt = CGPoint(x: offsetX, y: offsetY)
        let initialHeading = segmentHeadingRad(forTargetIndex: initialWp,
                                               startPoint: startPt,
                                               planWaypoints: usePlan ? wpCopy : [],
                                               fallbackDeg: mapRotationDeg)

        let angleRad = mapRotationDeg * .pi / 180.0
        let cosA = cos(angleRad)
        let sinA = sin(angleRad)
        let rateHz = sampleRateHz == 100 ? 100.0 : 50.0
        let interval = 1.0 / rateHz

        let deviceModel = getDeviceIdentifier()
        let modeLabel = usePlan ? "plan" : "sensors"
        let courseLabel = selectedCourseMode == .roomCourse ? "room" : "arkit"
        let header = "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,waypointIndex,Pressure(kPa),relative Alt(m),isStep,(Device: \(deviceModel)) (Site: \(siteName)) (Mode: \(modeLabel)) (Course: \(courseLabel)) (Hz: \(Int(rateHz)))"

        let recording = UUID()
        lock.lock()
        logLines = [header]
        latestPose = (0, 0, 0)
        heldPose = (0, 0, 0)
        lastStepTime = -1
        rawMag = (0, 0, 0)
        lockedWaypointIndex = initialWp
        roomX = offsetX
        roomY = offsetY
        basePlanHeadingRad = initialHeading
        segmentStartYaw = nil
        latestYaw = 0
        activeRecording = recording
        lock.unlock()

        pointsCount = 0
        stepsCount = 0
        fileURL = nil
        saveError = nil
        isTrackingGood = false
        trackingStatus = "Инициализация трекинга…"
        currentPos = "estX: \(Int(round(offsetX))) | estY: \(Int(round(offsetY)))"

        startPreview()
        motionQueue.maxConcurrentOperationCount = 1
        isRecording = true

        // Сырой некалиброванный магнитометр (50 или 100 Гц)
        if motionManager.isMagnetometerAvailable {
            motionManager.magnetometerUpdateInterval = interval
            motionManager.startMagnetometerUpdates(to: motionQueue) { [weak self] data, _ in
                guard let self = self, let m = data?.magneticField else { return }
                self.lock.lock()
                if self.activeRecording == recording {
                    self.rawMag = (m.x, m.y, m.z)
                }
                self.lock.unlock()
            }
        }

        // DeviceMotion (50 или 100 Гц) с удержанием координат между шагами (sample-and-hold)
        if motionManager.isDeviceMotionAvailable {
            motionManager.deviceMotionUpdateInterval = interval
            motionManager.startDeviceMotionUpdates(using: .xArbitraryCorrectedZVertical, to: motionQueue) { [weak self] motion, _ in
                guard let self = self, let m = motion else { return }

                let now = m.timestamp
                let ts = self.dateFormatter.string(from: Date())
                let yaw = m.attitude.yaw

                // Проекция пользовательского ускорения на вектор гравитации (не зависит от наклона телефона)
                let verticalAccel = abs(
                    m.userAcceleration.x * m.gravity.x +
                    m.userAcceleration.y * m.gravity.y +
                    m.userAcceleration.z * m.gravity.z
                )

                self.lock.lock()
                guard self.activeRecording == recording else {
                    self.lock.unlock()
                    return
                }
                self.latestYaw = yaw
                if self.segmentStartYaw == nil {
                    self.segmentStartYaw = yaw
                }
                let startYaw = self.segmentStartYaw ?? yaw
                let baseHeading = self.basePlanHeadingRad

                let livePos = self.latestPose
                let movedXZ = hypot(livePos.x - self.heldPose.x, livePos.z - self.heldPose.z)
                let intervalOK = self.lastStepTime < 0 || (now - self.lastStepTime) >= self.minStepInterval
                let isStepPeak = verticalAccel >= self.accelThresholdG && intervalOK

                let isStep: Int
                if (isStepPeak && movedXZ >= self.minStepDistance) || movedXZ >= self.maxStepDistance {
                    self.heldPose = livePos
                    self.lastStepTime = now
                    isStep = 1

                    if selectedCourseMode == .roomCourse {
                        let deltaYaw = yaw - startYaw
                        let planHeading = baseHeading - deltaYaw
                        let stepInches = movedXZ * self.metersToInches
                        self.roomX += cos(planHeading) * stepInches
                        self.roomY += sin(planHeading) * stepInches
                    }
                } else {
                    isStep = 0
                }

                let pos = self.heldPose
                let curRoomX = self.roomX
                let curRoomY = self.roomY
                let rMag = self.rawMag
                let hdg = self.headings
                let wpIdx = self.lockedWaypointIndex
                self.lock.unlock()

                let estXDouble: Double
                let estYDouble: Double
                if selectedCourseMode == .roomCourse {
                    estXDouble = curRoomX
                    estYDouble = curRoomY
                } else {
                    let dx = pos.x * self.metersToInches
                    let dy = pos.z * self.metersToInches
                    estXDouble = offsetX + (dx * cosA - dy * sinA)
                    estYDouble = offsetY + (dx * sinA + dy * cosA)
                }

                let estX = Int(round(estXDouble))
                let estY = Int(round(estYDouble))

                let accX = m.userAcceleration.x + m.gravity.x
                let accY = m.userAcceleration.y + m.gravity.y
                let accZ = m.userAcceleration.z + m.gravity.z

                let uAccX = m.userAcceleration.x
                let uAccY = m.userAcceleration.y
                let uAccZ = m.userAcceleration.z

                let gx = m.rotationRate.x
                let gy = m.rotationRate.y
                let gz = m.rotationRate.z

                let roll = m.attitude.roll
                let pitch = m.attitude.pitch

                let cMagX = m.magneticField.field.x
                let cMagY = m.magneticField.field.y
                let cMagZ = m.magneticField.field.z

                let q = m.attitude.quaternion

                let line = String(format: "%@,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.4f,%.4f,%.4f,%.4f,%.4f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f,%d,%d,%d,0.0000,0.0000,%d,",
                                  ts,
                                  accX, accY, accZ,
                                  uAccX, uAccY, uAccZ,
                                  gx, gy, gz,
                                  roll, pitch, yaw,
                                  hdg.trueH, hdg.magH,
                                  cMagX, cMagY, cMagZ,
                                  rMag.x, rMag.y, rMag.z,
                                  q.x, q.y, q.z, q.w,
                                  estX, estY, wpIdx, isStep)

                self.lock.lock()
                guard self.activeRecording == recording else {
                    self.lock.unlock()
                    return
                }
                self.logLines.append(line)
                let count = self.logLines.count - 1
                self.lock.unlock()

                let uiStride = rateHz == 100 ? 10 : 5
                if isStep == 1 || count % uiStride == 0 {
                    DispatchQueue.main.async {
                        self.lock.lock()
                        let isCurrent = self.activeRecording == recording
                        self.lock.unlock()
                        guard isCurrent else { return }
                        self.pointsCount = count
                        if isStep == 1 {
                            self.stepsCount += 1
                        }
                        self.currentPos = "estX: \(estX) | estY: \(estY)"
                        if usePlan && isStep == 1 {
                            self.recordedTrack.append(CGPoint(x: estXDouble, y: estYDouble))
                        }
                    }
                }
            }
        }
    }

    func stop() {
        guard isRecording else { return }
        lock.lock()
        activeRecording = nil
        let lines = logLines
        logLines = []
        lock.unlock()

        isRecording = false
        motionManager.stopDeviceMotionUpdates()
        motionManager.stopMagnetometerUpdates()
        locationManager.stopUpdatingHeading()
        pointsCount = lines.count - 1
        saveToFile(lines)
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

    private func docsDir() -> URL {
        FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
    }

    private func uniqueBase() -> String {
        let site = siteName.replacingOccurrences(of: "/", with: "-")
        let hz = sampleRateHz == 100 ? 100 : 50
        return "ALB_\(site)_\(hz)Hz_\(Int(Date().timeIntervalSince1970))_\(UUID().uuidString.prefix(6))"
    }

    private func saveToFile(_ lines: [String]) {
        let url = docsDir().appendingPathComponent(uniqueBase() + ".csv")
        do {
            try lines.joined(separator: "\n").write(to: url, atomically: true, encoding: .utf8)
            fileURL = url
        } catch {
            saveError = "Не удалось сохранить CSV. \(error.localizedDescription)"
        }
    }
}

private struct ARCameraPreviewView: UIViewRepresentable {
    let session: ARSession

    func makeUIView(context: Context) -> ARView {
        let view = ARView(frame: .zero)
        view.automaticallyConfigureSession = false
        view.session = session
        return view
    }

    func updateUIView(_ view: ARView, context: Context) {}
}

struct ContentView: View {
    @StateObject private var recorder = LidarMagRecorder()
    @State private var planImage: UIImage?
    @State private var selectedPhoto: PhotosPickerItem?
    @State private var showPlanImporter = false
    @State private var planError: String?
    @State private var planTool: PlanTool = .start

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    ARCameraPreviewView(session: recorder.arSession)
                        .frame(height: 165)
                        .clipShape(RoundedRectangle(cornerRadius: 12))
                    Label(recorder.trackingStatus, systemImage: recorder.isTrackingGood
                          ? "checkmark.circle" : "exclamationmark.circle")
                        .foregroundStyle(recorder.isTrackingGood ? Color.green : Color.orange)
                        .font(.subheadline)
                    HStack {
                        Text(recorder.currentPos)
                        Spacer()
                        Text("Шагов: \(recorder.stepsCount) | Строк: \(recorder.pointsCount)")
                    }
                    .font(.footnote.monospacedDigit())
                    Text(planImage == nil
                         ? "Режим: без плана (\(recorder.courseMode.rawValue), \(Int(recorder.sampleRateHz)) Гц)"
                         : "Режим: по плану, точек: \(recorder.waypoints.count) (\(recorder.courseMode.rawValue), \(Int(recorder.sampleRateHz)) Гц)")
                        .font(.caption)
                        .foregroundStyle(.secondary)
                }

                planSection

                Section("Площадка и частота") {
                    Picker("Курс движения", selection: $recorder.courseMode) {
                        ForEach(TrackingCourseMode.allCases) { mode in
                            Text(mode.rawValue).tag(mode)
                        }
                    }
                    .pickerStyle(.segmented)

                    Picker("Частота датчиков", selection: $recorder.sampleRateHz) {
                        Text("50 Гц").tag(50.0)
                        Text("100 Гц").tag(100.0)
                    }
                    .pickerStyle(.segmented)

                    TextField("Название площадки", text: $recorder.siteName)
                    LabeledContent("Старт X, дюймы") {
                        TextField("0", value: $recorder.startEstX, format: .number)
                            .keyboardType(.numbersAndPunctuation)
                            .multilineTextAlignment(.trailing)
                    }
                    LabeledContent("Старт Y, дюймы") {
                        TextField("0", value: $recorder.startEstY, format: .number)
                            .keyboardType(.numbersAndPunctuation)
                            .multilineTextAlignment(.trailing)
                    }
                    LabeledContent("Поворот, °") {
                        TextField("0", value: $recorder.mapRotationDeg, format: .number)
                            .keyboardType(.numbersAndPunctuation)
                            .multilineTextAlignment(.trailing)
                    }
                }
                .disabled(recorder.isRecording)

                Section {
                    if recorder.isRecording && recorder.hasPlan && !recorder.waypoints.isEmpty {
                        Button {
                            recorder.advanceWaypoint()
                        } label: {
                            Label("Следующая точка (\(recorder.activeWaypointIndex + 1)/\(recorder.waypoints.count))",
                                  systemImage: "flag.checkered")
                        }
                        .disabled(recorder.activeWaypointIndex >= recorder.waypoints.count - 1)
                    }

                    Button {
                        UIApplication.shared.sendAction(#selector(UIResponder.resignFirstResponder),
                                                        to: nil, from: nil, for: nil)
                        if recorder.isRecording {
                            recorder.stop()
                        } else {
                            recorder.start()
                        }
                    } label: {
                        Label(recorder.isRecording ? "Остановить и сохранить" : "Начать запись",
                              systemImage: recorder.isRecording ? "stop.circle" : "record.circle")
                    }
                    .tint(recorder.isRecording ? .red : .accentColor)

                    if let error = recorder.saveError {
                        Text(error).foregroundStyle(Color.red)
                    }
                    if let url = recorder.fileURL {
                        ShareLink(item: url) {
                            Label("Экспортировать CSV", systemImage: "square.and.arrow.up")
                        }
                    }
                    NavigationLink("Все записи") {
                        CSVHistory { url in
                            if recorder.fileURL == url { recorder.fileURL = nil }
                        }
                    }
                    .disabled(recorder.isRecording)
                }
            }
            .fileImporter(isPresented: $showPlanImporter, allowedContentTypes: [.image]) { result in
                do {
                    let url = try result.get()
                    selectedPhoto = nil
                    let access = url.startAccessingSecurityScopedResource()
                    defer { if access { url.stopAccessingSecurityScopedResource() } }
                    loadPlan(try Data(contentsOf: url))
                } catch {
                    planError = "Не удалось открыть план. \(error.localizedDescription)"
                }
            }
            .task(id: selectedPhoto) {
                guard let selectedPhoto else { return }
                do {
                    let data = try await selectedPhoto.loadTransferable(type: Data.self)
                    guard !Task.isCancelled else { return }
                    loadPlan(data)
                } catch {
                    guard !Task.isCancelled else { return }
                    planError = "Не удалось открыть фото плана. \(error.localizedDescription)"
                }
            }
            .navigationTitle("Сбор данных")
            .navigationBarTitleDisplayMode(.inline)
            .onAppear {
                UIApplication.shared.isIdleTimerDisabled = true
                recorder.startPreview()
            }
            .onDisappear {
                UIApplication.shared.isIdleTimerDisabled = false
            }
        }
    }

    private var planSection: some View {
        Section("Готовый план (необязательно)") {
            if let planImage {
                Picker("Инструмент", selection: $planTool) {
                    Text("Старт").tag(PlanTool.start)
                    Text("Точки обхода").tag(PlanTool.waypoint)
                    Text("Угол вручную").tag(PlanTool.direction)
                }
                .pickerStyle(.segmented)
                .disabled(recorder.isRecording)

                ImportedPlanView(image: planImage, recorder: recorder, tool: $planTool)
                    .id(ObjectIdentifier(planImage))
                    .frame(height: 280)

                HStack {
                    Button("Отменить точку") { recorder.undoLastWaypoint() }
                        .disabled(recorder.waypoints.isEmpty)
                    Spacer()
                    Button("Очистить маршрут") { recorder.clearWaypoints() }
                        .disabled(recorder.waypoints.isEmpty)
                    Spacer()
                    Button("Убрать план", role: .destructive) { removePlan() }
                }
                .font(.caption)
                .buttonStyle(.borderless)
                .disabled(recorder.isRecording)
            }

            HStack {
                Button {
                    showPlanImporter = true
                } label: {
                    Label("Из файлов", systemImage: "folder")
                }
                PhotosPicker(selection: $selectedPhoto, matching: .images) {
                    Label("Из фото", systemImage: "photo")
                }
            }
            .buttonStyle(.borderless)
            .disabled(recorder.isRecording)

            if let planError {
                Text(planError).foregroundStyle(Color.red)
            }
        }
    }

    private func loadPlan(_ data: Data?) {
        guard !recorder.isRecording else { return }
        guard let data, let image = UIImage(data: data), image.size.width > 0,
              image.size.height > 0 else {
            planError = "Выберите изображение плана, например PNG или JPEG."
            return
        }
        planImage = image
        recorder.hasPlan = true
        recorder.clearWaypoints()
        recorder.recordedTrack = []
        planError = nil
        planTool = .start
    }

    private func removePlan() {
        planImage = nil
        selectedPhoto = nil
        recorder.hasPlan = false
        recorder.clearWaypoints()
        recorder.recordedTrack = []
        planTool = .start
    }
}

private enum PlanTool: Hashable {
    case start
    case waypoint
    case direction
}

private struct ImportedPlanView: View {
    let image: UIImage
    @ObservedObject var recorder: LidarMagRecorder
    @Binding var tool: PlanTool
    @State private var zoom: CGFloat = 1
    @State private var pinchStart: CGFloat = 1
    @State private var offset: CGSize = .zero
    @State private var dragStart: CGSize = .zero

    var body: some View {
        GeometryReader { geometry in
            let imageWidth = image.size.width * image.scale
            let imageHeight = image.size.height * image.scale
            let scale = min(geometry.size.width / imageWidth, geometry.size.height / imageHeight)
            let start = CGPoint(x: CGFloat(recorder.startEstX) * scale,
                                y: CGFloat(recorder.startEstY) * scale)
            let heading = (recorder.mapRotationDeg - 90) * .pi / 180
            let markerLength = 24 / zoom
            let tip = CGPoint(x: start.x + CGFloat(cos(heading)) * markerLength,
                              y: start.y + CGFloat(sin(heading)) * markerLength)

            Image(uiImage: image)
                .resizable()
                .frame(width: imageWidth * scale, height: imageHeight * scale)
                .overlay {
                    ZStack(alignment: .topLeading) {
                        if !recorder.waypoints.isEmpty {
                            Path { path in
                                path.move(to: start)
                                for wp in recorder.waypoints {
                                    path.addLine(to: CGPoint(x: wp.x * scale, y: wp.y * scale))
                                }
                            }
                            .stroke(Color.orange,
                                    style: StrokeStyle(lineWidth: 2 / zoom,
                                                       dash: [5 / zoom, 4 / zoom]))
                        }

                        if recorder.recordedTrack.count > 1 {
                            Path { path in
                                let first = recorder.recordedTrack[0]
                                path.move(to: CGPoint(x: first.x * scale, y: first.y * scale))
                                for pt in recorder.recordedTrack.dropFirst() {
                                    path.addLine(to: CGPoint(x: pt.x * scale, y: pt.y * scale))
                                }
                            }
                            .stroke(Color.purple.opacity(0.85), lineWidth: 2 / zoom)
                        }

                        ForEach(Array(recorder.waypoints.enumerated()), id: \.offset) { idx, wp in
                            let pt = CGPoint(x: wp.x * scale, y: wp.y * scale)
                            let isCurrent = recorder.isRecording && idx == recorder.activeWaypointIndex
                            Circle()
                                .fill(isCurrent ? Color.red : Color.orange)
                                .frame(width: 16 / zoom, height: 16 / zoom)
                                .overlay {
                                    Text("\(idx + 1)")
                                        .font(.system(size: 9 / zoom, weight: .bold))
                                        .foregroundStyle(.white)
                                }
                                .position(pt)
                        }

                        Path { path in
                            path.move(to: start)
                            path.addLine(to: tip)
                        }
                        .stroke(Color.blue, lineWidth: 3 / zoom)
                        Circle().fill(Color.green)
                            .frame(width: 10 / zoom, height: 10 / zoom)
                            .position(start)
                    }
                    .clipped()
                    .allowsHitTesting(false)
                }
                .contentShape(Rectangle())
                .onTapGesture { point in
                    guard !recorder.isRecording, scale > 0 else { return }
                    setReference(x: point.x / scale, y: point.y / scale)
                }
                .scaleEffect(zoom)
                .frame(maxWidth: .infinity, maxHeight: .infinity)
                .offset(offset)
                .simultaneousGesture(MagnificationGesture()
                    .onChanged { zoom = min(8, max(1, pinchStart * $0)) }
                    .onEnded { _ in
                        pinchStart = zoom
                        if zoom == 1 { resetView() }
                    })
                .simultaneousGesture(DragGesture(minimumDistance: 8)
                    .onChanged {
                        guard zoom > 1 else { return }
                        offset = CGSize(width: dragStart.width + $0.translation.width,
                                        height: dragStart.height + $0.translation.height)
                    }
                    .onEnded { _ in dragStart = offset })
        }
        .background(Color.secondary.opacity(0.1))
        .clipped()
        .overlay(alignment: .topTrailing) {
            if zoom > 1 || offset != .zero {
                Button("Сбросить масштаб", action: resetView)
                    .buttonStyle(.bordered)
                    .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 8))
                    .padding(6)
            }
        }
    }

    private func setReference(x: CGFloat, y: CGFloat) {
        switch tool {
        case .start:
            recorder.startEstX = Double(x.rounded())
            recorder.startEstY = Double(y.rounded())
            recorder.syncRotationFromFirstWaypoint()
            tool = .waypoint
        case .waypoint:
            recorder.waypoints.append(CGPoint(x: x.rounded(), y: y.rounded()))
            if recorder.waypoints.count == 1 {
                recorder.syncRotationFromFirstWaypoint()
            }
        case .direction:
            let dx = Double(x) - recorder.startEstX
            let dy = Double(y) - recorder.startEstY
            guard hypot(dx, dy) > 1 else { return }
            let degrees = (atan2(dy, dx) * 180 / .pi + 90).rounded()
            recorder.mapRotationDeg = (degrees + 360).truncatingRemainder(dividingBy: 360)
        }
    }

    private func resetView() {
        zoom = 1
        pinchStart = 1
        offset = .zero
        dragStart = .zero
    }
}

private struct CSVHistory: View {
    let didDelete: (URL) -> Void
    @State private var files: [URL] = []
    @State private var preview: URL?
    @State private var error: String?
    @State private var pendingDeletion: URL?
    @State private var showDeleteConfirmation = false

    var body: some View {
        List {
            if let error {
                Text(error).foregroundStyle(Color.red)
            } else if files.isEmpty {
                Text("Записей пока нет").foregroundStyle(.secondary)
            }
            ForEach(files, id: \.self) { url in
                HStack {
                    Button { preview = url } label: {
                        Label(url.lastPathComponent, systemImage: "doc.text")
                    }
                    Spacer()
                    ShareLink(item: url) {
                        Image(systemName: "square.and.arrow.up")
                            .accessibilityLabel("Экспортировать CSV")
                    }
                }
                .buttonStyle(.borderless)
                .swipeActions(allowsFullSwipe: false) {
                    Button(role: .destructive) {
                        pendingDeletion = url
                        showDeleteConfirmation = true
                    } label: {
                        Label("Удалить", systemImage: "trash")
                    }
                }
            }
        }
        .confirmationDialog("Удалить запись?", isPresented: $showDeleteConfirmation,
                            titleVisibility: .visible, presenting: pendingDeletion) { url in
            Button("Удалить CSV", role: .destructive) { delete(url) }
        } message: { url in
            Text(url.lastPathComponent)
        }
        .navigationTitle("Записи CSV")
        .quickLookPreview($preview)
        .onAppear { reload() }
    }

    private func reload() {
        let folder = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
        do {
            let entries = try FileManager.default.contentsOfDirectory(
                at: folder, includingPropertiesForKeys: [.contentModificationDateKey, .isRegularFileKey],
                options: .skipsHiddenFiles
            )
            files = entries.filter { url in
                url.pathExtension.lowercased() == "csv"
                    && (try? url.resourceValues(forKeys: [.isRegularFileKey]).isRegularFile) == true
            }
                .sorted { modificationDate($0) > modificationDate($1) }
            error = nil
        } catch {
            self.error = "Не удалось открыть список записей. \(error.localizedDescription)"
        }
    }

    private func delete(_ url: URL) {
        do {
            try FileManager.default.removeItem(at: url)
            didDelete(url)
            reload()
        } catch {
            self.error = "Не удалось удалить CSV. \(error.localizedDescription)"
        }
    }

    private func modificationDate(_ url: URL) -> Date {
        (try? url.resourceValues(forKeys: [.contentModificationDateKey]).contentModificationDate)
            ?? .distantPast
    }
}

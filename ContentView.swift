import SwiftUI
import ARKit
import RealityKit
import CoreMotion
import CoreLocation
import QuickLook
import PhotosUI
import UniformTypeIdentifiers
import Combine

class LidarMagRecorder: NSObject, ObservableObject, ARSessionDelegate, CLLocationManagerDelegate {
    let arSession = ARSession()
    private let motionManager = CMMotionManager()
    private let locationManager = CLLocationManager()
    private let motionQueue = OperationQueue()

    // Коэффициент перевода метров в дюймы (1 м = 39.37007874 дюйма = 39.37007874 пикселя)
    private let metersToInches = 39.37007874

    @Published var isRecording = false
    @Published var pointsCount = 0
    @Published var routePoints: [CGPoint] = []
    @Published var currentPos = "estX: 0 | estY: 0"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    @Published private(set) var saveError: String?

    // Привязка исходных координат ARKit к системе координат площадки
    @Published var startEstX: Double = 0
    @Published var startEstY: Double = 0
    @Published var mapRotationDeg: Double = 0
    @Published var siteName: String = "my"

    private var logLines: [String] = []
    private var activeRecording: UUID?
    private var lastRecordedPoint: CGPoint?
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
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth) {
            config.frameSemantics.insert(.sceneDepth)
        }
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func start() {
        guard !isRecording else { return }
        locationManager.requestWhenInUseAuthorization()
        locationManager.startUpdatingHeading()

        let deviceModel = getDeviceIdentifier()
        let header = "Timestamp,accelX(g),accelY(g),accelZ(g),accelUserX(g),accelUserY(g),accelUserZ(g),gyroX(rad/s),gyroY(rad/s),gyroZ(rad/s),Roll(rads),Pitch(rads),Yaw(rads),TrueMagHeadingº,MagHeadingº,calMagX(µT),calMagY(µT),calMagZ(µT),rawMagX(µT),rawMagY(µT),rawMagZ(µT),qX,qY,qZ,qW,estX,estY,Pressure(kPa), relative Alt(m),(Device: \(deviceModel)) (Site: \(siteName))"

        let recording = UUID()
        lock.lock()
        logLines = [header]
        lastRecordedPoint = nil
        latestPose = (0, 0, 0)
        rawMag = (0, 0, 0)
        activeRecording = recording
        lock.unlock()

        pointsCount = 0
        routePoints = []
        fileURL = nil
        saveError = nil
        isTrackingGood = false
        trackingStatus = "Инициализация трекинга…"

        let offsetX = startEstX
        let offsetY = startEstY
        currentPos = "estX: — | estY: —"
        let angleRad = mapRotationDeg * .pi / 180.0
        let cosA = cos(angleRad)
        let sinA = sin(angleRad)

        startPreview()
        motionQueue.maxConcurrentOperationCount = 1
        isRecording = true

        // Запуск сырого некалиброванного магнитометра (50 Гц)
        if motionManager.isMagnetometerAvailable {
            motionManager.magnetometerUpdateInterval = 0.02
            motionManager.startMagnetometerUpdates(to: motionQueue) { [weak self] data, _ in
                guard let self = self, let m = data?.magneticField else { return }
                self.lock.lock()
                if self.activeRecording == recording {
                    self.rawMag = (m.x, m.y, m.z)
                }
                self.lock.unlock()
            }
        }

        // Запрашиваем у Core Motion частоту 50 Гц.
        if motionManager.isDeviceMotionAvailable {
            motionManager.deviceMotionUpdateInterval = 0.02
            motionManager.startDeviceMotionUpdates(using: .xArbitraryCorrectedZVertical, to: motionQueue) { [weak self] motion, _ in
                guard let self = self, let m = motion else { return }

                let ts = self.dateFormatter.string(from: Date())

                self.lock.lock()
                guard self.activeRecording == recording else {
                    self.lock.unlock()
                    return
                }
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
                guard self.activeRecording == recording else {
                    self.lock.unlock()
                    return
                }
                let point = CGPoint(x: CGFloat(estX), y: CGFloat(estY))
                self.logLines.append(line)
                self.lastRecordedPoint = point
                let count = self.logLines.count - 1
                self.lock.unlock()

                if count == 1 || count % 5 == 0 {
                    DispatchQueue.main.async {
                        self.lock.lock()
                        let isCurrent = self.activeRecording == recording
                        self.lock.unlock()
                        guard isCurrent else { return }
                        self.pointsCount = count
                        self.currentPos = "estX: \(estX) | estY: \(estY)"
                        self.appendRoutePoint(point)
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
        let finalPoint = lastRecordedPoint
        logLines = []
        lock.unlock()

        isRecording = false
        motionManager.stopDeviceMotionUpdates()
        motionManager.stopMagnetometerUpdates()
        locationManager.stopUpdatingHeading()
        pointsCount = lines.count - 1
        if let finalPoint {
            appendRoutePoint(finalPoint)
            currentPos = "estX: \(Int(finalPoint.x)) | estY: \(Int(finalPoint.y))"
        }
        saveToFile(lines)
    }

    private func appendRoutePoint(_ point: CGPoint) {
        if routePoints.last != point {
            routePoints.append(point)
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
        return "ALB_\(site)_\(Int(Date().timeIntervalSince1970))_\(UUID().uuidString.prefix(6))"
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
                        Text("Строк: \(recorder.pointsCount)")
                    }
                    .font(.footnote.monospacedDigit())
                }

                planSection

                Section("Площадка") {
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
        Section("Готовый план") {
            if let planImage {
                Picker("Точка на плане", selection: $planTool) {
                    Text("Старт").tag(PlanTool.start)
                    Text("Направление").tag(PlanTool.direction)
                }
                .pickerStyle(.segmented)
                .disabled(recorder.isRecording)
                ImportedPlanView(image: planImage, recorder: recorder, tool: $planTool)
                    .id(ObjectIdentifier(planImage))
                    .frame(height: 280)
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
        recorder.routePoints = []
        planImage = image
        planError = nil
        planTool = .start
    }
}

private enum PlanTool: Hashable {
    case start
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
                        Path { path in
                            path.move(to: start)
                            path.addLine(to: tip)
                        }
                        .stroke(Color.blue, lineWidth: 3 / zoom)
                        Circle().fill(Color.blue)
                            .frame(width: 8 / zoom, height: 8 / zoom)
                            .position(start)
                        if let current = recorder.routePoints.last {
                            Path { path in
                                path.addLines(recorder.routePoints)
                            }
                            .applying(CGAffineTransform(scaleX: scale, y: scale))
                            .stroke(Color.red, style: StrokeStyle(lineWidth: 3 / zoom,
                                                                  lineCap: .round, lineJoin: .round))
                            Circle()
                                .fill(Color.green)
                                .overlay { Circle().strokeBorder(Color.white, lineWidth: 1.5 / zoom) }
                                .frame(width: 12 / zoom, height: 12 / zoom)
                                .position(x: current.x * scale, y: current.y * scale)
                        }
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
            tool = .direction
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

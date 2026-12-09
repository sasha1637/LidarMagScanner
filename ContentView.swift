import SwiftUI
import ARKit
import CoreMotion
import Combine

class LidarMagRecorder: NSObject, ObservableObject, ARSessionDelegate {
    private let arSession = ARSession()
    private let motionManager = CMMotionManager()
    
    @Published var isRecording = false
    @Published var pointsCount = 0
    @Published var currentPos = "X: 0.00 м, Z: 0.00 м"
    @Published var trackingStatus = "Ожидание запуска..."
    @Published var isTrackingGood = false
    @Published var fileURL: URL?
    
    private var logLines: [String] = []
    private var lastMag: (x: Double, y: Double, z: Double) = (0, 0, 0)
    private var startTime: TimeInterval = 0

    func start() {
        logLines = ["timestamp,x,y,z,mx,my,mz,m_norm"]
        pointsCount = 0
        fileURL = nil
        startTime = ProcessInfo.processInfo.systemUptime
        
        let config = ARWorldTrackingConfiguration()
        if ARWorldTrackingConfiguration.supportsSceneReconstruction(.mesh) {
            config.sceneReconstruction = .mesh
        }
        arSession.delegate = self
        arSession.run(config, options: [.resetTracking, .removeExistingAnchors])
        
        if motionManager.isDeviceMotionAvailable {
            motionManager.deviceMotionUpdateInterval = 0.02
            motionManager.startDeviceMotionUpdates(using: .xArbitraryCorrectedZVertical)
        }
        isRecording = true
    }

    func stop() {
        arSession.pause()
        motionManager.stopDeviceMotionUpdates()
        isRecording = false
        trackingStatus = "Запись остановлена"
        saveToFile()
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

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard isRecording else { return }
        
        let t = frame.timestamp - startTime
        let x = Double(frame.camera.transform.columns.3.x)
        let y = Double(frame.camera.transform.columns.3.y)
        let z = Double(frame.camera.transform.columns.3.z)
        
        if let mag = motionManager.deviceMotion?.magneticField.field {
            lastMag = (mag.x, mag.y, mag.z)
        }
        
        let norm = sqrt(lastMag.x * lastMag.x + lastMag.y * lastMag.y + lastMag.z * lastMag.z)
        let line = String(format: "%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f",
                          t, x, y, z, lastMag.x, lastMag.y, lastMag.z, norm)
        logLines.append(line)
        
        DispatchQueue.main.async {
            self.pointsCount += 1
            self.currentPos = String(format: "X: %.2f м | Z: %.2f м", x, z)
        }
    }

    private func saveToFile() {
        let csvString = logLines.joined(separator: "\n")
        let fileName = "scan_\(Int(Date().timeIntervalSince1970)).csv"
        let url = FileManager.default.urls(for: .documentDirectory, in: .userDomainMask)[0]
            .appendingPathComponent(fileName)
        do {
            try csvString.write(to: url, atomically: true, encoding: .utf8)
            DispatchQueue.main.async {
                self.fileURL = url
            }
        } catch {
            print("Ошибка сохранения: \(error)")
        }
    }
}

struct ContentView: View {
    @StateObject private var recorder = LidarMagRecorder()

    var body: some View {
        VStack(spacing: 22) {
            Text("LiDAR + Mag Scanner").font(.title2).bold()
            
            Text(recorder.trackingStatus)
                .font(.subheadline).bold()
                .padding(.horizontal, 12).padding(.vertical, 6)
                .background(recorder.isTrackingGood ? Color.green.opacity(0.2) : Color.orange.opacity(0.2))
                .foregroundColor(recorder.isTrackingGood ? .green : .orange)
                .cornerRadius(8)

            Text(recorder.currentPos)
                .font(.system(.title3, design: .monospaced))
                .padding(.top, 5)
            
            Text("Записано точек: \(recorder.pointsCount)")
                .foregroundColor(.secondary)

            Button(action: {
                recorder.isRecording ? recorder.stop() : recorder.start()
            }) {
                Text(recorder.isRecording ? "ОСТАНОВИТЬ И СОХРАНИТЬ" : "НАЧАТЬ ЗАПИСЬ")
                    .bold().frame(maxWidth: .infinity).padding()
                    .background(recorder.isRecording ? Color.red : Color.blue)
                    .foregroundColor(.white).cornerRadius(12)
            }

            if let url = recorder.fileURL, !recorder.isRecording {
                ShareLink("Экспортировать CSV на ПК", item: url)
                    .padding().frame(maxWidth: .infinity)
                    .background(Color.green.opacity(0.15)).cornerRadius(10)
            }
        }
        .padding()
        .onAppear {
            UIApplication.shared.isIdleTimerDisabled = true
        }
    }
}

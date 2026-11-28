// The LiDAR feed for the screen: ARKit world tracking with scene depth (smoothed when there is), only while the
// LiDAR tab is visible. Each frame's depth is copied out of ARKit at once (ARKit's frames are not kept), and
// processed off the main actor at up to 15 Hz; a frame that comes while one is still being processed is dropped.
// Without LiDAR (most iPhones, the Simulator) the screen says so; in demo mode (DEBUG, `-demo`) the synthetic room
// of DemoDepthScene goes through the same processing.

import ARKit
import AVFoundation
import Observation
import os

@MainActor
@Observable
final class LidarModel {
    enum Status: Equatable {
        case off, starting, running, demo, unsupported, denied, interrupted
        case failed(String)
    }

    private(set) var status: Status = .off
    private(set) var snapshot: LidarSnapshot?
    private(set) var image: CGImage?
    /// Processed frames per second.
    private(set) var rate: Double = 0

    @ObservationIgnored private var pipeline: DepthPipeline?
    @ObservationIgnored private var arFeed: ARDepthFeed?
    @ObservationIgnored private var demoTimer: DispatchSourceTimer?
    @ObservationIgnored private var palette: DepthPalette = .light
    @ObservationIgnored private var lastAt: Double?

    var isDemo: Bool {
#if DEBUG
        ProcessInfo.processInfo.arguments.contains("-demo")
#else
        false
#endif
    }

    static var deviceHasLidar: Bool {
        ARWorldTrackingConfiguration.isSupported && ARWorldTrackingConfiguration.supportsFrameSemantics(.sceneDepth)
    }

    func setDark(_ dark: Bool) {
        palette = dark ? .dark : .light
        pipeline?.setPalette(palette)
    }

    func start() {
        guard pipeline == nil else { return }
        let pipeline = DepthPipeline(palette: palette) { [weak self] snap in
            Task { @MainActor in self?.receive(snap) }
        }
        self.pipeline = pipeline
#if DEBUG
        if isDemo {
            status = .demo
            demoTimer = Self.demoTimer(feeding: pipeline)
            return
        }
#endif
        guard Self.deviceHasLidar else {
            status = .unsupported
            return
        }
        switch AVCaptureDevice.authorizationStatus(for: .video) {
        case .authorized:
            run(pipeline)
        case .notDetermined:
            status = .starting
            Task {
                let granted = await AVCaptureDevice.requestAccess(for: .video)
                guard self.pipeline === pipeline else { return }
                if granted { self.run(pipeline) } else { self.status = .denied }
            }
        default:
            status = .denied
        }
    }

#if DEBUG
    /// The synthetic room at 15 Hz on a background queue. Nonisolated: a closure made inside a main-actor method
    /// would inherit the main actor and trap when the timer calls it off the main thread.
    private nonisolated static func demoTimer(feeding pipeline: DepthPipeline) -> DispatchSourceTimer {
        let scene = DemoDepthScene()
        let t0 = ProcessInfo.processInfo.systemUptime
        let timer = DispatchSource.makeTimerSource(queue: DispatchQueue(label: "cogu.lidar.demo"))
        timer.schedule(deadline: .now(), repeating: 1.0 / 15)
        timer.setEventHandler { @Sendable in
            let t = ProcessInfo.processInfo.systemUptime - t0
            guard pipeline.tryBegin(at: t) else { return }
            pipeline.process(scene.frame(at: t))
        }
        timer.resume()
        return timer
    }
#endif

    func stop() {
        demoTimer?.cancel()
        demoTimer = nil
        arFeed?.pause()
        arFeed = nil
        pipeline = nil
        lastAt = nil
        rate = 0
        if status != .unsupported && status != .denied { status = .off }
    }

    private func run(_ pipeline: DepthPipeline) {
        status = .starting
        let feed = ARDepthFeed(pipeline: pipeline) { [weak self] event in
            Task { @MainActor in self?.feedEvent(event) }
        }
        arFeed = feed
        feed.run()
    }

    private func feedEvent(_ e: ARDepthFeed.Event) {
        guard arFeed != nil else { return }
        switch e {
        case .failed(let denied, let message): status = denied ? .denied : .failed(message)
        case .interrupted: status = .interrupted
        case .resumed: status = .starting
        }
    }

    private func receive(_ snap: LidarSnapshot) {
        guard pipeline != nil else { return }
        snapshot = snap
        image = snap.image.cgImage()
        if status == .starting || status == .interrupted { status = .running }
        if let last = lastAt, snap.timestamp > last {
            let r = 1 / (snap.timestamp - last)
            rate = rate == 0 ? r : rate + (r - rate) * 0.15
        }
        lastAt = snap.timestamp
    }
}

/// DepthProcessor on its own queue, one frame at a time, at most `maxRate` per second, with the floor smoothed
/// across frames.
final class DepthPipeline: Sendable {
    private struct State {
        var busy = false
        var lastBegin = -Double.infinity
        var palette: DepthPalette
        var floor: Float?
    }

    private let queue = DispatchQueue(label: "cogu.lidar", qos: .userInitiated)
    private let state: OSAllocatedUnfairLock<State>
    private let processor = DepthProcessor()
    private let deliver: @Sendable (LidarSnapshot) -> Void
    let maxRate = 15.0

    init(palette: DepthPalette, deliver: @escaping @Sendable (LidarSnapshot) -> Void) {
        state = OSAllocatedUnfairLock(initialState: State(palette: palette))
        self.deliver = deliver
    }

    func setPalette(_ p: DepthPalette) { state.withLock { $0.palette = p } }

    /// Claim the next slot: false while a frame is in work or too soon after the last one.
    func tryBegin(at t: Double) -> Bool {
        state.withLock { s in
            guard !s.busy, t - s.lastBegin >= 1 / maxRate * 0.9 else { return false }
            s.busy = true
            s.lastBegin = t
            return true
        }
    }

    /// After a successful `tryBegin`.
    func process(_ frame: DepthFrame) {
        queue.async { [self] in
            let (palette, hint) = state.withLock { ($0.palette, $0.floor) }
            let snap = processor.process(frame, palette: palette, floorHint: hint)
            state.withLock { s in
                if snap.floorFound {
                    let y = Float(frame.cameraToWorld.columns.3.y - Float(snap.floorBelowCamera))
                    s.floor = s.floor.map { $0 + (y - $0) * 0.2 } ?? y
                }
                s.busy = false
            }
            deliver(snap)
        }
    }

    func cancel() { state.withLock { $0.busy = false } }
}

/// ARKit's side: the session and its delegate, on a queue of their own.
final class ARDepthFeed: NSObject, ARSessionDelegate, @unchecked Sendable {
    enum Event: Sendable {
        case failed(denied: Bool, message: String)
        case interrupted, resumed
    }

    private let session = ARSession()
    private let pipeline: DepthPipeline
    private let events: @Sendable (Event) -> Void
    private let delegateQueue = DispatchQueue(label: "cogu.arkit", qos: .userInitiated)

    init(pipeline: DepthPipeline, events: @escaping @Sendable (Event) -> Void) {
        self.pipeline = pipeline
        self.events = events
    }

    func run() {
        let config = ARWorldTrackingConfiguration()
        var semantics: ARConfiguration.FrameSemantics = [.sceneDepth]
        if ARWorldTrackingConfiguration.supportsFrameSemantics(.smoothedSceneDepth) {
            semantics.insert(.smoothedSceneDepth)
        }
        config.frameSemantics = semantics
        session.delegateQueue = delegateQueue
        session.delegate = self
        session.run(config, options: [.resetTracking, .removeExistingAnchors])
    }

    func pause() {
        session.pause()
        session.delegate = nil
    }

    func session(_ session: ARSession, didUpdate frame: ARFrame) {
        guard let data = frame.smoothedSceneDepth ?? frame.sceneDepth,
              pipeline.tryBegin(at: frame.timestamp) else { return }
        guard let df = Self.copy(data, camera: frame.camera, timestamp: frame.timestamp) else {
            pipeline.cancel()
            return
        }
        pipeline.process(df)
    }

    func session(_ session: ARSession, didFailWithError error: Error) {
        let code = (error as? ARError)?.code
        events(.failed(denied: code == .cameraUnauthorized, message: error.localizedDescription))
    }

    func sessionWasInterrupted(_ session: ARSession) { events(.interrupted) }
    func sessionInterruptionEnded(_ session: ARSession) { events(.resumed) }

    /// The depth and confidence maps out of their pixel buffers, and the intrinsics scaled to the depth map.
    private static func copy(_ data: ARDepthData, camera: ARCamera, timestamp: Double) -> DepthFrame? {
        let map = data.depthMap
        guard CVPixelBufferGetPixelFormatType(map) == kCVPixelFormatType_DepthFloat32 else { return nil }
        CVPixelBufferLockBaseAddress(map, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(map, .readOnly) }
        let w = CVPixelBufferGetWidth(map), h = CVPixelBufferGetHeight(map)
        let bpr = CVPixelBufferGetBytesPerRow(map)
        guard let base = CVPixelBufferGetBaseAddress(map) else { return nil }
        var depth = [Float](repeating: 0, count: w * h)
        depth.withUnsafeMutableBytes { dst in
            for r in 0..<h {
                memcpy(dst.baseAddress! + r * w * 4, base + r * bpr, w * 4)
            }
        }
        var confidence: [UInt8]?
        if let cm = data.confidenceMap, CVPixelBufferGetWidth(cm) == w, CVPixelBufferGetHeight(cm) == h {
            CVPixelBufferLockBaseAddress(cm, .readOnly)
            defer { CVPixelBufferUnlockBaseAddress(cm, .readOnly) }
            if let cb = CVPixelBufferGetBaseAddress(cm) {
                let cbpr = CVPixelBufferGetBytesPerRow(cm)
                var c = [UInt8](repeating: 0, count: w * h)
                c.withUnsafeMutableBytes { dst in
                    for r in 0..<h { memcpy(dst.baseAddress! + r * w, cb + r * cbpr, w) }
                }
                confidence = c
            }
        }
        let res = camera.imageResolution
        let sx = Float(w) / Float(res.width), sy = Float(h) / Float(res.height)
        var K = camera.intrinsics
        K[0][0] *= sx; K[2][0] *= sx
        K[1][1] *= sy; K[2][1] *= sy
        return DepthFrame(width: w, height: h, depth: depth, confidence: confidence, intrinsics: K,
                          cameraToWorld: camera.transform, timestamp: timestamp)
    }
}

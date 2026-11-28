// What the Cogu sees with the iPhone's LiDAR, as numbers: a depth frame (ARKit's sceneDepth, 256 × 192 metres in
// the sensor's landscape orientation) becomes a small coloured picture for the screen, a top-down radar of the
// obstacles ahead (nearest one per sector) and the distance to the nearest of all. Pure Swift and simd, run off
// the main actor; the same code takes the synthetic frames of the demo mode.
//
// Obstacles are points between 5 cm and 60 cm above the floor (the Cogu is ~40 cm tall). The floor is the lowest
// height with many points (so it also works with the phone in the hand); without it, the camera is assumed at the
// Cogu's 38.6 cm.

import CoreGraphics
import Foundation
import simd

struct DepthFrame: Sendable {
    var width: Int                    // sensor orientation (landscape-right), e.g. 256
    var height: Int                   // e.g. 192
    var depth: [Float]                // metres along the camera axis, row-major; 0 or NaN = no reading
    var confidence: [UInt8]?          // ARConfidenceLevel: 0 low, 1 medium, 2 high
    var intrinsics: simd_float3x3     // for this resolution: fx, fy in [0][0], [1][1]; cx, cy in [2][0], [2][1]
    var cameraToWorld: simd_float4x4  // ARCamera.transform (x right, y up, z backward, in landscape-right)
    var timestamp: Double
}

/// The colours of the depth picture: near → far, and where there is no reading.
struct DepthPalette: Sendable, Equatable {
    var near: SIMD3<UInt8>
    var far: SIMD3<UInt8>
    var hole: SIMD3<UInt8>

    static let light = DepthPalette(near: SIMD3(255, 106, 19), far: SIMD3(255, 255, 255), hole: SIMD3(226, 226, 226))
    static let dark = DepthPalette(near: SIMD3(255, 106, 19), far: SIMD3(0, 0, 0), hole: SIMD3(40, 40, 40))
}

/// An RGBA picture, upright for a portrait phone (the sensor's frame turned 90° clockwise).
struct DepthImage: Sendable, Equatable {
    var width: Int
    var height: Int
    var rgba: [UInt8]

    func pixel(_ x: Int, _ y: Int) -> SIMD3<UInt8> {
        let k = (y * width + x) * 4
        return SIMD3(rgba[k], rgba[k + 1], rgba[k + 2])
    }

    func cgImage() -> CGImage? {
        guard let provider = CGDataProvider(data: Data(rgba) as CFData) else { return nil }
        return CGImage(width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: width * 4,
                       space: CGColorSpace(name: CGColorSpace.sRGB)!,
                       bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.noneSkipLast.rawValue),
                       provider: provider, decode: nil, shouldInterpolate: true, intent: .defaultIntent)
    }
}

struct LidarSnapshot: Sendable {
    var image: DepthImage
    /// Nearest obstacle per sector (metres), left to right; nil = nothing up to `maxRange` (or not seen).
    var sectors: [Double?]
    /// Whether the sector had any reading at all (floor included): free space we know about.
    var seen: [Bool]
    var fieldOfView: Double             // radians, the sectors span ±fieldOfView/2 (+ = right)
    var maxRange: Double
    var nearest: Double?
    var nearestAngle: Double?           // radians, + = right
    var floorBelowCamera: Double        // metres
    var floorFound: Bool
    var timestamp: Double

    func angle(ofSector k: Int) -> Double {
        -fieldOfView / 2 + (Double(k) + 0.5) * fieldOfView / Double(sectors.count)
    }
}

struct DepthProcessor: Sendable {
    var minRange: Float = 0.15
    var maxRange: Float = 5.0
    var sectorCount = 31
    var fieldOfView: Float = 80 * .pi / 180
    var obstacleBand: ClosedRange<Float> = 0.05...0.60    // above the floor
    var cameraHeight: Float = 0.386                         // the Cogu's camera, when no floor is seen
    var stride = 2                                          // read every 2nd pixel in each direction
    var imageDownsample = 2                                 // 256 × 192 → 96 × 128 picture
    var minPoints = 4                                       // per sector, to call it an obstacle (noise)
    var binSize: Float = 0.05

    /// Everything for one frame. `floorHint`: the floor height (world y) found in the last frames, if any.
    func process(_ f: DepthFrame, palette: DepthPalette, floorHint: Float? = nil) -> LidarSnapshot {
        let image = colourise(f, palette: palette)
        let K = f.intrinsics
        let fx = K[0][0], fy = K[1][1], cx = K[2][0], cy = K[2][1]
        let T = f.cameraToWorld
        let cam = SIMD3(T.columns.3.x, T.columns.3.y, T.columns.3.z)
        // the robot's forward: the camera's -z, flattened on the floor
        var fwd = -SIMD3(T.columns.2.x, 0, T.columns.2.z)
        if simd_length(fwd) < 1e-3 { fwd = SIMD3(0, 0, -1) }
        fwd = simd_normalize(fwd)
        let right = simd_normalize(simd_cross(fwd, SIMD3(0, 1, 0)))

        // world points of the valid pixels
        var points: [SIMD3<Float>] = []
        points.reserveCapacity((f.width / stride + 1) * (f.height / stride + 1))
        f.depth.withUnsafeBufferPointer { d in
            for v in Swift.stride(from: 0, to: f.height, by: stride) {
                for u in Swift.stride(from: 0, to: f.width, by: stride) {
                    let k = v * f.width + u
                    let z = d[k]
                    guard z.isFinite, z >= minRange, z <= maxRange + 0.5 else { continue }
                    if let c = f.confidence, c[k] < 1 { continue }
                    let pc = SIMD4((Float(u) - cx) * z / fx, -(Float(v) - cy) * z / fy, -z, 1)
                    let pw = T * pc
                    points.append(SIMD3(pw.x, pw.y, pw.z))
                }
            }
        }

        // the floor: the lowest 2-cm height band with a good share of the points
        let found = Self.floor(points.map(\.y), below: cam.y)
        let floorY = found ?? floorHint ?? (cam.y - cameraHeight)

        // radar: per sector, a histogram of horizontal ranges of the obstacle points
        let bins = Int((maxRange / binSize).rounded(.up))
        var hist = [Int32](repeating: 0, count: sectorCount * bins)
        var seen = [Bool](repeating: false, count: sectorCount)
        for p in points {
            let rel = p - cam
            let x = simd_dot(rel, right), y = simd_dot(rel, fwd)
            guard y > 0.01 else { continue }
            let a = atan2(x, y)
            guard abs(a) < fieldOfView / 2 else { continue }
            let s = min(sectorCount - 1, Int((a + fieldOfView / 2) / fieldOfView * Float(sectorCount)))
            seen[s] = true
            let h = p.y - floorY
            guard obstacleBand.contains(h) else { continue }
            let r = (x * x + y * y).squareRoot()
            guard r < maxRange else { continue }
            hist[s * bins + Int(r / binSize)] += 1
        }
        var sectors = [Double?](repeating: nil, count: sectorCount)
        var nearest: Double?, nearestAngle: Double?
        for s in 0..<sectorCount {
            var sum: Int32 = 0
            for b in 0..<bins {
                sum += hist[s * bins + b]
                if sum >= minPoints {
                    let r = Double((Float(b) + 0.5) * binSize)
                    sectors[s] = r
                    break
                }
            }
            // the nearest; between sectors in the same bin, the one most straight ahead (a flat wall is "in front")
            let a = Double(-fieldOfView / 2 + (Float(s) + 0.5) * fieldOfView / Float(sectorCount))
            if let r = sectors[s], r < (nearest ?? .infinity) || (r == nearest && abs(a) < abs(nearestAngle ?? 9)) {
                nearest = r
                nearestAngle = a
            }
        }
        return LidarSnapshot(image: image, sectors: sectors, seen: seen, fieldOfView: Double(fieldOfView),
                             maxRange: Double(maxRange), nearest: nearest, nearestAngle: nearestAngle,
                             floorBelowCamera: Double(cam.y - floorY), floorFound: found != nil,
                             timestamp: f.timestamp)
    }

    /// The floor's height: the lowest 2-cm band (between 10 cm and 2 m below the camera) holding at least 3 % of the
    /// points (and 20 of them). Nil when the floor is not in view.
    static func floor(_ heights: [Float], below camY: Float) -> Float? {
        let lo = camY - 2.0, hi = camY - 0.10, bin: Float = 0.02
        let n = Int((hi - lo) / bin)
        guard n > 0, !heights.isEmpty else { return nil }
        var hist = [Int](repeating: 0, count: n)
        for y in heights where y >= lo && y < hi { hist[Int((y - lo) / bin)] += 1 }
        let need = max(20, heights.count * 3 / 100)
        guard let k = hist.firstIndex(where: { $0 >= need }) else { return nil }
        return lo + (Float(k) + 0.5) * bin
    }

    /// The picture: turned upright for a portrait phone, downsampled, near orange → far black (or white).
    func colourise(_ f: DepthFrame, palette: DepthPalette) -> DepthImage {
        let ds = max(1, imageDownsample)
        let w = f.height / ds, h = f.width / ds           // turned 90°: the sensor's rows become columns
        var rgba = [UInt8](repeating: 255, count: w * h * 4)
        // a look-up table, square-root spaced (more shades up close, where it matters)
        let lut: [SIMD3<UInt8>] = (0..<256).map { i in
            let t = (Float(i) / 255).squareRoot()
            let a = SIMD3<Float>(palette.near), b = SIMD3<Float>(palette.far)
            let c = a + (b - a) * t
            return SIMD3<UInt8>(UInt8(c.x.rounded()), UInt8(c.y.rounded()), UInt8(c.z.rounded()))
        }
        let span = maxRange - minRange
        f.depth.withUnsafeBufferPointer { d in
            for y in 0..<h {
                let u = min(f.width - 1, y * ds + ds / 2)
                for x in 0..<w {
                    let v = max(0, f.height - 1 - (x * ds + ds / 2))
                    let k = v * f.width + u
                    let z = d[k]
                    var c = palette.hole
                    if z.isFinite, z > 0, f.confidence.map({ $0[k] >= 1 }) ?? true {
                        let t = min(1, max(0, (z - minRange) / span))
                        c = lut[Int(t * 255)]
                    }
                    let o = (y * w + x) * 4
                    rgba[o] = c.x
                    rgba[o + 1] = c.y
                    rgba[o + 2] = c.z
                }
            }
        }
        return DepthImage(width: w, height: h, rgba: rgba)
    }
}

extension simd_float4x4 {
    /// The pose of a portrait phone standing upright with the rear camera looking forward (-z), at a height, turned
    /// by `yaw` (radians, + = to the left): what ARKit reports for the phone on the Cogu.
    static func portraitCamera(height: Float, yaw: Float = 0, pitch: Float = 0) -> simd_float4x4 {
        // landscape-right sensor axes for an upright portrait phone: x = down, y = right, z = backward
        let base = simd_float3x3(columns: (SIMD3(0, -1, 0), SIMD3(1, 0, 0), SIMD3(0, 0, 1)))
        let ry = simd_float3x3(simd_quatf(angle: yaw, axis: SIMD3(0, 1, 0)))
        let rx = simd_float3x3(simd_quatf(angle: pitch, axis: SIMD3(1, 0, 0)))
        let r = ry * rx * base
        return simd_float4x4(columns: (SIMD4(r.columns.0, 0), SIMD4(r.columns.1, 0), SIMD4(r.columns.2, 0),
                                       SIMD4(0, height, 0, 1)))
    }
}

extension simd_float3x3 {
    /// Pinhole intrinsics for a sensor of `width` × `height` pixels and a horizontal (landscape) field of view.
    static func intrinsics(width: Int, height: Int, horizontalFOV: Float) -> simd_float3x3 {
        let f = Float(width) / 2 / tan(horizontalFOV / 2)
        return simd_float3x3(columns: (SIMD3(f, 0, 0), SIMD3(0, f, 0), SIMD3(Float(width) / 2, Float(height) / 2, 1)))
    }
}

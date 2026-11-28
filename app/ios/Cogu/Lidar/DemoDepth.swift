// Synthetic LiDAR for the demo mode (DEBUG, `-demo`) and the tests: a little living room seen from the Cogu's
// camera (38.6 cm, phone upright), ray-cast into a 256 × 192 depth frame like ARKit's sceneDepth: the floor, three
// walls, the sofa on the left, a ball rolling side to side, a person walking across, a glass door with no reading
// (as the iPhone LiDAR does with glass), a little noise and a few dropouts. Sizes as in sim/ (ADR-004).

#if DEBUG
import Foundation
import simd

struct DemoDepthScene: Sendable {
    var width = 256
    var height = 192
    var cameraHeight: Float = 0.386
    var horizontalFOV: Float = 65 * .pi / 180          // landscape; ~51° across in portrait

    var intrinsics: simd_float3x3 { .intrinsics(width: width, height: height, horizontalFOV: horizontalFOV) }

    /// The frame at time t (seconds). `still` freezes the scene (tests).
    func frame(at t: Double, still: Bool = false) -> DepthFrame {
        let tt = Float(still ? 0 : t)
        let yaw = still ? 0 : 0.06 * sin(tt * 0.31)
        let T = simd_float4x4.portraitCamera(height: cameraHeight, yaw: yaw)
        let K = intrinsics
        let fx = K[0][0], fy = K[1][1], cx = K[2][0], cy = K[2][1]
        let o = SIMD3(T.columns.3.x, T.columns.3.y, T.columns.3.z)
        let R = simd_float3x3(SIMD3(T.columns.0.x, T.columns.0.y, T.columns.0.z),
                              SIMD3(T.columns.1.x, T.columns.1.y, T.columns.1.z),
                              SIMD3(T.columns.2.x, T.columns.2.y, T.columns.2.z))
        let ball = SIMD3<Float>(0.3 + 0.38 * sin(tt * 0.7), 0.11, -1.05)
        let person = SIMD2<Float>(1.1 * sin(tt * 0.23 + 1.2), -2.7)

        var depth = [Float](repeating: 0, count: width * height)
        var conf = [UInt8](repeating: 2, count: width * height)
        for v in 0..<height {
            for u in 0..<width {
                // camera-space ray with z = -1, so the hit distance along it is the depth itself
                let dc = SIMD3((Float(u) - cx) / fx, -(Float(v) - cy) / fy, -1)
                let d = R * dc
                var z = Self.hit(o, d, ball: ball, person: person)
                let k = v * width + u
                let n = Self.noise(u, v, Int(tt * 15))
                if z > 0 {
                    z += (n - 0.5) * 0.012 * z           // ~1 % noise, more far away
                    if n > 0.995 || z > 5 { z = 0 }       // dropouts, out of range
                    if u < 6 || u > width - 7 { conf[k] = 1 }
                }
                if z == 0 { conf[k] = 0 }
                depth[k] = z
            }
        }
        return DepthFrame(width: width, height: height, depth: depth, confidence: conf, intrinsics: K,
                          cameraToWorld: T, timestamp: t)
    }

    /// The nearest hit along o + s·d (s > 0), 0 if none or glass.
    static func hit(_ o: SIMD3<Float>, _ d: SIMD3<Float>, ball: SIMD3<Float>, person: SIMD2<Float>) -> Float {
        var best = Float.infinity
        var glass = false
        func take(_ s: Float, isGlass: Bool = false) {
            if s > 0.01, s < best { best = s; glass = isGlass }
        }
        // floor y = 0
        if d.y < 0 { take(-o.y / d.y) }
        // walls: back z = -4.2 (a glass door in it), left x = -1.6, right x = 2.0
        if d.z < 0 {
            let s = (-4.2 - o.z) / d.z
            let p = o + s * d
            take(s, isGlass: p.x > 0.35 && p.x < 1.25 && p.y < 2.1)
        }
        if d.x < 0 { take((-1.6 - o.x) / d.x) }
        if d.x > 0 { take((2.0 - o.x) / d.x) }
        // the sofa: a box
        take(box(o, d, lo: SIMD3(-1.55, 0, -2.3), hi: SIMD3(-0.45, 0.45, -1.45)))
        // the sofa's back
        take(box(o, d, lo: SIMD3(-1.55, 0, -2.3), hi: SIMD3(-0.45, 0.8, -2.08)))
        // the ball (size 5, 22 cm)
        let oc = o - ball
        let b = simd_dot(oc, d), a = simd_dot(d, d), c = simd_dot(oc, oc) - 0.11 * 0.11
        let disc = b * b - a * c
        if disc > 0 { take((-b - disc.squareRoot()) / a) }
        // the person: an upright cylinder, 1.70 m
        let px = o.x - person.x, pz = o.z - person.y
        let qa = d.x * d.x + d.z * d.z, qb = px * d.x + pz * d.z, qc = px * px + pz * pz - 0.19 * 0.19
        let qd = qb * qb - qa * qc
        if qa > 1e-6, qd > 0 {
            let s = (-qb - qd.squareRoot()) / qa
            let y = o.y + s * d.y
            if y > 0, y < 1.7 { take(s) }
        }
        return best.isFinite && !glass ? best : 0
    }

    static func box(_ o: SIMD3<Float>, _ d: SIMD3<Float>, lo: SIMD3<Float>, hi: SIMD3<Float>) -> Float {
        let inv = 1 / d
        let t0 = (lo - o) * inv, t1 = (hi - o) * inv
        let tmin = simd_reduce_max(simd_min(t0, t1)), tmax = simd_reduce_min(simd_max(t0, t1))
        return tmax >= max(tmin, 0) ? tmin : .infinity
    }

    /// A cheap repeatable hash noise in 0…1.
    static func noise(_ u: Int, _ v: Int, _ t: Int) -> Float {
        var h = UInt32(truncatingIfNeeded: u &* 73_856_093 ^ v &* 19_349_663 ^ t &* 83_492_791)
        h ^= h >> 13
        h &*= 0x5bd1_e995
        h ^= h >> 15
        return Float(h & 0xFFFF) / 65535
    }
}
#endif

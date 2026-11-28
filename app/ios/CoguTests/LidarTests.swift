// The LiDAR processing on made-up rooms: depth frames ray-cast from a portrait phone (as ARKit gives them), then
// the radar sectors, the nearest obstacle, the floor and the coloured picture.

import Foundation
import simd
import Testing
@testable import Cogu

@Suite("LiDAR: depth → radar and picture")
struct LidarTests {
    struct Box { var lo: SIMD3<Float>; var hi: SIMD3<Float> }

    /// A 256 × 192 depth frame of a floor (y = 0), optional wall at z = wallZ and boxes, seen by an upright
    /// portrait phone at `height` looking along -z.
    func frame(height: Float = 0.386, wallZ: Float? = nil, boxes: [Box] = [], floor: Bool = true) -> DepthFrame {
        let w = 256, h = 192
        let K = simd_float3x3.intrinsics(width: w, height: h, horizontalFOV: 65 * .pi / 180)
        let T = simd_float4x4.portraitCamera(height: height)
        let R = simd_float3x3(SIMD3(T.columns.0.x, T.columns.0.y, T.columns.0.z),
                              SIMD3(T.columns.1.x, T.columns.1.y, T.columns.1.z),
                              SIMD3(T.columns.2.x, T.columns.2.y, T.columns.2.z))
        let o = SIMD3<Float>(0, height, 0)
        var depth = [Float](repeating: 0, count: w * h)
        for v in 0..<h {
            for u in 0..<w {
                let d = R * SIMD3((Float(u) - K[2][0]) / K[0][0], -(Float(v) - K[2][1]) / K[1][1], -1)
                var best = Float.infinity
                if floor, d.y < 0 { best = min(best, -o.y / d.y) }
                if let z = wallZ, d.z < 0 { best = min(best, (z - o.z) / d.z) }
                for b in boxes { best = min(best, DemoDepthScene.box(o, d, lo: b.lo, hi: b.hi)) }
                depth[v * w + u] = best.isFinite && best < 6 ? best : 0
            }
        }
        return DepthFrame(width: w, height: h, depth: depth, confidence: nil, intrinsics: K, cameraToWorld: T,
                          timestamp: 0)
    }

    let p = DepthProcessor()

    @Test func aWallInFrontIsTheNearestStraightAhead() {
        let s = p.process(frame(wallZ: -2), palette: .dark)
        let n = try! #require(s.nearest)
        #expect(abs(n - 2) < 0.06)
        #expect(abs(try! #require(s.nearestAngle)) < 0.1)
        let mid = s.sectors.count / 2
        #expect(abs(s.sectors[mid]! - 2) < 0.06)
        // farther at the edges of the view (the wall is flat): 2 / cos(angle)
        let k = s.sectors.indices.first { s.sectors[$0] != nil }!
        #expect(s.sectors[k]! > 2.05)
        #expect(s.floorFound && abs(s.floorBelowCamera - 0.386) < 0.02)
    }

    @Test func theFloorAloneIsNoObstacle() {
        let s = p.process(frame(), palette: .dark)
        #expect(s.nearest == nil)
        #expect(s.sectors.allSatisfy { $0 == nil })
        #expect(s.seen.contains(true))                                          // but it was seen: free
        #expect(s.floorFound)
    }

    @Test func aBoxOnTheLeftShowsOnTheLeft() {
        let s = p.process(frame(boxes: [Box(lo: SIMD3(-0.5, 0, -1.3), hi: SIMD3(-0.2, 0.3, -1.0))]), palette: .dark)
        let n = try! #require(s.nearest)
        #expect(abs(n - 1.02) < 0.06)
        #expect(try! #require(s.nearestAngle) < -0.05)                          // left
        let right = s.sectors[(s.sectors.count / 2 + 2)...]
        #expect(right.allSatisfy { $0 == nil })
    }

    @Test func tooLowOrTooHighIsNotInTheWay() {
        let rug = Box(lo: SIMD3(-0.5, 0, -1.5), hi: SIMD3(0.5, 0.02, -1.0))           // 2 cm
        let shelf = Box(lo: SIMD3(-0.5, 0.9, -1.5), hi: SIMD3(0.5, 1.1, -1.0))        // above the Cogu
        let s = p.process(frame(boxes: [rug, shelf]), palette: .dark)
        #expect(s.nearest == nil)
    }

    @Test func inTheHandTheFloorIsFound() {
        // phone at 1.2 m: the floor is found, so the 30-cm box still counts (assuming 38.6 cm it would not)
        let s = p.process(frame(height: 1.2, boxes: [Box(lo: SIMD3(-0.3, 0, -2.5), hi: SIMD3(0.3, 0.3, -2.2))]),
                          palette: .dark)
        #expect(s.floorFound && abs(s.floorBelowCamera - 1.2) < 0.03)
        #expect(abs(try! #require(s.nearest) - 2.2) < 0.07)
        #expect(DepthProcessor.floor([], below: 1) == nil)
    }

    @Test func lowConfidenceIsIgnored() {
        var f = frame(wallZ: -2)
        f.confidence = [UInt8](repeating: 0, count: f.depth.count)
        let s = p.process(f, palette: .dark)
        #expect(s.nearest == nil && !s.seen.contains(true))
        #expect(s.image.pixel(10, 10) == DepthPalette.dark.hole)
    }

    @Test func thePictureIsUprightNearOrangeFarDark() {
        // sensor rows in the bottom half (v large) are the world's left in a portrait phone
        let w = 256, h = 192
        var depth = [Float](repeating: 0, count: w * h)
        for v in 0..<h { for u in 0..<w { depth[v * w + u] = v >= h / 2 ? 0.15 : 5.0 } }
        let f = DepthFrame(width: w, height: h, depth: depth, confidence: nil,
                           intrinsics: .intrinsics(width: w, height: h, horizontalFOV: 1.1),
                           cameraToWorld: .portraitCamera(height: 0.386), timestamp: 0)
        let img = p.colourise(f, palette: .dark)
        #expect(img.width == 96 && img.height == 128)                           // portrait
        #expect(img.pixel(5, 60) == DepthPalette.dark.near)                     // left: near, orange
        #expect(img.pixel(90, 60) == DepthPalette.dark.far)                     // right: far, black
        let light = p.colourise(f, palette: .light)
        #expect(light.pixel(90, 60) == DepthPalette.light.far)                  // white in light mode
        #expect(img.cgImage()?.width == 96)
    }

    @Test func theDemoRoomHasTheSofaAndTheBall() {
        let scene = DemoDepthScene()
        let f = scene.frame(at: 0, still: true)
        #expect(f.depth.count == 256 * 192)
        #expect(f.depth.contains(0))                                            // the glass door, dropouts
        let s = p.process(f, palette: .light)
        let n = try! #require(s.nearest)
        #expect(n > 0.8 && n < 1.3)                                             // the ball at ~1 m
        #expect(s.sectors.prefix(s.sectors.count / 3).contains { $0 != nil })    // the sofa, left
    }
}

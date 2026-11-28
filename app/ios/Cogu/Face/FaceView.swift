// Draws a FacePose: two tall rounded eyes in ink with a highlight, lids and brows that carry the mood, an orange
// mouth that opens with the voice, orange cheeks. White face in light mode, black in dark mode (the Cogu palette).
// TimelineView ticks at 60 fps while the face is on screen; FaceDriver steps the animator with the real time.

import QuartzCore
import SwiftUI

/// Holds the animator between frames (a class, so stepping it does not re-render anything by itself).
@MainActor
final class FaceDriver {
    private var animator = FaceAnimator(seed: UInt64(Date().timeIntervalSince1970))
    private var last: Date?

    func pose(at date: Date, _ inputs: FaceInputs) -> FacePose {
        let dt = last.map { date.timeIntervalSince($0) } ?? 1 / 60
        last = date
        return animator.step(dt: dt, inputs)
    }
}

struct FaceView: View {
    let voice: CoguVoice
    let phase: FaceState            // idle / listening / thinking (speaking comes from the voice)
    var lookAt: SIMD2<Double>?
    var active = true

    @State private var driver = FaceDriver()
    @Environment(\.accessibilityReduceMotion) private var reduceMotion

    var body: some View {
        TimelineView(.animation(minimumInterval: 1 / 60, paused: !active)) { context in
            let pose = currentPose(at: context.date)
            Canvas { gc, size in
                FaceRenderer.draw(pose, in: &gc, size: size)
            }
        }
    }

    private func currentPose(at date: Date) -> FacePose {
        let (mouth, energy) = voice.mouth(at: CACurrentMediaTime())
        let state: FaceState = voice.isSpeaking ? .speaking : phase
        let inputs = FaceInputs(state: state, mood: voice.isSpeaking ? voice.mood : .neutral, mouth: mouth,
                                energy: energy, lookAt: lookAt, reduceMotion: reduceMotion)
        return driver.pose(at: date, inputs)
    }
}

enum FaceRenderer {
    /// The face's centre and unit for a canvas size (shared with the touch → gaze mapping).
    static func layout(_ size: CGSize) -> (center: CGPoint, unit: CGFloat) {
        let unit = min(size.width, size.height * 0.58)
        return (CGPoint(x: size.width / 2, y: size.height * 0.44), unit)
    }

    static func draw(_ p: FacePose, in gc: inout GraphicsContext, size: CGSize) {
        let (c, s) = layout(size)
        let ink = GraphicsContext.Shading.color(Theme.ink)
        let canvas = GraphicsContext.Shading.color(Theme.canvas)
        let orange = GraphicsContext.Shading.color(Theme.orange)

        gc.fill(Path(CGRect(origin: .zero, size: size)), with: canvas)

        // the head: move, roll, breathe
        var g = gc
        g.translateBy(x: c.x + CGFloat(p.head.x) * s, y: c.y + CGFloat(p.head.y) * s)
        g.rotate(by: .radians(p.tilt))
        g.scaleBy(x: 1 + CGFloat(p.breathe), y: 1 + CGFloat(p.breathe))

        let gx = CGFloat(p.gaze.x), gy = CGFloat(p.gaze.y)
        let eyeY = -0.08 * s
        let ew = 0.2 * s, eh0 = 0.28 * s * CGFloat(p.eyeScale)

        // the eyes
        for side in [-1.0, 1.0] as [CGFloat] {
            // the eye on the side he looks to is a little bigger (as if turning toward it)
            let near = 1 + 0.07 * side * gx
            let w = ew * near
            let open = max(0.07, 1 - CGFloat(p.blink))
            let h = eh0 * near * open
            let cx = side * 0.2 * s + gx * 0.055 * s
            let cy = eyeY + gy * 0.045 * s + (1 - open) * eh0 * 0.12
            let rect = CGRect(x: cx - w / 2, y: cy - h / 2, width: w, height: h)
            g.fill(Path(roundedRect: rect, cornerRadius: min(w, h) * 0.48, style: .continuous), with: ink)

            if open > 0.5 {                                   // the highlights
                let hr = 0.026 * s * near
                // (below a drooping lid, so the lid's edge is not bitten by it)
                let hp = CGPoint(x: cx + w * 0.2 + gx * 0.012 * s,
                                 y: cy - h * 0.24 + gy * 0.01 * s + CGFloat(p.droop) * h * 0.85)
                g.fill(Path(ellipseIn: CGRect(x: hp.x - hr, y: hp.y - hr, width: hr * 2, height: hr * 2)),
                       with: canvas)
                let hr2 = hr * 0.45
                let hp2 = CGPoint(x: hp.x - w * 0.18, y: hp.y + h * 0.2)
                g.opacity = 0.8
                g.fill(Path(ellipseIn: CGRect(x: hp2.x - hr2, y: hp2.y - hr2, width: hr2 * 2, height: hr2 * 2)),
                       with: canvas)
                g.opacity = 1
            }

            // upper lid: comes down (droop), the outer corner lower when sad
            let top = rect.minY - 2
            let lidY = rect.minY + CGFloat(p.droop) * h
            let tiltDrop = CGFloat(p.lidTilt) * 0.35 * h
            let outerX = side < 0 ? rect.minX - 2 : rect.maxX + 2
            let innerX = side < 0 ? rect.maxX + 2 : rect.minX - 2
            if p.droop > 0.01 || abs(p.lidTilt) > 0.01 {
                var lid = Path()
                lid.move(to: CGPoint(x: outerX, y: top - h))
                lid.addLine(to: CGPoint(x: innerX, y: top - h))
                lid.addLine(to: CGPoint(x: innerX, y: lidY - tiltDrop * 0.3))
                lid.addQuadCurve(to: CGPoint(x: outerX, y: lidY + tiltDrop),           // a soft, curved edge
                                 control: CGPoint(x: cx, y: lidY + tiltDrop * 0.35 + 0.12 * h * CGFloat(p.droop)))
                lid.closeSubpath()
                g.fill(lid, with: canvas)
            }
            // lower lid: rises in a curve (squint), the eye becomes a happy arch
            if p.squint > 0.01 {
                let lw = w * 1.7, lh = h * 1.15
                let ly = rect.maxY + lh * 0.5 - CGFloat(p.squint) * h * 0.55
                g.fill(Path(ellipseIn: CGRect(x: cx - lw / 2, y: ly - lh / 2, width: lw, height: lh)), with: canvas)
            }

            // brow
            let bw = 0.12 * s, bh = 0.028 * s
            let by = eyeY - eh0 * 0.5 - 0.075 * s - CGFloat(p.browRaise) * 0.045 * s + CGFloat(p.blink) * 0.012 * s
            var b = g
            b.translateBy(x: side * 0.2 * s + gx * 0.03 * s, y: by + gy * 0.015 * s)
            b.rotate(by: .radians(Double(side) * p.browTilt * 0.28))
            b.fill(Path(roundedRect: CGRect(x: -bw / 2, y: -bh / 2, width: bw, height: bh), cornerRadius: bh / 2),
                   with: ink)
        }

        // cheeks (after the eyes: the happy lower lids would cover them)
        for side in [-1.0, 1.0] as [CGFloat] {
            let r = 0.055 * s
            let cc = CGPoint(x: side * 0.29 * s + gx * 0.012 * s, y: eyeY + 0.2 * s)
            g.opacity = 0.12 + 0.3 * p.cheeks
            g.fill(Path(ellipseIn: CGRect(x: cc.x - r * 1.25, y: cc.y - r * 0.8, width: r * 2.5, height: r * 1.6)),
                   with: orange)
        }
        g.opacity = 1

        // the mouth
        let mc = CGPoint(x: gx * 0.015 * s, y: eyeY + 0.29 * s + gy * 0.01 * s)
        let mw = 0.15 * s * CGFloat(p.mouth.width)
        let mh = 0.16 * s * CGFloat(p.mouth.open)
        let corner = -CGFloat(p.smile) * 0.022 * s
        if mh < 0.014 * s {
            var m = Path()
            m.move(to: CGPoint(x: mc.x - mw / 2, y: mc.y + corner))
            m.addQuadCurve(to: CGPoint(x: mc.x + mw / 2, y: mc.y + corner),
                           control: CGPoint(x: mc.x, y: mc.y + CGFloat(p.smile) * 0.07 * s + mh))
            g.stroke(m, with: orange, style: StrokeStyle(lineWidth: 0.026 * s, lineCap: .round))
        } else {
            let left = CGPoint(x: mc.x - mw / 2, y: mc.y + corner)
            let right = CGPoint(x: mc.x + mw / 2, y: mc.y + corner)
            var m = Path()
            m.move(to: left)
            m.addQuadCurve(to: right, control: CGPoint(x: mc.x, y: mc.y - mh * 0.45 + CGFloat(p.smile) * 0.02 * s))
            m.addQuadCurve(to: left, control: CGPoint(x: mc.x, y: mc.y + mh * 1.35 + CGFloat(p.smile) * 0.02 * s))
            m.closeSubpath()
            g.fill(m, with: .color(Theme.hero))
            if p.mouth.open > 0.3 {                           // the tongue
                var t = g
                t.clip(to: m)
                let tw = mw * 0.62, th = mh * 0.7
                t.opacity = 0.85
                t.fill(Path(ellipseIn: CGRect(x: mc.x - tw / 2, y: mc.y + mh * 0.62 - th / 2, width: tw,
                                              height: th)), with: orange)
            }
            g.stroke(m, with: orange, style: StrokeStyle(lineWidth: 0.022 * s, lineCap: .round, lineJoin: .round))
        }

        // listening: sound waves at the sides, like ears turned to you
        if p.listening > 0.02 {
            for side in [-1.0, 1.0] as [CGFloat] {
                for k in 0..<3 {
                    let phase = (p.time * 0.9 + Double(k) / 3).truncatingRemainder(dividingBy: 1)
                    let r = (0.39 + 0.08 * CGFloat(phase)) * s
                    var arc = Path()
                    let a0: Double = side < 0 ? 180 - 22 : -22, a1: Double = side < 0 ? 180 + 22 : 22
                    arc.addArc(center: CGPoint(x: 0, y: eyeY + 0.06 * s), radius: r, startAngle: .degrees(a0),
                               endAngle: .degrees(a1), clockwise: false)
                    g.opacity = p.listening * (1 - phase) * 0.9
                    g.stroke(arc, with: orange, style: StrokeStyle(lineWidth: 0.018 * s, lineCap: .round))
                }
            }
            g.opacity = 1
        }

        // thinking: three dots rising beside the head
        if p.thinking > 0.02 {
            for k in 0..<3 {
                let phase = (p.time * 1.4 - Double(k) * 0.25).truncatingRemainder(dividingBy: 1)
                let pulse = 0.5 + 0.5 * sin(2 * .pi * (phase < 0 ? phase + 1 : phase))
                let r = (0.018 + 0.008 * CGFloat(k)) * s * (0.85 + 0.25 * CGFloat(pulse))
                let pt = CGPoint(x: 0.3 * s + CGFloat(k) * 0.055 * s, y: eyeY - 0.3 * s - CGFloat(k) * 0.05 * s)
                g.opacity = p.thinking * (0.45 + 0.55 * pulse)
                g.fill(Path(ellipseIn: CGRect(x: pt.x - r, y: pt.y - r, width: r * 2, height: r * 2)), with: orange)
            }
            g.opacity = 1
        }
    }
}

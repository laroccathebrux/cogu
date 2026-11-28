// The velocity joystick: up/down is forward/back, left/right is turning. Lets go -> back to the centre (zero).

import SwiftUI

struct Joystick: View {
    var enabled: Bool
    /// Both axes in -1...1: forward up, right positive.
    var onChange: (_ forward: Double, _ right: Double) -> Void
    var onRelease: () -> Void

    @State private var knob: CGSize = .zero

    var body: some View {
        GeometryReader { geo in
            let side = min(geo.size.width, geo.size.height)
            let radius = side / 2
            let knobRadius = side * 0.17
            let travel = radius - knobRadius
            ZStack {
                Circle()
                    .fill(Color.secondary.opacity(0.12))
                Circle()
                    .strokeBorder(Color.secondary.opacity(0.35), lineWidth: 1.5)
                Path { p in
                    p.move(to: CGPoint(x: radius, y: knobRadius))
                    p.addLine(to: CGPoint(x: radius, y: side - knobRadius))
                    p.move(to: CGPoint(x: knobRadius, y: radius))
                    p.addLine(to: CGPoint(x: side - knobRadius, y: radius))
                }
                .stroke(Color.secondary.opacity(0.25), style: StrokeStyle(lineWidth: 1, dash: [4, 4]))
                VStack {
                    Text("frente").padding(.top, 6)
                    Spacer()
                    Text("ré").padding(.bottom, 6)
                }
                .font(.caption2)
                .foregroundStyle(.secondary)
                Circle()
                    .fill(enabled ? Color.accentColor : Color.gray)
                    .frame(width: knobRadius * 2, height: knobRadius * 2)
                    .shadow(radius: 3)
                    .offset(knob)
            }
            .frame(width: side, height: side)
            .contentShape(Circle())
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { g in
                        guard enabled else { return }
                        var dx = g.location.x - radius
                        var dy = g.location.y - radius
                        let d = hypot(dx, dy)
                        if d > travel {
                            dx *= travel / d
                            dy *= travel / d
                        }
                        knob = CGSize(width: dx, height: dy)
                        onChange(-dy / travel, dx / travel)
                    }
                    .onEnded { _ in
                        withAnimation(.spring(duration: 0.2)) { knob = .zero }
                        onRelease()
                    }
            )
            .position(x: geo.size.width / 2, y: geo.size.height / 2)
        }
        .aspectRatio(1, contentMode: .fit)
        .opacity(enabled ? 1 : 0.45)
        .onChange(of: enabled) { _, on in
            if !on { knob = .zero }
        }
        .accessibilityLabel("Joystick de velocidade")
    }
}

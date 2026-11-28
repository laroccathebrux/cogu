// The velocity joystick: up/down is forward/back, left/right is turning. Let go -> back to the centre (zero).

import SwiftUI

struct Joystick: View {
    var enabled: Bool
    /// Both axes in -1...1: forward up, right positive.
    var onChange: (_ forward: Double, _ right: Double) -> Void
    var onRelease: () -> Void

    @State private var knob: CGSize = .zero
    @State private var dragging = false

    var body: some View {
        GeometryReader { geo in
            let side = min(geo.size.width, geo.size.height)
            let radius = side / 2
            let knobRadius = side * 0.16
            let travel = radius - knobRadius - 6
            ZStack {
                Circle().fill(Theme.surface)
                Circle()
                    .strokeBorder(Theme.line, lineWidth: 1.5)
                    .padding(side * 0.17)
                // direction marks
                ForEach(Array(marks.enumerated()), id: \.offset) { _, m in
                    Image(systemName: m.symbol)
                        .font(.body.weight(.bold))
                        .foregroundStyle(.tertiary)
                        .offset(x: m.dx * (radius - 22), y: m.dy * (radius - 22))
                }
                // the pull from the centre
                Path { p in
                    p.move(to: CGPoint(x: radius, y: radius))
                    p.addLine(to: CGPoint(x: radius + knob.width, y: radius + knob.height))
                }
                .stroke(Theme.orange.opacity(0.28), style: StrokeStyle(lineWidth: knobRadius * 0.9, lineCap: .round))
                // the knob
                Circle()
                    .fill(enabled ? Theme.orange : Theme.line)
                    .overlay(Circle().strokeBorder(.white.opacity(enabled ? 0.9 : 0.4), lineWidth: 3))
                    .frame(width: knobRadius * 2, height: knobRadius * 2)
                    .scaleEffect(dragging ? 1.06 : 1)
                    .shadow(color: enabled ? Theme.orange.opacity(0.35) : .clear, radius: 12, y: 6)
                    .offset(knob)
            }
            .frame(width: side, height: side)
            .contentShape(Circle())
            .gesture(
                DragGesture(minimumDistance: 0)
                    .onChanged { g in
                        guard enabled else { return }
                        if !dragging { dragging = true }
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
                        dragging = false
                        withAnimation(.spring(duration: 0.25, bounce: 0.35)) { knob = .zero }
                        onRelease()
                    }
            )
            .position(x: geo.size.width / 2, y: geo.size.height / 2)
        }
        .aspectRatio(1, contentMode: .fit)
        .animation(Theme.snappy, value: dragging)
        .sensoryFeedback(.impact(weight: .light), trigger: dragging)
        .onChange(of: enabled) { _, on in
            if !on {
                knob = .zero
                dragging = false
            }
        }
        .accessibilityElement()
        .accessibilityLabel("Joystick de direção")
        .accessibilityHint(enabled ? "Arraste para cima para andar, para os lados para virar" : "Indisponível")
    }

    private var marks: [(symbol: String, dx: CGFloat, dy: CGFloat)] {
        [("chevron.up", 0, -1), ("chevron.down", 0, 1), ("arrow.counterclockwise", -1, 0), ("arrow.clockwise", 1, 0)]
    }
}

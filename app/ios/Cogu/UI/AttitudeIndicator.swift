// An artificial horizon for the Cogu's body: the horizon line tilts with the roll and moves with the pitch, as the
// medula's IMU reports them. Orange is the ground.

import SwiftUI

struct AttitudeIndicator: View {
    let roll: Double     // degrees, right side down positive
    let pitch: Double    // degrees, nose up positive

    /// Pixels per degree of pitch, as a fraction of the diameter.
    private let pitchScale = 0.012

    var body: some View {
        GeometryReader { geo in
            let d = min(geo.size.width, geo.size.height)
            let shift = min(0.45, max(-0.45, pitch * pitchScale)) * d
            ZStack {
                Circle().fill(Color.white.opacity(0.08))
                // ground: a big orange half-plane, rotated and shifted
                Rectangle()
                    .fill(Theme.orange)
                    .frame(width: d * 2, height: d * 2)
                    .offset(y: d + shift)
                    .rotationEffect(.degrees(-roll))
                // pitch ladder
                ForEach([-10.0, 10.0], id: \.self) { deg in
                    Capsule()
                        .fill(Color.white.opacity(0.5))
                        .frame(width: d * 0.22, height: 1.5)
                        .offset(y: shift - deg * pitchScale * d)
                        .rotationEffect(.degrees(-roll))
                }
                // the body: fixed wings and centre dot
                HStack(spacing: d * 0.12) {
                    Capsule().fill(.white).frame(width: d * 0.2, height: 3)
                    Circle().fill(.white).frame(width: 6, height: 6)
                    Capsule().fill(.white).frame(width: d * 0.2, height: 3)
                }
            }
            .frame(width: d, height: d)
            .clipShape(Circle())
            .overlay(Circle().strokeBorder(Color.white.opacity(0.18), lineWidth: 1.5))
            .animation(.linear(duration: 0.1), value: roll)
            .animation(.linear(duration: 0.1), value: pitch)
        }
        .accessibilityElement(children: .ignore)
        .accessibilityLabel("Inclinação")
        .accessibilityValue("roll \(Int(roll.rounded())) graus, pitch \(Int(pitch.rounded())) graus")
    }
}

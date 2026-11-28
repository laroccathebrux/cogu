// PARE: always on screen, always active (even before connecting: it is the habit that matters). Latched: after a
// tap the Cogu stays stopped and the joystick locked until "Liberar o joystick".

import SwiftUI

struct StopButton: View {
    let stopped: Bool
    let action: () -> Void

    var body: some View {
        Button(action: action) {
            HStack(spacing: Theme.s3) {
                Image(systemName: stopped ? "lock.fill" : "hand.raised.fill")
                    .font(.title2.weight(.bold))
                    .contentTransition(.symbolEffect(.replace))
                Text(stopped ? "PARADO" : "PARE")
                    .font(.title.weight(.black))
                    .tracking(2)
            }
            .foregroundStyle(.white)
            .frame(maxWidth: .infinity, minHeight: 68)
            .background(Theme.orange, in: Capsule())
            .shadow(color: Theme.orange.opacity(0.35), radius: 14, y: 6)
        }
        .buttonStyle(PressScale())
        .sensoryFeedback(.impact(weight: .heavy), trigger: stopped) { _, now in now }
        .padding(.horizontal, Theme.s5)
        .padding(.top, Theme.s3)
        .padding(.bottom, Theme.s2)
        .background {
            LinearGradient(colors: [Theme.canvas.opacity(0), Theme.canvas, Theme.canvas],
                           startPoint: .top, endPoint: .bottom)
                .ignoresSafeArea()
        }
        .animation(Theme.snappy, value: stopped)
        .accessibilityLabel(stopped ? "Parado" : "Pare")
        .accessibilityHint("Para o Cogu na hora")
    }
}

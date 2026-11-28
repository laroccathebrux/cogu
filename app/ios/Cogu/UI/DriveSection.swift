// "Direção": the joystick and what it is asking for. After a PARE the joystick stays locked until released here.

import SwiftUI

struct DriveSection: View {
    let link: CoguLink

    var body: some View {
        VStack(alignment: .leading, spacing: Theme.s3) {
            HStack(alignment: .firstTextBaseline) {
                SectionLabel(text: "Direção")
                Spacer()
                Text("\(Theme.number(link.control.vx, digits: 2, sign: true)) m/s · \(Theme.number(link.control.wz, digits: 2, sign: true)) rad/s")
                    .font(.footnote.monospacedDigit())
                    .foregroundStyle(.secondary)
                    .contentTransition(.numericText())
            }
            ZStack {
                Joystick(enabled: canDrive,
                         onChange: { f, r in link.setJoystick(forward: f, right: r) },
                         onRelease: { link.joystickReleased() })
                    .frame(maxWidth: 290)
                if link.control.stopped {
                    Button {
                        link.release()
                    } label: {
                        Label("Liberar o joystick", systemImage: "lock.open.fill")
                            .font(.headline)
                            .padding(.horizontal, Theme.s5)
                            .frame(minHeight: 50)
                            .foregroundStyle(Theme.canvas)
                            .background(Theme.ink, in: Capsule())
                    }
                    .buttonStyle(PressScale())
                    .transition(.scale(scale: 0.9).combined(with: .opacity))
                } else if let why = lockedReason {
                    Text(why)
                        .font(.subheadline.weight(.semibold))
                        .foregroundStyle(Theme.ink)
                        .padding(.horizontal, Theme.s4)
                        .padding(.vertical, Theme.s2)
                        .background(Theme.canvas, in: Capsule())
                        .transition(.opacity)
                }
            }
            .frame(maxWidth: .infinity)
            .animation(Theme.snappy, value: link.control.stopped)
        }
    }

    /// The medula only walks when standing: sitting or lying, the velocity is ignored, so the joystick says so.
    private var standing: Bool { link.telemetry?.state == .walking }

    private var canDrive: Bool { link.isSending && !link.control.stopped && standing }

    private var lockedReason: String? {
        guard link.isSending, !link.control.stopped, !standing else { return nil }
        return "Fique em pé para andar"
    }
}

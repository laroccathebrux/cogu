// The one screen of v0: connection, telemetry, postures, the joystick and a PARE that is always on screen.

import SwiftUI

struct ContentView: View {
    let link: CoguLink

    var body: some View {
        ScrollView {
            VStack(spacing: 16) {
                status
                TelemetryPanel(telemetry: link.telemetry, stats: link.stats, rssi: link.rssi, now: link.now)
                postures
                drive
            }
            .padding()
        }
        .scrollBounceBehavior(.basedOnSize)
        .safeAreaInset(edge: .bottom) { stopButton }
    }

    // MARK: connection

    private var status: some View {
        HStack(spacing: 10) {
            Circle().fill(statusColor).frame(width: 12, height: 12)
            VStack(alignment: .leading, spacing: 2) {
                Text(link.phase.label).font(.headline)
                if let name = link.peripheralName, link.phase != .scanning {
                    Text(name).font(.caption).foregroundStyle(.secondary)
                }
            }
            Spacer()
            Text("Cogu v0").font(.caption).foregroundStyle(.secondary)
        }
        .padding()
        .background(.background.secondary, in: RoundedRectangle(cornerRadius: 14))
    }

    private var statusColor: Color {
        switch link.phase {
        case .connected: link.isSending ? .green : .yellow
        case .scanning, .connecting, .discovering, .reconnecting, .starting: .yellow
        case .bluetoothOff, .unauthorized, .unsupported: .red
        }
    }

    // MARK: postures

    private var postures: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack {
                Text("Postura").font(.headline)
                Spacer()
                if link.control.synced, let t = link.telemetry {
                    Text(t.postureId == link.control.postureId ? "pedido atendido" : "pedido enviado…")
                        .font(.caption).foregroundStyle(.secondary)
                }
            }
            HStack(spacing: 10) {
                postureButton("Em pé", subtitle: "levanta", icon: "figure.stand", .stand)
                postureButton("Senta", subtitle: nil, icon: "chair.fill", .sit)
                postureButton("Deita", subtitle: nil, icon: "bed.double.fill", .lie)
            }
        }
    }

    private func postureButton(_ title: String, subtitle: String?, icon: String, _ posture: Posture) -> some View {
        let current = link.control.synced && link.control.posture == posture
        return Button {
            link.request(posture)
        } label: {
            VStack(spacing: 4) {
                Image(systemName: icon).font(.title2)
                Text(title).font(.subheadline.bold())
                Text(subtitle ?? " ").font(.caption2).opacity(subtitle == nil ? 0 : 0.8)
            }
            .frame(maxWidth: .infinity, minHeight: 72)
        }
        .buttonStyle(.bordered)
        .tint(current ? .accentColor : .secondary)
        .disabled(!link.isSending)
    }

    // MARK: joystick

    private var drive: some View {
        VStack(spacing: 8) {
            HStack {
                Text("Velocidade").font(.headline)
                Spacer()
                Text(String(format: "%+.2f m/s · %+.2f rad/s", link.control.vx, link.control.wz))
                    .font(.caption.monospacedDigit()).foregroundStyle(.secondary)
            }
            ZStack {
                Joystick(enabled: link.isSending && !link.control.stopped,
                         onChange: { f, r in link.setJoystick(forward: f, right: r) },
                         onRelease: { link.joystickReleased() })
                    .frame(maxWidth: 260)
                if link.control.stopped {
                    Button {
                        link.release()
                    } label: {
                        Label("Parado: liberar o joystick", systemImage: "lock.open.fill")
                            .padding(.horizontal, 6)
                    }
                    .buttonStyle(.borderedProminent)
                    .tint(.orange)
                }
            }
            .frame(maxWidth: .infinity)
        }
    }

    // MARK: PARE

    private var stopButton: some View {
        Button {
            link.stop()
        } label: {
            Text("PARE")
                .font(.system(size: 34, weight: .heavy, design: .rounded))
                .frame(maxWidth: .infinity, minHeight: 64)
        }
        .buttonStyle(.borderedProminent)
        .tint(.red)
        .sensoryFeedback(.impact(weight: .heavy), trigger: link.control.stopped) { _, now in now }
        .padding(.horizontal)
        .padding(.top, 8)
        .padding(.bottom, 4)
        .background(.bar)
        .accessibilityHint("Para o Cogu na hora")
    }
}

#Preview {
    ContentView(link: CoguLink())
}

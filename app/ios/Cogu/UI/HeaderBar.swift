// Top of the screen: the "cogu." wordmark, the connection pill (opens the link details) and the battery.

import SwiftUI

struct HeaderBar: View {
    let link: CoguLink
    var onDetails: () -> Void

    var body: some View {
        HStack(alignment: .center, spacing: Theme.s2) {
            (Text("cogu") + Text(".").foregroundStyle(Theme.orange))
                .font(.title.weight(.black))
                .tracking(-0.5)
                .foregroundStyle(Theme.ink)
                .accessibilityLabel("Cogu")
            Spacer(minLength: Theme.s2)
            Button(action: onDetails) {
                HStack(spacing: Theme.s2) {
                    ConnectionDot(phase: link.phase)
                    Text(shortLabel)
                        .font(.subheadline.weight(.semibold))
                        .foregroundStyle(Theme.ink)
                        .lineLimit(1)
                        .fixedSize()
                    if let bars = signalLevel {
                        Image(systemName: "cellularbars", variableValue: bars)
                            .font(.footnote)
                            .foregroundStyle(Theme.ink)
                    }
                }
                .padding(.horizontal, Theme.s3)
                .frame(minHeight: Theme.minTap)
                .background(Theme.surface, in: Capsule())
            }
            .buttonStyle(.plain)
            .accessibilityLabel("Ligação: \(link.phase.label)")
            .accessibilityHint("Mostra os detalhes da ligação")
            if let t = link.telemetry, link.isConnected {
                BatteryPill(volts: t.battery, low: t.flags.contains(.lowBattery) || t.flags.contains(.cutoff))
            }
        }
    }

    private var shortLabel: String {
        switch link.phase {
        case .connected: "Conectado"
        case .scanning: "Procurando"
        case .connecting, .discovering, .starting: "Conectando"
        case .reconnecting: "Reconectando"
        case .bluetoothOff: "Bluetooth desligado"
        case .unauthorized: "Sem permissão"
        case .unsupported: "Sem Bluetooth"
        }
    }

    /// RSSI -90 … -50 dBm as 0 … 1.
    private var signalLevel: Double? {
        guard link.isConnected, let rssi = link.rssi else { return nil }
        return min(1, max(0, Double(rssi + 90) / 40))
    }
}

/// Orange and pulsing while looking, solid orange when connected, hollow when Bluetooth is not usable.
struct ConnectionDot: View {
    let phase: CoguLink.Phase
    @State private var pulse = false

    var body: some View {
        ZStack {
            if busy {
                Circle()
                    .fill(Theme.orange.opacity(0.3))
                    .frame(width: 18, height: 18)
                    .scaleEffect(pulse ? 1.1 : 0.5)
                    .opacity(pulse ? 0 : 1)
            }
            Circle()
                .strokeBorder(Theme.orange, lineWidth: 2)
                .background(Circle().fill(dead ? Color.clear : Theme.orange))
                .frame(width: 10, height: 10)
        }
        .frame(width: 18, height: 18)
        .onAppear { animate() }
        .onChange(of: busy) { _, _ in animate() }
        .accessibilityHidden(true)
    }

    private var busy: Bool {
        switch phase {
        case .scanning, .connecting, .discovering, .reconnecting, .starting: true
        default: false
        }
    }

    private var dead: Bool { phase == .bluetoothOff || phase == .unauthorized || phase == .unsupported }

    private func animate() {
        pulse = false
        guard busy else { return }
        withAnimation(.easeOut(duration: 1.2).repeatForever(autoreverses: false)) { pulse = true }
    }
}

/// 2S LiPo: 6,8 V empty … 8,4 V full, shown as a percentage (the volts are in the details).
struct BatteryPill: View {
    let volts: Double
    let low: Bool

    private var fraction: Double { min(1, max(0, (volts - 6.8) / 1.6)) }

    var body: some View {
        HStack(spacing: Theme.s1) {
            Image(systemName: symbol)
                .symbolRenderingMode(.hierarchical)
            Text("\(Int((fraction * 100).rounded()))%")
                .font(.subheadline.weight(.semibold).monospacedDigit())
        }
        .foregroundStyle(low ? Theme.orange : Theme.ink)
        .padding(.horizontal, Theme.s3)
        .frame(minHeight: Theme.minTap)
        .background(Theme.surface, in: Capsule())
        .accessibilityElement(children: .ignore)
        .accessibilityLabel("Bateria \(Int((fraction * 100).rounded())) por cento, \(Theme.number(volts, digits: 2)) volts")
    }

    private var symbol: String {
        switch fraction {
        case ..<0.15: "battery.0percent"
        case ..<0.4: "battery.25percent"
        case ..<0.65: "battery.50percent"
        case ..<0.9: "battery.75percent"
        default: "battery.100percent"
        }
    }
}

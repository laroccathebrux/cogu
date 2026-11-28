// What the medula reports (TELEMETRY, 10 Hz) and how the link is doing.

import SwiftUI

struct TelemetryPanel: View {
    let telemetry: Telemetry?
    let stats: LinkStats
    let rssi: Int?
    let now: Double

    private var age: Double? { stats.telemetryAge(at: now) }
    private var fresh: Bool { (age ?? .infinity) < 0.5 }

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            HStack {
                Text("Telemetria").font(.headline)
                Spacer()
                if telemetry != nil, !fresh {
                    Label("sem telemetria", systemImage: "exclamationmark.triangle.fill")
                        .font(.caption).foregroundStyle(Theme.orange)
                }
            }
            Grid(alignment: .leading, horizontalSpacing: 14, verticalSpacing: 6) {
                row("Estado", telemetry?.state.label ?? "—")
                row("Bateria", telemetry.map { String(format: "%.2f V", $0.battery) } ?? "—",
                    color: batteryColor)
                row("Roll / pitch", telemetry.map { String(format: "%+.1f° / %+.1f°", $0.roll, $0.pitch) } ?? "—")
                row("Andando a", telemetry.map { String(format: "%+.2f m/s · %+.2f rad/s", $0.vx, $0.wz) } ?? "—")
                row("Quedas", telemetry.map { "\($0.falls)" } ?? "—")
                row("Ligação", linkText)
                row("Atraso", stats.roundTripSmoothed.map { String(format: "%.0f ms (ida e volta)", $0 * 1000) } ?? "—")
            }
            .font(.callout.monospacedDigit())
            if let flags = telemetry?.flags, !flags.isEmpty {
                HStack(spacing: 6) {
                    if flags.contains(.watchdog) { badge("watchdog", Theme.orange) }
                    if flags.contains(.lowBattery) { badge("bateria baixa", Theme.orange) }
                    if flags.contains(.cutoff) { badge("corte da bateria", Theme.ink) }
                    if flags.contains(.servoFault) { badge("falha de servo", Theme.ink) }
                }
            }
        }
        .padding()
        .background(Theme.surface, in: RoundedRectangle(cornerRadius: Theme.cardRadius, style: .continuous))
    }

    private var linkText: String {
        guard telemetry != nil else { return rssi.map { "\($0) dBm" } ?? "—" }
        var s = String(format: "%.0f Hz · %.1f%% perdida", stats.telemetryRate(at: now), stats.lossPercent)
        if let rssi { s += " · \(rssi) dBm" }
        if stats.rejected > 0 { s += " · \(stats.rejected) recusados" }
        return s
    }

    private var batteryColor: Color {
        guard let t = telemetry else { return .primary }
        if t.flags.contains(.cutoff) { return Theme.orange }
        if t.flags.contains(.lowBattery) { return Theme.orange }
        return .primary
    }

    private func row(_ name: String, _ value: String, color: Color = .primary) -> some View {
        GridRow {
            Text(name).foregroundStyle(.secondary)
            Text(value).foregroundStyle(color)
        }
    }

    private func badge(_ text: String, _ color: Color) -> some View {
        Text(text)
            .font(.caption.bold())
            .padding(.horizontal, 8).padding(.vertical, 3)
            .background(color.opacity(0.18), in: Capsule())
            .foregroundStyle(color)
    }
}

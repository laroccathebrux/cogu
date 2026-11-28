// The black card: what the Cogu is doing (state, tilt, speed, falls, warnings), or, while not connected, what the
// app is doing to find it.

import SwiftUI

struct StatusCard: View {
    let link: CoguLink

    var body: some View {
        Group {
            if link.isConnected, let t = link.telemetry {
                connected(t)
            } else {
                searching
            }
        }
        .padding(Theme.s5)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Theme.hero, in: RoundedRectangle(cornerRadius: Theme.cardRadius, style: .continuous))
        .environment(\.colorScheme, .dark)
    }

    // MARK: connected

    private func connected(_ t: Telemetry) -> some View {
        VStack(alignment: .leading, spacing: Theme.s4) {
            HStack(alignment: .top, spacing: Theme.s4) {
                VStack(alignment: .leading, spacing: Theme.s2) {
                    SectionLabel(text: "Agora")
                    Label {
                        Text(title(t))
                            .font(.title2.bold())
                            .foregroundStyle(.white)
                            .contentTransition(.opacity)
                    } icon: {
                        Image(systemName: icon(t.state))
                            .foregroundStyle(Theme.orange)
                            .contentTransition(.symbolEffect(.replace))
                    }
                    .animation(Theme.calm, value: t.state)
                    Text(subtitle(t))
                        .font(.subheadline)
                        .foregroundStyle(.white.opacity(0.65))
                        .fixedSize(horizontal: false, vertical: true)
                    if !stale, let note = flagNote(t.flags) {
                        Text(note)
                            .font(.footnote.weight(.semibold))
                            .foregroundStyle(Theme.orange)
                    }
                    if stale {
                        Label("Sem telemetria", systemImage: "exclamationmark.triangle.fill")
                            .font(.footnote.weight(.semibold))
                            .foregroundStyle(Theme.orange)
                    }
                }
                Spacer(minLength: 0)
                VStack(spacing: Theme.s2) {
                    AttitudeIndicator(roll: t.roll, pitch: t.pitch)
                        .frame(width: 96, height: 96)
                    Text("\(Theme.number(t.roll, digits: 0, sign: true))°  \(Theme.number(t.pitch, digits: 0, sign: true))°")
                        .font(.caption.monospacedDigit().weight(.semibold))
                        .foregroundStyle(.white.opacity(0.6))
                        .accessibilityHidden(true)
                }
            }
            Divider().overlay(Color.white.opacity(0.15))
            HStack(spacing: Theme.s4) {
                Metric(title: "Andando", value: Theme.number(t.vx, digits: 2, sign: true), unit: "m/s")
                Metric(title: "Girando", value: Theme.number(t.wz, digits: 2, sign: true), unit: "rad/s")
                Metric(title: "Quedas", value: "\(t.falls)", unit: nil)
            }
        }
    }

    private func moving(_ t: Telemetry) -> Bool { abs(t.vx) > 0.02 || abs(t.wz) > 0.05 }

    private func title(_ t: Telemetry) -> String {
        if t.state == .walking { return moving(t) ? "Andando" : "Em pé" }
        return t.state.label
    }

    private func subtitle(_ t: Telemetry) -> String {
        switch t.state {
        case .walking: moving(t) ? "Seguindo o joystick" : "Parado no lugar, pronto para andar"
        case .sitting, .lying: "Toque em Em pé para levantar"
        case .gettingUp: "Caiu e está se levantando sozinho"
        case .sittingDown, .lyingDown, .standingUp: "Aguarde o movimento terminar"
        }
    }

    private var stale: Bool { (link.stats.telemetryAge(at: link.now) ?? .infinity) > 0.5 }

    private func icon(_ s: MedulaState) -> String {
        switch s {
        case .walking: "figure.walk"
        case .sittingDown, .sitting: "chair.lounge.fill"
        case .lyingDown, .lying: "bed.double.fill"
        case .standingUp: "figure.stand"
        case .gettingUp: "figure.fall"
        }
    }

    private func flagNote(_ f: TelemetryFlags) -> String? {
        if f.contains(.cutoff) { return "Bateria no fim: ele sentou e espera a recarga" }
        if f.contains(.servoFault) { return "Falha num servo" }
        if f.contains(.lowBattery) { return "Bateria baixa" }
        if f.contains(.watchdog) { return "Sem comandos: parado no lugar" }
        return nil
    }

    // MARK: not connected

    private var searching: some View {
        HStack(alignment: .center, spacing: Theme.s4) {
            Image(systemName: problem ? "antenna.radiowaves.left.and.right.slash" : "antenna.radiowaves.left.and.right")
                .font(.system(size: 34, weight: .semibold))
                .foregroundStyle(Theme.orange)
                .symbolEffect(.variableColor.iterative, isActive: !problem)
                .frame(width: 56)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: Theme.s1) {
                Text(link.phase.label)
                    .font(.headline)
                    .foregroundStyle(.white)
                Text(hint)
                    .font(.subheadline)
                    .foregroundStyle(.white.opacity(0.65))
                    .fixedSize(horizontal: false, vertical: true)
            }
        }
        .frame(minHeight: 104)
    }

    private var problem: Bool {
        link.phase == .bluetoothOff || link.phase == .unauthorized || link.phase == .unsupported
    }

    private var hint: String {
        switch link.phase {
        case .bluetoothOff: "Ligue o Bluetooth na Central de Controle."
        case .unauthorized: "Permita o Bluetooth para o Cogu nos Ajustes do iPhone."
        case .unsupported: "Rode o app num iPhone de verdade: o simulador não tem Bluetooth."
        case .reconnecting: "O Cogu fica parado no lugar enquanto a ligação volta."
        default: "Ligue a placa do Cogu e chegue perto dele."
        }
    }
}

/// One small number under the state: title, value, unit.
private struct Metric: View {
    let title: String
    let value: String
    let unit: String?

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            Text(title)
                .font(.caption)
                .foregroundStyle(.white.opacity(0.6))
            HStack(alignment: .firstTextBaseline, spacing: 3) {
                Text(value)
                    .font(.headline.monospacedDigit())
                    .foregroundStyle(.white)
                    .contentTransition(.numericText())
                if let unit {
                    Text(unit)
                        .font(.caption)
                        .foregroundStyle(.white.opacity(0.6))
                }
            }
        }
        .frame(maxWidth: .infinity, alignment: .leading)
        .accessibilityElement(children: .combine)
    }
}

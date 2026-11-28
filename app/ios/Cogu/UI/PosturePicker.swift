// Em pé / Senta / Deita. The current posture is orange; a request on its way gets an orange outline and a spinner
// until the medula's telemetry says it acted on it.

import SwiftUI

struct PosturePicker: View {
    let link: CoguLink

    var body: some View {
        VStack(alignment: .leading, spacing: Theme.s3) {
            SectionLabel(text: "Postura")
            HStack(spacing: Theme.s3) {
                tile(.stand, "Em pé", "figure.stand")
                tile(.sit, "Senta", "chair.lounge.fill")
                tile(.lie, "Deita", "bed.double.fill")
            }
        }
        .sensoryFeedback(.selection, trigger: link.control.postureId)
    }

    private var pending: Bool {
        guard link.control.synced, let t = link.telemetry else { return false }
        return t.postureId != link.control.postureId
    }

    private func tile(_ p: Posture, _ title: String, _ icon: String) -> some View {
        let mine = link.control.synced && link.control.posture == p
        return PostureTile(title: title, icon: icon, selected: mine && !pending, waiting: mine && pending) {
            link.request(p)
        }
        .disabled(!link.isSending)
    }
}

struct PostureTile: View {
    let title: String
    let icon: String
    let selected: Bool
    let waiting: Bool
    let action: () -> Void

    @Environment(\.isEnabled) private var enabled

    var body: some View {
        Button(action: action) {
            VStack(spacing: Theme.s2) {
                ZStack {
                    Image(systemName: icon)
                        .font(.title2.weight(.semibold))
                        .opacity(waiting ? 0 : 1)
                    if waiting {
                        ProgressView().tint(Theme.orange)
                    }
                }
                .frame(height: 30)
                Text(title)
                    .font(.headline)
            }
            .frame(maxWidth: .infinity, minHeight: 88)
            .foregroundStyle(selected ? Color.white : Theme.ink)
            .background(selected ? Theme.orange : Theme.surface,
                        in: RoundedRectangle(cornerRadius: Theme.tileRadius, style: .continuous))
            .overlay {
                RoundedRectangle(cornerRadius: Theme.tileRadius, style: .continuous)
                    .strokeBorder(Theme.orange, lineWidth: waiting ? 2 : 0)
            }
            .opacity(enabled ? 1 : 0.4)
            .animation(Theme.snappy, value: selected)
            .animation(Theme.snappy, value: waiting)
        }
        .buttonStyle(PressScale())
        .accessibilityLabel(title)
        .accessibilityValue(selected ? "atual" : waiting ? "pedido enviado" : "")
        .accessibilityAddTraits(selected ? .isSelected : [])
    }
}

/// Shrinks a little while pressed.
struct PressScale: ButtonStyle {
    func makeBody(configuration: Configuration) -> some View {
        configuration.label
            .scaleEffect(configuration.isPressed ? 0.96 : 1)
            .animation(Theme.snappy, value: configuration.isPressed)
    }
}

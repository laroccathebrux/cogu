// The link details, from the header pill: everything the telemetry says, plus how the radio is doing.

import SwiftUI

struct DetailsSheet: View {
    let link: CoguLink

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: Theme.s5) {
                VStack(alignment: .leading, spacing: Theme.s1) {
                    Text("Ligação")
                        .font(.title2.bold())
                    Text(link.peripheralName ?? link.phase.label)
                        .font(.subheadline)
                        .foregroundStyle(.secondary)
                }
                TelemetryPanel(telemetry: link.telemetry, stats: link.stats, rssi: link.rssi, now: link.now)
            }
            .padding(Theme.s5)
        }
        .background(Theme.canvas)
        .fontDesign(.rounded)
    }
}

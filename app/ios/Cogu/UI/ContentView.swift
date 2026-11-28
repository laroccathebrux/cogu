// The one screen of v0: who is connected, what the Cogu is doing, the postures, the joystick and a PARE that is
// always on screen. The link details (rates, loss, delay) open in a sheet from the header.

import SwiftUI

struct ContentView: View {
    let link: CoguLink
    @State private var showDetails = false

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: Theme.s6) {
                HeaderBar(link: link) { showDetails = true }
                StatusCard(link: link)
                PosturePicker(link: link)
                DriveSection(link: link)
            }
            .padding(.horizontal, Theme.s5)
            .padding(.top, Theme.s2)
            .padding(.bottom, Theme.s4)
        }
        .scrollBounceBehavior(.basedOnSize)
        .background(Theme.canvas)
        .safeAreaInset(edge: .bottom) {
            StopButton(stopped: link.control.stopped) { link.stop() }
        }
        .sheet(isPresented: $showDetails) {
            DetailsSheet(link: link)
                .presentationDetents([.medium, .large])
                .presentationDragIndicator(.visible)
        }
        .fontDesign(.rounded)
        .tint(Theme.orange)
    }
}

#Preview {
    ContentView(link: CoguLink())
}

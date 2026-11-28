// Cogu v0, "controle remoto": the phone drives the medula over BLE (ADR-005). docs/build-guide/PLANO.md, Fase 6.

import SwiftUI

@main
struct CoguApp: App {
    @State private var link = CoguLink()
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            ContentView(link: link)
        }
        .onChange(of: scenePhase) { _, phase in
            if phase == .background { link.enteredBackground() }
        }
    }
}

// Cogu: the remote control (v0, ADR-005, docs/build-guide/PLANO.md Fase 6), what the phone's LiDAR sees and the
// face that talks with the Cogu's voice (ADR-004), in three tabs.

import SwiftUI

@main
struct CoguApp: App {
    @State private var link = CoguLink()
    @State private var lidar = LidarModel()
    @State private var face = FaceConversation(voice: CoguVoice())
    @Environment(\.scenePhase) private var scenePhase

    var body: some Scene {
        WindowGroup {
            RootView(link: link, lidar: lidar, face: face)
        }
        .onChange(of: scenePhase) { _, phase in
            if phase == .background { link.enteredBackground() }
        }
    }
}

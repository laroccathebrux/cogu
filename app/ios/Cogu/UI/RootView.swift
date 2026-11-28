// The three tabs: Controle (the remote control, for driving the Cogu from a distance), LiDAR (what the phone on
// the robot sees) and Rosto (the face of the phone that rides on the robot). Launch argument `-tab lidar` or
// `-tab rosto` opens on that tab (for the Simulator and screenshots).

import SwiftUI

struct RootView: View {
    enum Tab: String, Hashable { case controle, lidar, rosto }

    let link: CoguLink
    let lidar: LidarModel
    let face: FaceConversation
    @State private var tab: Tab = RootView.launchTab

    var body: some View {
        TabView(selection: $tab) {
            ContentView(link: link)
                .tabItem { Label("Controle", systemImage: "gamecontroller.fill") }
                .tag(Tab.controle)
            LidarScreen(model: lidar)
                .tabItem { Label("LiDAR", systemImage: "dot.radiowaves.forward") }
                .tag(Tab.lidar)
            FaceScreen(conversation: face)
                .tabItem { Label("Rosto", systemImage: "face.smiling.inverse") }
                .tag(Tab.rosto)
        }
        .tint(Theme.orange)
        .fontDesign(.rounded)
    }

    private static var launchTab: Tab {
        let args = ProcessInfo.processInfo.arguments
        guard let k = args.firstIndex(of: "-tab"), k + 1 < args.count else { return .controle }
        return Tab(rawValue: args[k + 1].lowercased()) ?? .controle
    }
}

// The "LiDAR" tab: what the Cogu sees. The nearest obstacle in big type (and to which side), the depth picture
// (near orange, far black in dark mode / white in light mode) and a top-down radar of the obstacles ahead.

import SwiftUI

struct LidarScreen: View {
    let model: LidarModel
    @Environment(\.colorScheme) private var scheme
    @Environment(\.openURL) private var openURL

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: Theme.s5) {
                header
                switch model.status {
                case .unsupported:
                    Notice(symbol: "camera.metering.unknown", title: "Este aparelho não tem LiDAR",
                           text: "O LiDAR está nos iPhone Pro (do 12 Pro em diante); o do Cogu é o 15 Pro Max. "
                               + "No Simulador, abra o app com -demo para ver uma sala de mentira.")
                case .denied:
                    Notice(symbol: "camera.fill", title: "Sem permissão da câmera",
                           text: "O LiDAR funciona junto com a câmera. Libere em Ajustes › Cogu › Câmera.") {
                        if let url = URL(string: UIApplication.openSettingsURLString) { openURL(url) }
                    }
                case .failed(let message):
                    Notice(symbol: "exclamationmark.triangle.fill", title: "O LiDAR parou", text: message)
                default:
                    NearestCard(snapshot: model.snapshot, waiting: model.snapshot == nil)
                    depthCard
                    radarCard
                }
            }
            .padding(.horizontal, Theme.s5)
            .padding(.top, Theme.s2)
            .padding(.bottom, Theme.s4)
        }
        .scrollBounceBehavior(.basedOnSize)
        .background(Theme.canvas)
        .onAppear {
            model.setDark(scheme == .dark)
            model.start()
        }
        .onDisappear { model.stop() }
        .onChange(of: scheme) { _, s in model.setDark(s == .dark) }
        .fontDesign(.rounded)
        .tint(Theme.orange)
    }

    private var header: some View {
        HStack(alignment: .center, spacing: Theme.s2) {
            (Text("lidar") + Text(".").foregroundStyle(Theme.orange))
                .font(.title.weight(.black))
                .tracking(-0.5)
                .foregroundStyle(Theme.ink)
                .accessibilityLabel("LiDAR")
            Spacer(minLength: Theme.s2)
            HStack(spacing: Theme.s2) {
                Circle()
                    .fill(live ? Theme.orange : Theme.line)
                    .frame(width: 10, height: 10)
                Text(statusText)
                    .font(.subheadline.weight(.semibold).monospacedDigit())
                    .foregroundStyle(Theme.ink)
                    .lineLimit(1)
            }
            .padding(.horizontal, Theme.s3)
            .frame(minHeight: Theme.minTap)
            .background(Theme.surface, in: Capsule())
            .accessibilityElement(children: .combine)
        }
    }

    private var live: Bool { (model.status == .running || model.status == .demo) && model.snapshot != nil }

    private var statusText: String {
        let hz = model.rate > 0 ? " · \(Int(model.rate.rounded())) Hz" : ""
        switch model.status {
        case .running: return "Ao vivo" + hz
        case .demo: return "Demonstração" + hz
        case .starting: return "Ligando…"
        case .interrupted: return "Pausado"
        case .off: return "Desligado"
        case .unsupported: return "Sem LiDAR"
        case .denied: return "Sem câmera"
        case .failed: return "Erro"
        }
    }

    private var depthCard: some View {
        VStack(alignment: .leading, spacing: Theme.s3) {
            SectionLabel(text: "Profundidade")
            HStack(alignment: .top, spacing: Theme.s4) {
                Spacer(minLength: 0)
                ZStack {
                    RoundedRectangle(cornerRadius: Theme.tileRadius, style: .continuous)
                        .fill(Theme.surface)
                    if let img = model.image {
                        Image(decorative: img, scale: 1)
                            .resizable()
                            .interpolation(.medium)
                            .clipShape(RoundedRectangle(cornerRadius: Theme.tileRadius, style: .continuous))
                    } else {
                        ProgressView()
                    }
                }
                .aspectRatio(3 / 4, contentMode: .fit)
                .frame(height: 236)
                .overlay(
                    RoundedRectangle(cornerRadius: Theme.tileRadius, style: .continuous)
                        .strokeBorder(Theme.line, lineWidth: 1)
                )
                .accessibilityLabel("Imagem de profundidade: laranja é perto, \(scheme == .dark ? "preto" : "branco") é longe")
                DepthLegend(dark: scheme == .dark, maxRange: model.snapshot?.maxRange ?? 5)
                    .frame(height: 236)
                Spacer(minLength: 0)
            }
        }
    }

    private var radarCard: some View {
        VStack(alignment: .leading, spacing: Theme.s3) {
            SectionLabel(text: "Radar, visto de cima")
            RadarView(snapshot: model.snapshot)
                .frame(height: 184)
                .padding(Theme.s3)
                .background(Theme.surface, in: RoundedRectangle(cornerRadius: Theme.cardRadius, style: .continuous))
        }
    }
}

/// The black card: the nearest obstacle, big.
private struct NearestCard: View {
    let snapshot: LidarSnapshot?
    let waiting: Bool

    var body: some View {
        let near = snapshot?.nearest
        let close = (near ?? 9) < 0.5
        VStack(alignment: .leading, spacing: Theme.s1) {
            Text("OBSTÁCULO MAIS PERTO")
                .font(.caption.weight(.semibold))
                .tracking(1.4)
                .foregroundStyle(.white.opacity(0.6))
            HStack(alignment: .center, spacing: Theme.s3) {
                HStack(alignment: .firstTextBaseline, spacing: Theme.s1) {
                    Text(near.map { Theme.number($0, digits: $0 < 1 ? 2 : 1) } ?? "—")
                        .font(.system(size: 64, weight: .black, design: .rounded).monospacedDigit())
                        .foregroundStyle(close ? Theme.orange : .white)
                        .contentTransition(.numericText())
                        .minimumScaleFactor(0.6)
                        .lineLimit(1)
                    if near != nil {
                        Text("m")
                            .font(.title2.weight(.bold))
                            .foregroundStyle(.white.opacity(0.7))
                    }
                }
                Spacer(minLength: 0)
                VStack(alignment: .trailing, spacing: Theme.s1) {
                    if let a = snapshot?.nearestAngle, near != nil {
                        Image(systemName: "arrow.up")
                            .font(.title.weight(.bold))
                            .rotationEffect(.radians(a))
                            .foregroundStyle(Theme.orange)
                            .accessibilityHidden(true)
                    }
                    Text(detail)
                        .font(.subheadline.weight(.semibold))
                        .foregroundStyle(close ? Theme.orange : .white.opacity(0.85))
                        .multilineTextAlignment(.trailing)
                }
            }
        }
        .padding(.horizontal, Theme.s5)
        .padding(.vertical, Theme.s4)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Theme.hero, in: RoundedRectangle(cornerRadius: Theme.cardRadius, style: .continuous))
        .accessibilityElement(children: .ignore)
        .accessibilityLabel(accessibility)
        .animation(Theme.calm, value: near.map { ($0 * 10).rounded() })
    }

    private var side: String {
        guard let a = snapshot?.nearestAngle else { return "" }
        let deg = a * 180 / .pi
        if deg < -12 { return "à esquerda" }
        if deg > 12 { return "à direita" }
        return "à frente"
    }

    private var detail: String {
        if waiting { return "Esperando o\nprimeiro quadro" }
        guard let n = snapshot?.nearest else { return "Nada no caminho\naté \(Int(snapshot?.maxRange ?? 5)) m" }
        return n < 0.5 ? "Perto!\n\(side)" : side.capitalizedFirst
    }

    private var accessibility: String {
        guard let n = snapshot?.nearest else { return "Nenhum obstáculo à vista" }
        return "Obstáculo mais perto a \(Theme.number(n, digits: 1)) metros, \(side)"
    }
}

private extension String {
    var capitalizedFirst: String { prefix(1).uppercased() + dropFirst() }
}

/// Near → far, beside the picture.
private struct DepthLegend: View {
    let dark: Bool
    let maxRange: Double

    var body: some View {
        VStack(spacing: Theme.s2) {
            Text("perto")
                .font(.caption2.weight(.semibold))
                .foregroundStyle(.secondary)
            Capsule()
                .fill(LinearGradient(stops: stops, startPoint: .top, endPoint: .bottom))
                .overlay(Capsule().strokeBorder(Theme.line, lineWidth: 1))
                .frame(width: 14)
            Text("\(Int(maxRange)) m")
                .font(.caption2.weight(.semibold).monospacedDigit())
                .foregroundStyle(.secondary)
        }
        .accessibilityHidden(true)
    }

    private var stops: [Gradient.Stop] {
        let p = dark ? DepthPalette.dark : DepthPalette.light
        return (0...8).map { i in
            let t = (Double(i) / 8).squareRoot()
            func mix(_ a: UInt8, _ b: UInt8) -> Double { (Double(a) + (Double(b) - Double(a)) * t) / 255 }
            return .init(color: Color(red: mix(p.near.x, p.far.x), green: mix(p.near.y, p.far.y),
                                      blue: mix(p.near.z, p.far.z)), location: Double(i) / 8)
        }
    }
}

/// Top-down: the Cogu at the bottom, rings every metre, the space it has seen in a light fan, the obstacles as
/// orange arcs at their distance, the nearest with a dot.
struct RadarView: View {
    let snapshot: LidarSnapshot?

    var body: some View {
        Canvas { gc, size in
            let fov = snapshot?.fieldOfView ?? 80 * .pi / 180
            let maxR = snapshot?.maxRange ?? 5
            let origin = CGPoint(x: size.width / 2, y: size.height - 14)
            // fit the fan: height for maxR, half-width for maxR·sin(fov/2)
            let scale = min((size.height - 28) / maxR, (size.width / 2 - 8) / (maxR * sin(fov / 2)))
            func point(_ r: Double, _ a: Double) -> CGPoint {
                CGPoint(x: origin.x + sin(a) * r * scale, y: origin.y - cos(a) * r * scale)
            }
            func wedge(_ r0: Double, _ r1: Double, _ a0: Double, _ a1: Double) -> Path {
                var p = Path()
                let sa = Angle.radians(a0 - .pi / 2), ea = Angle.radians(a1 - .pi / 2)
                p.addArc(center: origin, radius: r1 * scale, startAngle: sa, endAngle: ea, clockwise: false)
                p.addArc(center: origin, radius: r0 * scale, startAngle: ea, endAngle: sa, clockwise: true)
                p.closeSubpath()
                return p
            }
            let ink = GraphicsContext.Shading.color(Theme.ink)
            let orange = GraphicsContext.Shading.color(Theme.orange)

            // the field of view
            gc.fill(wedge(0, maxR, -fov / 2, fov / 2), with: .color(Theme.ink.opacity(0.04)))
            // what we know is free: from the robot to the obstacle (or to the end)
            if let s = snapshot {
                let n = s.sectors.count, step = s.fieldOfView / Double(n)
                for k in 0..<n where s.seen[k] {
                    let a0 = -s.fieldOfView / 2 + Double(k) * step
                    gc.fill(wedge(0, s.sectors[k] ?? maxR, a0, a0 + step), with: .color(Theme.orange.opacity(0.10)))
                }
            }
            // rings and the edges of the view
            for r in 1...Int(maxR) {
                var ring = Path()
                ring.addArc(center: origin, radius: Double(r) * scale, startAngle: .radians(-fov / 2 - .pi / 2),
                            endAngle: .radians(fov / 2 - .pi / 2), clockwise: false)
                gc.stroke(ring, with: .color(Theme.line), style: StrokeStyle(lineWidth: 1, dash: [3, 4]))
                let label = Text("\(r) m").font(.caption2.weight(.semibold).monospacedDigit())
                    .foregroundStyle(.secondary)
                gc.draw(label, at: point(Double(r), fov / 2 + 0.08), anchor: .center)
            }
            for a in [-fov / 2, fov / 2] {
                var edge = Path()
                edge.move(to: origin)
                edge.addLine(to: point(maxR, a))
                gc.stroke(edge, with: .color(Theme.line), lineWidth: 1)
            }
            // obstacles
            if let s = snapshot {
                let n = s.sectors.count, step = s.fieldOfView / Double(n)
                for k in 0..<n {
                    guard let r = s.sectors[k] else { continue }
                    let a0 = -s.fieldOfView / 2 + Double(k) * step
                    let depth = 7 / scale                         // 7 pt thick, whatever the zoom
                    gc.fill(wedge(r, r + depth, a0 + step * 0.04, a0 + step * 0.96), with: orange)
                }
                if let r = s.nearest, let a = s.nearestAngle {
                    let p = point(r, a)
                    gc.fill(Path(ellipseIn: CGRect(x: p.x - 7, y: p.y - 7, width: 14, height: 14)), with: ink)
                    gc.fill(Path(ellipseIn: CGRect(x: p.x - 3.5, y: p.y - 3.5, width: 7, height: 7)), with: orange)
                }
            }
            // the Cogu
            var me = Path()
            me.move(to: CGPoint(x: origin.x, y: origin.y - 12))
            me.addLine(to: CGPoint(x: origin.x + 9, y: origin.y + 6))
            me.addLine(to: CGPoint(x: origin.x - 9, y: origin.y + 6))
            me.closeSubpath()
            gc.fill(me, with: ink)
        }
        .accessibilityElement()
        .accessibilityLabel("Radar")
        .accessibilityValue(radarSummary)
    }

    private var radarSummary: String {
        guard let s = snapshot else { return "sem dados" }
        let third = s.sectors.count / 3
        func near(_ r: Range<Int>) -> String {
            let d = s.sectors[r].compactMap { $0 }.min()
            return d.map { "\(Theme.number($0, digits: 1)) metros" } ?? "livre"
        }
        return "esquerda \(near(0..<third)), frente \(near(third..<(s.sectors.count - third))), "
            + "direita \(near((s.sectors.count - third)..<s.sectors.count))"
    }
}

/// A card for the cases with no picture (no LiDAR, no permission, an error).
private struct Notice: View {
    let symbol: String
    let title: String
    let text: String
    var action: (() -> Void)?

    var body: some View {
        VStack(alignment: .leading, spacing: Theme.s3) {
            Image(systemName: symbol)
                .font(.largeTitle)
                .foregroundStyle(Theme.orange)
            Text(title)
                .font(.title2.weight(.bold))
                .foregroundStyle(Theme.ink)
            Text(text)
                .font(.body)
                .foregroundStyle(.secondary)
            if let action {
                Button("Abrir os Ajustes", action: action)
                    .buttonStyle(.borderedProminent)
                    .frame(minHeight: Theme.minTap)
            }
        }
        .padding(Theme.s5)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Theme.surface, in: RoundedRectangle(cornerRadius: Theme.cardRadius, style: .continuous))
    }
}

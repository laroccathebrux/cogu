// The "Rosto" tab: the full-screen face of the phone that rides on the robot. The eyes follow a finger, a tap makes
// him say something, the caption shows what he says. In demo mode (DEBUG, `-demo`) he goes around the states by
// himself (à toa › ouvindo › pensando › falando) with the recorded phrases, so the lip-sync can be seen in the
// Simulator; he goes quiet after 3 minutes without a touch.
//
// The conversation itself (microphone › Scribe or on-device recognition › agent › voice) is not wired yet: it
// plugs in by setting `FaceConversation.phase` (listening, thinking) and calling `voice.say(answer)`.

import Observation
import SwiftUI

@MainActor
@Observable
final class FaceConversation {
    /// listening / thinking / idle; "speaking" is whenever the voice plays.
    var phase: FaceState = .idle
    private(set) var demoRunning = false

    @ObservationIgnored let voice: CoguVoice
    @ObservationIgnored private var demoTask: Task<Void, Never>?
    @ObservationIgnored private var lastTouch = Date()
    @ObservationIgnored private var tapIndex = 0

    /// Short things to say on a tap (all recorded in his voice).
    nonisolated static let tapPhrases = ["Tá bom!", "Opa, cadê você?", "Tô indo!", "Levantei!", "Vou atrás de você.",
                             "Vou até a bola.", "Fico aqui."]
    nonisolated static let demoPhrases = ["Tá bom!", "Opa, cadê você?", "Vou até a bola.", "Não entendi.", "Tô indo!",
                              "Vou sentar um pouco.", "Levantei!", "Não estou vendo nada que eu conheça.",
                              "Vou atrás de você."]
    nonisolated static let demoQuietAfter: TimeInterval = 180

    init(voice: CoguVoice) { self.voice = voice }

    var isDemo: Bool {
#if DEBUG
        ProcessInfo.processInfo.arguments.contains("-demo")
#else
        false
#endif
    }

    func appeared() {
        lastTouch = Date()
        if isDemo { startDemo() }
    }

    func disappeared() {
        demoTask?.cancel()
        demoTask = nil
        demoRunning = false
        phase = .idle
        voice.stop()
    }

    func touched() { lastTouch = Date() }

    func tapped() {
        lastTouch = Date()
        if isDemo, !demoRunning {
            startDemo()
            return
        }
        guard !voice.isSpeaking, !demoRunning else { return }
        let text = Self.tapPhrases[tapIndex % Self.tapPhrases.count]
        tapIndex += 1
        Task { await voice.say(text) }
    }

    private func startDemo() {
        guard demoTask == nil else { return }
        demoRunning = true
        demoTask = Task { [weak self] in
            var k = 0
            while let self, !Task.isCancelled, Date().timeIntervalSince(self.lastTouch) < Self.demoQuietAfter {
                self.phase = .idle
                try? await Task.sleep(for: .seconds(k == 0 ? 1.2 : 2.6))
                guard !Task.isCancelled else { break }
                self.phase = .listening
                try? await Task.sleep(for: .seconds(2.0))
                guard !Task.isCancelled else { break }
                self.phase = .thinking
                try? await Task.sleep(for: .seconds(1.3))
                guard !Task.isCancelled else { break }
                self.phase = .idle
                await self.voice.say(Self.demoPhrases[k % Self.demoPhrases.count])
                k += 1
            }
            self?.phase = .idle
            self?.demoRunning = false
            self?.demoTask = nil
        }
    }
}

struct FaceScreen: View {
    let conversation: FaceConversation
    var voice: CoguVoice { conversation.voice }

    @State private var lookAt: SIMD2<Double>?
    @State private var touchStart: Date?
    @State private var showSettings = false
    @State private var visible = false

    var body: some View {
        GeometryReader { geo in
            FaceView(voice: voice, phase: conversation.phase, lookAt: lookAt, active: visible)
                .contentShape(Rectangle())
                .gesture(touch(in: geo.size))
                .accessibilityElement()
                .accessibilityLabel("Rosto do Cogu")
                .accessibilityValue(accessibilityState)
                .accessibilityAddTraits(.isButton)
                .accessibilityHint("Toque para ele falar")
                .accessibilityAction { conversation.tapped() }
        }
        .ignoresSafeArea()
        .overlay(alignment: .topTrailing) {
            Button { showSettings = true } label: {
                Image(systemName: "waveform")
                    .font(.body.weight(.semibold))
                    .foregroundStyle(Theme.ink)
                    .frame(width: Theme.minTap, height: Theme.minTap)
                    .background(Theme.surface, in: Circle())
            }
            .accessibilityLabel("Voz do Cogu")
            .accessibilityHint("Chave da ElevenLabs e teste da voz")
            .padding(.trailing, Theme.s4)
            .padding(.top, Theme.s2)
        }
        .overlay(alignment: .bottom) {
            Caption(state: voice.isSpeaking ? .speaking : conversation.phase, text: voice.isSpeaking ? voice.text : nil,
                    source: voice.source, demo: conversation.isDemo && conversation.demoRunning)
                .padding(.horizontal, Theme.s5)
                .padding(.bottom, Theme.s4)
                .allowsHitTesting(false)
        }
        .background(Theme.canvas)
        .onAppear {
            visible = true
            conversation.appeared()
        }
        .onDisappear {
            visible = false
            conversation.disappeared()
        }
        .sheet(isPresented: $showSettings) {
            VoiceSettingsSheet(voice: voice)
                .presentationDetents([.medium, .large])
                .presentationDragIndicator(.visible)
        }
        .fontDesign(.rounded)
        .tint(Theme.orange)
    }

    private var accessibilityState: String {
        if voice.isSpeaking, let t = voice.text { return "falando: \(t)" }
        return conversation.phase.label
    }

    /// A finger on the screen: the eyes follow it; a short touch is a tap.
    private func touch(in size: CGSize) -> some Gesture {
        DragGesture(minimumDistance: 0)
            .onChanged { v in
                if touchStart == nil { touchStart = Date() }
                conversation.touched()
                let (c, unit) = FaceRenderer.layout(size)
                let p = v.location
                lookAt = SIMD2(Double((p.x - c.x) / (unit * 0.6)), Double((p.y - c.y) / (unit * 0.6)))
            }
            .onEnded { v in
                let short = touchStart.map { Date().timeIntervalSince($0) < 0.35 } ?? false
                let still = abs(v.translation.width) < 12 && abs(v.translation.height) < 12
                touchStart = nil
                lookAt = nil
                if short && still { conversation.tapped() }
            }
    }
}

/// Under the face: the state with a dot, and what he is saying.
private struct Caption: View {
    let state: FaceState
    let text: String?
    let source: CoguVoice.Source?
    let demo: Bool

    var body: some View {
        VStack(spacing: Theme.s2) {
            HStack(spacing: Theme.s2) {
                Circle()
                    .fill(state == .idle ? Theme.line : Theme.orange)
                    .frame(width: 8, height: 8)
                Text(chip)
                    .font(.footnote.weight(.semibold))
                    .foregroundStyle(Theme.ink)
                if demo {
                    Text("demonstração")
                        .font(.caption2.weight(.semibold))
                        .foregroundStyle(.secondary)
                }
            }
            .padding(.horizontal, Theme.s3)
            .frame(minHeight: 32)
            .background(Theme.surface, in: Capsule())
            .accessibilityHidden(true)

            Text(text ?? (state == .idle ? "Toque no rosto para ele falar" : " "))
                .font(text == nil ? .subheadline : .title3.weight(.semibold))
                .foregroundStyle(text == nil ? AnyShapeStyle(.secondary) : AnyShapeStyle(Theme.ink))
                .multilineTextAlignment(.center)
                .lineLimit(2)
                .minimumScaleFactor(0.8)
                .frame(minHeight: 52, alignment: .top)
                .accessibilityHidden(true)
        }
    }

    private var chip: String {
        switch state {
        case .speaking:
            switch source {
            case .cloud: "falando · ElevenLabs"
            case .offline: "falando · sem nuvem"
            default: "falando · voz gravada"
            }
        case .listening: "ouvindo…"
        case .thinking: "pensando…"
        case .idle: "à toa"
        }
    }
}

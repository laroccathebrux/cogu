// The Cogu's mouth and speaker. `say(text)` plays, in order:
//   1. a phrase recorded in his voice (Phrasebook), offline and without a key;
//   2. otherwise ElevenLabs live, if the user put a key in the Keychain (with the letters' timestamps);
//   3. otherwise (no key, no internet, an error) the recorded "Agora não consigo pensar…" (ADR-004: the voice is
//      always his; he speaks less offline instead of switching to a synthetic voice).
// The audio is decoded once (off the main actor) and played by an AVAudioEngine; the face reads `mouth(at:)` every
// frame: the viseme of the letter at the playhead, opened by the loudness of the audio at the playhead.

import AVFoundation
import Foundation
import Observation
import os
import QuartzCore

@MainActor
@Observable
final class CoguVoice {
    enum Source: Equatable { case recorded, cloud, offline }

    /// Playing audio now.
    private(set) var isSpeaking = false
    /// What he is saying (the caption under the face).
    private(set) var text: String?
    private(set) var mood: Mood = .neutral
    private(set) var source: Source?
    /// The last problem with the cloud voice, for the settings sheet (never contains the key).
    private(set) var lastError: String?
    private(set) var hasKey = KeyStore.hasKey
    var voiceId: String {
        didSet { UserDefaults.standard.set(voiceId, forKey: Self.voiceKey) }
    }

    @ObservationIgnored let phrasebook = Phrasebook()
    @ObservationIgnored private let engine = AVAudioEngine()
    @ObservationIgnored private let player = AVAudioPlayerNode()
    @ObservationIgnored private var format: AVAudioFormat?
    @ObservationIgnored private var clip: PreparedClip?
    @ObservationIgnored private var startedAt: Double = 0
    @ObservationIgnored private var tail: Task<Void, Never>?
    @ObservationIgnored private var cache: [String: PreparedClip] = [:]
    @ObservationIgnored private var generation = 0
#if DEBUG
    /// How far the mouth opened in the phrase being said (logged at its end: `log stream --predicate
    /// 'subsystem == "io.github.laroccathebrux.cogu"'`), to check the lip-sync on every phrase.
    @ObservationIgnored private var peakOpen = 0.0
    private static let log = Logger(subsystem: "io.github.laroccathebrux.cogu", category: "voice")
#endif

    private static let voiceKey = "cogu.voiceId"

    init() {
        voiceId = UserDefaults.standard.string(forKey: Self.voiceKey) ?? Phrasebook().voiceId
        engine.attach(player)
    }

    // MARK: the key (settings sheet)

    func saveKey(_ key: String) {
        hasKey = KeyStore.save(key)
        lastError = nil
    }

    func deleteKey() {
        KeyStore.delete()
        hasKey = false
    }

    // MARK: speaking

    /// Queue a phrase; returns when it has been said (or skipped by `stop()`).
    func say(_ text: String) async {
        let previous = tail
        let gen = generation
        let task = Task { @MainActor in
            await previous?.value
            guard gen == self.generation else { return }
            await self.speak(text, generation: gen)
        }
        tail = task
        await task.value
    }

    /// Stop talking now and drop what was queued.
    func stop() {
        generation += 1
        player.stop()                 // (calls the pending completion: the waiting `speak` returns)
        finish()
    }

    /// The mouth at this instant (call every frame) and the loudness, for the head's bob.
    func mouth(at now: Double = CACurrentMediaTime()) -> (shape: MouthShape, energy: Double) {
        guard isSpeaking, let clip else { return (.rest, 0) }
        let t = playhead(now: now)
        let e = clip.envelope.value(at: t)
        let shape = clip.timeline.mouth(at: t, energy: e)
#if DEBUG
        peakOpen = max(peakOpen, shape.open)
#endif
        return (shape, e)
    }

    /// Seconds into the clip being played. The player's timeline starts at 0 on each `play()` after a `stop()`
    /// (see `play`), so its sample time is the position in this clip; between render cycles it moves on with the
    /// clock. If that ever disagrees with the wall clock by more than the clip (a timeline not reset), the wall
    /// clock wins.
    private func playhead(now: Double) -> Double {
        let wall = now - startedAt
        if let render = player.lastRenderTime, render.isSampleTimeValid,
           let pt = player.playerTime(forNodeTime: render) {
            var t = Double(pt.sampleTime) / pt.sampleRate
            if render.isHostTimeValid {
                t += min(0.05, max(0, now - AVAudioTime.seconds(forHostTime: render.hostTime)))
            }
            if abs(t - wall) < 0.5 { return t }
        }
        return wall
    }

    private func speak(_ text: String, generation gen: Int) async {
        guard let prepared = await prepare(text), gen == generation else { return }
        await play(prepared, generation: gen)
    }

    /// The clip for a text, by the order in the header.
    private func prepare(_ text: String) async -> (PreparedClip, Source)? {
        if let entry = phrasebook.entry(for: text), let url = phrasebook.url(for: entry) {
            if let c = cache[entry.file] { return (c, .recorded) }
            if let c = await Self.decode(text: entry.text, url: url, alignment: nil) {
                cache[entry.file] = c
                return (c, .recorded)
            }
        }
        if hasKey, let key = KeyStore.read() {
            do {
                let tts = ElevenLabsTTS(voiceId: voiceId)
                let (audio, alignment) = try await tts.speech(text, key: key)
                let url = FileManager.default.temporaryDirectory.appending(path: "cogu-\(UUID().uuidString).mp3")
                try audio.write(to: url)
                defer { try? FileManager.default.removeItem(at: url) }
                if let c = await Self.decode(text: text, url: url, alignment: alignment) {
                    lastError = nil
                    return (c, .cloud)
                }
            } catch {
                lastError = (error as? LocalizedError)?.errorDescription ?? "Sem ligação com a ElevenLabs."
            }
        }
        if Phrasebook.normalised(text) != Phrasebook.normalised(Phrasebook.offline),
           let r = await prepare(Phrasebook.offline) {
            return (r.0, .offline)
        }
        return nil
    }

    private nonisolated static func decode(text: String, url: URL, alignment: Alignment?) async -> PreparedClip? {
        await Task.detached(priority: .userInitiated) {
            try? PreparedClip.make(text: text, url: url, alignment: alignment)
        }.value
    }

    private func play(_ item: (PreparedClip, Source), generation gen: Int) async {
        let (c, source) = item
        guard let fmt = AVAudioFormat(standardFormatWithSampleRate: c.sampleRate, channels: 1),
              let buffer = AVAudioPCMBuffer(pcmFormat: fmt, frameCapacity: AVAudioFrameCount(c.samples.count))
        else { return }
        buffer.frameLength = AVAudioFrameCount(c.samples.count)
        c.samples.withUnsafeBufferPointer { src in
            buffer.floatChannelData![0].update(from: src.baseAddress!, count: c.samples.count)
        }
        do {
            try startEngine(format: fmt)
        } catch {
            lastError = "Não deu para abrir o alto-falante."
            return
        }
        clip = c
        text = c.text
        mood = Mood.of(c.text)
        self.source = source
        isSpeaking = true
#if DEBUG
        peakOpen = 0
#endif
        let once = Once()
        // A fresh timeline for every phrase: the player's sample time keeps counting after a buffer ends until
        // stop(), so without this the second phrase would be read from past its end (and the mouth stay shut).
        player.stop()
        await withCheckedContinuation { (cont: CheckedContinuation<Void, Never>) in
            player.scheduleBuffer(buffer, at: nil, options: [], completionCallbackType: .dataPlayedBack) { @Sendable _ in
                if once.claim() { cont.resume() }
            }
            player.play()
            startedAt = CACurrentMediaTime()
            // a safety net, should the callback never come (the engine stopped under us)
            let seconds = c.duration + 1.5
            Task { @MainActor in
                try? await Task.sleep(for: .seconds(seconds))
                if once.claim() { cont.resume() }
            }
        }
#if DEBUG
        Self.log.info("said \(c.text, privacy: .public): peak mouth \(self.peakOpen, format: .fixed(precision: 2))")
#endif
        if gen == generation { finish() }
    }

    private func finish() {
        player.stop()
        isSpeaking = false
        clip = nil
    }

    private func startEngine(format fmt: AVAudioFormat) throws {
        let session = AVAudioSession.sharedInstance()
        if session.category != .playback {
            try? session.setCategory(.playback, mode: .spokenAudio)
        }
        try? session.setActive(true)
        if format?.sampleRate != fmt.sampleRate || format?.channelCount != fmt.channelCount {
            player.stop()
            engine.disconnectNodeOutput(player)
            engine.connect(player, to: engine.mainMixerNode, format: fmt)
            format = fmt
        }
        if !engine.isRunning {
            engine.prepare()
            try engine.start()
        }
    }
}

/// Resumes a continuation once, whichever of two callbacks comes first.
private final class Once: Sendable {
    private let done = OSAllocatedUnfairLock(initialState: false)
    func claim() -> Bool {
        done.withLock { d in
            defer { d = true }
            return !d
        }
    }
}

// The face's pure parts: letters → mouth shapes, the alignment and its timeline, the loudness envelope, the
// ElevenLabs with-timestamps answer, the recorded phrases, the mood guess and the animator.

import Foundation
import Testing
@testable import Cogu

@Suite("Voice: visemes, envelope, alignment")
struct VoiceTests {
    @Test func portugueseLettersMapToMouthShapes() {
        #expect(Viseme.of("ã") == .a && Viseme.of("Á") == .a)
        #expect(Viseme.of("ê") == .e && Viseme.of("í") == .i && Viseme.of("õ") == .o && Viseme.of("ú") == .u)
        #expect(Viseme.of("b") == .mbp && Viseme.of("M") == .mbp && Viseme.of("v") == .fv)
        #expect(Viseme.of("ç") == .consonant && Viseme.of("t") == .consonant)
        #expect(Viseme.of(" ") == .rest && Viseme.of("!") == .rest && Viseme.of(",") == .rest)
    }

    @Test func silentLettersHoldTheShape() {
        // "lh": the h holds the l; "que": the u is not said
        #expect(Viseme.sequence(Array("olho")) == [.o, .consonant, .consonant, .o])
        #expect(Viseme.sequence(Array("que")) == [.consonant, .consonant, .e])
        #expect(Viseme.sequence(Array("qua")) == [.consonant, .u, .a])
        #expect(Viseme.sequence(Array("hoje")).first == .rest)
    }

    @Test func mouthClosesInSilenceAndOnMBP() {
        #expect(MouthShape.speaking(.a, energy: 0).open == 0)
        #expect(MouthShape.speaking(.a, energy: 1).open > 0.9)
        #expect(MouthShape.speaking(.mbp, energy: 1).open == 0)
        #expect(MouthShape.speaking(.o, energy: 0.8).width < 0.8)            // rounded
        #expect(MouthShape.speaking(.i, energy: 0.8).width > 1.2)            // spread
        // louder opens more, for the same letter
        #expect(MouthShape.speaking(.e, energy: 0.9).open > MouthShape.speaking(.e, energy: 0.3).open)
    }

    /// 0.5 s of a 220 Hz tone, then 0.5 s of silence, at 16 kHz.
    private func toneThenSilence(amplitude: Float = 0.3) -> [Float] {
        let sr = 16_000
        return (0..<sr).map { k in k < sr / 2 ? amplitude * sin(2 * .pi * 220 * Float(k) / Float(sr)) : 0 }
    }

    @Test func envelopeFollowsTheLoudness() {
        let env = MouthEnvelope(samples: toneThenSilence(), sampleRate: 16_000)
        #expect(abs(env.duration - 1) < 1e-9)
        #expect(abs(env.values.count - 100) <= 1)                            // 10 ms frames
        #expect(env.value(at: 0.25) > 0.8)
        #expect(env.value(at: 0.9) < 0.05)
        #expect(env.value(at: -1) == 0 && env.value(at: 2) == 0)
        #expect(env.values.allSatisfy { $0 >= 0 && $0 <= 1 })
        // the release is slower than the attack: still partly open 30 ms after the tone stops
        #expect(env.value(at: 0.53) > env.value(at: 0.7))
        let (a, b) = env.voicedRange()!
        #expect(a < 0.03 && abs(b - 0.53) < 0.06)
    }

    @Test func envelopeIsNormalisedToTheClip() {
        // a quiet recording opens the mouth as much as a loud one
        let loud = MouthEnvelope(samples: toneThenSilence(amplitude: 0.5), sampleRate: 16_000)
        let quiet = MouthEnvelope(samples: toneThenSilence(amplitude: 0.05), sampleRate: 16_000)
        #expect(abs(loud.value(at: 0.25) - quiet.value(at: 0.25)) < 0.05)
        #expect(MouthEnvelope(samples: [Float](repeating: 0, count: 8000), sampleRate: 16_000).voicedRange() == nil)
    }

    @Test func estimatedAlignmentSpreadsTheLettersOverTheSound() {
        let env = MouthEnvelope(samples: toneThenSilence(), sampleRate: 16_000)
        let a = Alignment.estimate(text: "Tá bom!", envelope: env)
        #expect(a.isValid && a.characters.count == 7)
        #expect(a.starts.first! < 0.03)
        #expect(abs(a.ends[5] - 0.53) < 0.06)                               // "m" ends with the sound
        #expect(a.ends.last! - a.starts.last! == 0)                          // "!" takes no time
        #expect(zip(a.starts.dropFirst(), a.ends).allSatisfy { abs($0 - $1) < 1e-9 })   // back to back
        // vowels last longer than consonants
        #expect(a.ends[1] - a.starts[1] > a.ends[0] - a.starts[0])
    }

    @Test func timelineGivesTheLetterAtTheTimeAndBlends() {
        let al = Alignment(characters: Array("mamã"), starts: [0, 0.1, 0.2, 0.3], ends: [0.1, 0.2, 0.3, 0.45])
        let tl = VisemeTimeline(al)
        #expect(tl.segments.count == 4)
        #expect(tl.viseme(at: 0.05) == .mbp && tl.viseme(at: 0.15) == .a && tl.viseme(at: 0.4) == .a)
        #expect(tl.viseme(at: 0.5) == .rest && tl.viseme(at: -0.1) == .rest)
        #expect(tl.mouth(at: 0.05, energy: 1).open == 0)                    // lips pressed
        #expect(tl.mouth(at: 0.13, energy: 1).open > 0.8)                    // open "a"
        // near the end of the "a" (before the second "m") it starts closing
        #expect(tl.mouth(at: 0.195, energy: 1).open < tl.mouth(at: 0.13, energy: 1).open)
        // the same letter twice in a row is one segment
        #expect(VisemeTimeline(Alignment(characters: Array("ss"), starts: [0, 0.1], ends: [0.1, 0.2])).segments.count == 1)
    }

    @Test func elevenLabsTimestampsAreDecoded() throws {
        let json = """
        {"audio_base64": "\(Data("ID3fake".utf8).base64EncodedString())",
         "alignment": {"characters": ["O", "i", "!"],
                       "character_start_times_seconds": [0.0, 0.12, 0.2],
                       "character_end_times_seconds": [0.12, 0.2, 0.25]},
         "normalized_alignment": null}
        """
        let (audio, alignment) = try ElevenLabsTTS.decode(Data(json.utf8))
        #expect(String(decoding: audio, as: UTF8.self) == "ID3fake")
        #expect(alignment == Alignment(characters: ["O", "i", "!"], starts: [0, 0.12, 0.2], ends: [0.12, 0.2, 0.25]))
        // no alignment, or a broken one: nil (the face then estimates it)
        let bare = try ElevenLabsTTS.decode(Data(#"{"audio_base64": "AAAA"}"#.utf8))
        #expect(bare.alignment == nil)
        let broken = try ElevenLabsTTS.decode(Data("""
        {"audio_base64": "AAAA", "alignment": {"characters": ["a"], "character_start_times_seconds": [],
         "character_end_times_seconds": [0.1]}}
        """.utf8))
        #expect(broken.alignment == nil)
    }

    @Test func recordedPhrasesShipWithTheApp() throws {
        let book = Phrasebook()
        #expect(book.entries.count >= 30)
        #expect(book.entry(for: Phrasebook.offline) != nil)                  // the offline fallback is there
        #expect(book.entry(for: "  tá bom! ") != nil)                         // trimmed, any case
        #expect(book.entry(for: "Uma frase que ninguém gravou") == nil)
        for e in book.entries { #expect(book.url(for: e) != nil, "missing \(e.file)") }
        for text in FaceConversation.tapPhrases + FaceConversation.demoPhrases {
            #expect(book.entry(for: text) != nil, "not recorded: \(text)")
        }
    }

    @Test func aRecordedPhraseDecodesIntoAClip() throws {
        let book = Phrasebook()
        let e = try #require(book.entry(for: "Tá bom!"))
        let clip = try PreparedClip.make(text: e.text, url: try #require(book.url(for: e)), alignment: nil)
        #expect(clip.duration > 0.3 && clip.duration < 3)
        #expect(clip.envelope.values.max()! > 0.8)
        #expect(clip.timeline.segments.count >= 4)
    }
}

/// The real speaker, in the Simulator's audio: the mouth must move in every phrase, not just the first (the player's
/// timeline used to keep running after a phrase, so from the second one the playhead was past the clip's end).
@Suite("Voice: speaking phrases in a row", .serialized)
@MainActor
struct SpeakerTests {
    @Test func theMouthMovesInEveryPhrase() async throws {
        let voice = CoguVoice()
        let phrases = ["Parei.", "Sentei.", "Tá bom!"]
        var peak: [String: Double] = [:]
        var energy: [String: Double] = [:]
        let speaking = Task { @MainActor in
            for p in phrases { await voice.say(p) }
        }
        let deadline = Date().addingTimeInterval(15)
        while Date() < deadline {
            if voice.isSpeaking, let t = voice.text {
                let m = voice.mouth()
                peak[t] = max(peak[t] ?? 0, m.shape.open)
                energy[t] = max(energy[t] ?? 0, m.energy)
            }
            if peak.count == phrases.count, !voice.isSpeaking { break }
            try await Task.sleep(for: .milliseconds(15))
        }
        await speaking.value
        for p in phrases {
            #expect((peak[p] ?? 0) > 0.3, "mouth did not open in \"\(p)\" (peak \(peak[p] ?? -1))")
            #expect((energy[p] ?? 0) > 0.5, "no loudness in \"\(p)\"")
        }
        #expect(!voice.isSpeaking && voice.mouth().shape == .rest)
    }
}

@Suite("Face: mood and animator")
struct FaceTests {
    @Test func moodFromWhatHeSays() {
        #expect(Mood.of("Tá bom!") == .happy)
        #expect(Mood.of("Opa, cadê você?") == .surprised)
        #expect(Mood.of("Não entendi.") == .sad)
        #expect(Mood.of("Cadê você? Vou procurar.") == .curious)
        #expect(Mood.of("Vou até a bola.") == .neutral)
    }

    private func run(_ a: inout FaceAnimator, seconds: Double, _ input: FaceInputs) -> [FacePose] {
        (0..<Int(seconds * 60)).map { _ in a.step(dt: 1 / 60, input) }
    }

    @Test func itBlinksAndOpensAgain() {
        var a = FaceAnimator(seed: 1)
        let poses = run(&a, seconds: 8, FaceInputs())
        #expect(poses.contains { $0.blink > 0.9 })
        #expect(poses.last!.blink < 0.1 || poses.suffix(15).contains { $0.blink < 0.1 })
        // a blink is short: never shut for more than ~0.2 s at a time
        var run = 0, longest = 0
        for p in poses { run = p.blink > 0.5 ? run + 1 : 0; longest = max(longest, run) }
        #expect(longest <= 12)
    }

    @Test func theGazeMovesButStaysInTheEyes() {
        var a = FaceAnimator(seed: 2)
        let poses = run(&a, seconds: 10, FaceInputs())
        let xs = poses.map(\.gaze.x)
        #expect(xs.max()! - xs.min()! > 0.1)                                 // it looks around
        #expect(poses.allSatisfy { ($0.gaze.x * $0.gaze.x + $0.gaze.y * $0.gaze.y).squareRoot() <= 1.0001 })
    }

    @Test func aFingerIsFollowed() {
        var a = FaceAnimator(seed: 3)
        let p = run(&a, seconds: 1, FaceInputs(lookAt: SIMD2(3, 0))).last!
        #expect(abs(p.gaze.x - 1) < 0.02 && abs(p.gaze.y) < 0.02)            // clamped to the unit circle
    }

    @Test func theMouthFollowsTheVoiceOnlyWhileSpeaking() {
        var a = FaceAnimator(seed: 4)
        let open = MouthShape(open: 0.8, width: 1.1)
        let speaking = run(&a, seconds: 0.25, FaceInputs(state: .speaking, mouth: open, energy: 0.8)).last!
        #expect(abs(speaking.mouth.open - 0.8) < 0.02)
        let after = run(&a, seconds: 0.25, FaceInputs(state: .idle, mouth: open)).last!
        #expect(after.mouth.open < 0.02)
    }

    @Test func statesAndMoodsShowInTheFace() {
        var a = FaceAnimator(seed: 5)
        let listening = run(&a, seconds: 1.5, FaceInputs(state: .listening)).last!
        #expect(listening.eyeScale > 1.05 && listening.listening > 0.9 && listening.browRaise > 0.25)
        let thinking = run(&a, seconds: 1.5, FaceInputs(state: .thinking)).last!
        #expect(thinking.thinking > 0.9 && thinking.droop > 0.2 && thinking.gaze.y < -0.3)
        let happy = run(&a, seconds: 1.5, FaceInputs(state: .speaking, mood: .happy)).last!
        #expect(happy.squint > 0.35 && happy.smile > 0.7)
        let sad = run(&a, seconds: 1.5, FaceInputs(state: .speaking, mood: .sad)).last!
        #expect(sad.smile < 0 && sad.lidTilt > 0.4)
    }

    @Test func reduceMotionKeepsTheHeadStill() {
        var a = FaceAnimator(seed: 6)
        let poses = run(&a, seconds: 6, FaceInputs(state: .speaking, mouth: MouthShape(open: 0.6, width: 1),
                                                    energy: 1, reduceMotion: true))
        #expect(poses.allSatisfy { $0.head == SIMD2(0, 0) && $0.tilt == 0 && $0.breathe == 0 })
        #expect(poses.last!.mouth.open > 0.5)                                  // the mouth still talks
        // without it the head moves
        var b = FaceAnimator(seed: 6)
        let moving = run(&b, seconds: 6, FaceInputs(state: .speaking, energy: 1))
        #expect(moving.contains { abs($0.tilt) > 0.005 })
    }

    @Test func theSameSeedGivesTheSameFace() {
        var a = FaceAnimator(seed: 7), b = FaceAnimator(seed: 7)
        #expect(run(&a, seconds: 3, FaceInputs()) == run(&b, seconds: 3, FaceInputs()))
        #expect(a.step(dt: 5, FaceInputs()).time - b.pose.time <= 0.1 + 1e-9) // a hitch is clamped
    }
}

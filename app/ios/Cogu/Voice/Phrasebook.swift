// The phrases recorded once in the Cogu's ElevenLabs voice and shipped in the app (Voice/Frases, made by
// tools/export_phrases.py from build/elevenlabs/frases): what he says offline and without a key (ADR-004, item 5),
// and the face's demo.

import AVFoundation
import Foundation

struct Phrasebook: Sendable {
    struct Entry: Sendable, Decodable, Equatable {
        var text: String
        var file: String
    }

    private(set) var voiceId: String = ElevenLabsTTS.defaultVoice
    private(set) var entries: [Entry] = []

    /// Said when a phrase is not recorded and the cloud is not there (sim/brain/conversation.py, OFFLINE).
    static let offline = "Agora não consigo pensar; só entendo os comandos simples."

    init(entries: [Entry], voiceId: String = ElevenLabsTTS.defaultVoice) {
        self.entries = entries
        self.voiceId = voiceId
    }

    /// frases.json in the app bundle.
    init(bundle: Bundle = .main) {
        struct File: Decodable {
            var voice_id: String
            var phrases: [Entry]
        }
        guard let url = bundle.url(forResource: "frases", withExtension: "json"),
              let data = try? Data(contentsOf: url),
              let file = try? JSONDecoder().decode(File.self, from: data) else { return }
        voiceId = file.voice_id
        entries = file.phrases
    }

    static func normalised(_ text: String) -> String {
        text.trimmingCharacters(in: .whitespacesAndNewlines).lowercased()
    }

    func entry(for text: String) -> Entry? {
        let key = Self.normalised(text)
        return entries.first { Self.normalised($0.text) == key }
    }

    func url(for entry: Entry, bundle: Bundle = .main) -> URL? {
        let name = (entry.file as NSString).deletingPathExtension
        return bundle.url(forResource: name, withExtension: "mp3")
    }
}

/// A decoded clip, ready for the face: mono samples, the loudness envelope and the viseme timeline.
struct PreparedClip: Sendable {
    var text: String
    var samples: [Float]
    var sampleRate: Double
    var envelope: MouthEnvelope
    var timeline: VisemeTimeline

    var duration: Double { Double(samples.count) / sampleRate }

    /// Decode (any format AVAudioFile reads: the MP3s here) to mono floats, then the envelope and, if no
    /// alignment came with the audio, an estimated one. Runs off the main actor.
    static func make(text: String, url: URL, alignment: Alignment?) throws -> PreparedClip {
        let file = try AVAudioFile(forReading: url)
        let format = file.processingFormat
        let frames = AVAudioFrameCount(file.length)
        guard frames > 0, let buffer = AVAudioPCMBuffer(pcmFormat: format, frameCapacity: frames) else {
            throw CocoaError(.fileReadCorruptFile)
        }
        try file.read(into: buffer)
        let n = Int(buffer.frameLength), channels = Int(format.channelCount)
        var mono = [Float](repeating: 0, count: n)
        if let data = buffer.floatChannelData {
            for c in 0..<channels {
                let ch = data[c]
                for k in 0..<n { mono[k] += ch[k] / Float(channels) }
            }
        }
        return prepared(text: text, samples: mono, sampleRate: format.sampleRate, alignment: alignment)
    }

    static func prepared(text: String, samples: [Float], sampleRate: Double, alignment: Alignment?) -> PreparedClip {
        let env = MouthEnvelope(samples: samples, sampleRate: sampleRate)
        let a = alignment ?? Alignment.estimate(text: text, envelope: env)
        return PreparedClip(text: text, samples: samples, sampleRate: sampleRate, envelope: env,
                            timeline: VisemeTimeline(a))
    }
}

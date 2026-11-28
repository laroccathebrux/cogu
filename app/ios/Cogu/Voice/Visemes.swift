// The mouth while the Cogu speaks: which shape each letter makes (a viseme), when each letter is said (an
// alignment: from ElevenLabs' "with-timestamps" TTS, or estimated from the audio), and how loud the audio is right
// now (MouthEnvelope). Pure Swift, no audio or UI here, so it is all unit-tested.

import Foundation

/// How the mouth looks: how open, how wide (rounded "o"/"u" are narrow, "i"/"e" spread).
struct MouthShape: Sendable, Equatable {
    var open: Double    // 0 closed … 1 wide open
    var width: Double   // 1 neutral; ~0.6 rounded, ~1.25 spread

    static let rest = MouthShape(open: 0, width: 1)

    func mixed(with other: MouthShape, _ t: Double) -> MouthShape {
        let t = min(1, max(0, t))
        return MouthShape(open: open + (other.open - open) * t, width: width + (other.width - width) * t)
    }

    /// The shape of the letter being said, opened by how loud the audio is now (0…1). Silence closes the mouth
    /// whatever the letter; "m", "b", "p" close it however loud.
    static func speaking(_ viseme: Viseme, energy: Double) -> MouthShape {
        let e = min(1, max(0, energy))
        var s = viseme.shape
        guard viseme != .mbp else { return MouthShape(open: 0, width: s.width) }
        let gate = min(1, e / 0.06)                       // below ~6 % it is a pause: closed
        s.open = min(1, s.open * (0.3 + 0.9 * e)) * gate
        // between letters (rest) the loudness alone still opens it a little, so no syllable is lost
        if viseme == .rest { s.open = 0.35 * e * gate }
        return s
    }
}

/// Mouth shapes for Brazilian Portuguese, few enough to read on a face.
enum Viseme: Sendable, Equatable, CaseIterable {
    case rest        // silence, spaces, punctuation
    case a           // a á à â ã: open
    case e           // e é ê: half open, spread
    case i           // i í y: little open, wide
    case o           // o ó ô õ: rounded, half open
    case u           // u ú w: rounded, small
    case mbp         // m b p: lips pressed
    case fv          // f v: lower lip under the teeth
    case consonant   // the rest (t d n l r s z c k g j x ç ...): slightly open

    var shape: MouthShape {
        switch self {
        case .rest: MouthShape(open: 0, width: 1)
        case .a: MouthShape(open: 0.95, width: 1.05)
        case .e: MouthShape(open: 0.6, width: 1.2)
        case .i: MouthShape(open: 0.38, width: 1.28)
        case .o: MouthShape(open: 0.72, width: 0.68)
        case .u: MouthShape(open: 0.42, width: 0.55)
        case .mbp: MouthShape(open: 0, width: 0.95)
        case .fv: MouthShape(open: 0.18, width: 1.05)
        case .consonant: MouthShape(open: 0.3, width: 1.0)
        }
    }

    var isVowel: Bool { [.a, .e, .i, .o, .u].contains(self) }

    static func of(_ c: Character) -> Viseme {
        switch Character(c.lowercased()) {
        case "a", "á", "à", "â", "ã", "ä": .a
        case "e", "é", "ê", "ë": .e
        case "i", "í", "ì", "î", "ï", "y": .i
        case "o", "ó", "ò", "ô", "õ", "ö": .o
        case "u", "ú", "ù", "û", "ü", "w": .u
        case "m", "b", "p": .mbp
        case "f", "v": .fv
        case let x where x.isLetter || x.isNumber: .consonant
        default: .rest
        }
    }

    /// The letters of a text as visemes, with the Portuguese spellings that do not sound as written: the "h" of
    /// "lh", "nh", "ch" (and a lone "h") makes no shape of its own, nor the "u" of "que", "qui", "gue", "gui".
    static func sequence(_ text: [Character]) -> [Viseme] {
        let low = text.map { Character($0.lowercased()) }
        var out = low.map(Viseme.of)
        for k in low.indices {
            let prev: Character? = k > 0 ? low[k - 1] : nil
            let next: Character? = k + 1 < low.count ? low[k + 1] : nil
            if low[k] == "h" {
                out[k] = k > 0 && out[k - 1] != .rest ? out[k - 1] : .rest   // silent: hold the previous shape
            } else if low[k] == "u", prev == "q" || prev == "g", let n = next, "eéêií".contains(n) {
                out[k] = .consonant
            }
        }
        return out
    }
}

/// When each character of the spoken text is said (seconds from the start of the audio).
struct Alignment: Sendable, Equatable {
    var characters: [Character]
    var starts: [Double]
    var ends: [Double]

    var isValid: Bool { characters.count == starts.count && starts.count == ends.count && !characters.isEmpty }

    /// Without timestamps (the recorded phrases, ElevenLabs without alignment): spread the letters over the part
    /// of the audio that has sound, vowels longer than consonants, a pause on commas. Good enough for a face; the
    /// loudness envelope still opens and closes the mouth at the real syllables.
    static func estimate(text: String, envelope: MouthEnvelope) -> Alignment {
        let chars = Array(text)
        guard !chars.isEmpty else { return Alignment(characters: [], starts: [], ends: []) }
        let (t0, t1) = envelope.voicedRange() ?? (0, envelope.duration)
        // trailing spaces and punctuation are said after the sound ends: zero length
        var last = chars.count - 1
        while last > 0, Viseme.of(chars[last]) == .rest { last -= 1 }
        let visemes = Viseme.sequence(chars)
        func weight(_ k: Int) -> Double {
            let c = chars[k]
            if k > last { return 0 }
            if ",;:".contains(c) { return 1.6 }
            if ".!?…".contains(c) { return 1.2 }
            if c == " " { return 0.35 }
            return visemes[k].isVowel ? 1.0 : 0.7
        }
        let w = chars.indices.map(weight)
        let total = max(w.reduce(0, +), 1e-9)
        var starts: [Double] = [], ends: [Double] = []
        var t = t0
        for k in chars.indices {
            let d = (t1 - t0) * w[k] / total
            starts.append(t)
            ends.append(t + d)
            t += d
        }
        return Alignment(characters: chars, starts: starts, ends: ends)
    }
}

/// The visemes over time, from an alignment; `shape(at:)` blends into the next letter near the end of each one
/// (coarticulation), so the mouth does not snap.
struct VisemeTimeline: Sendable, Equatable {
    struct Segment: Sendable, Equatable {
        var start: Double
        var end: Double
        var viseme: Viseme
    }

    private(set) var segments: [Segment] = []

    init(_ alignment: Alignment) {
        guard alignment.isValid else { return }
        let vis = Viseme.sequence(alignment.characters)
        for k in vis.indices {
            let s = alignment.starts[k], e = max(alignment.ends[k], s)
            if var lastSeg = segments.last, lastSeg.viseme == vis[k], s - lastSeg.end < 0.02 {
                lastSeg.end = e                               // same shape again ("ss", "rr"): one segment
                segments[segments.count - 1] = lastSeg
            } else if e > s {
                segments.append(Segment(start: s, end: e, viseme: vis[k]))
            }
        }
    }

    var duration: Double { segments.last?.end ?? 0 }

    /// The segment index at time t (binary search), or nil in a gap / outside.
    func index(at t: Double) -> Int? {
        var lo = 0, hi = segments.count - 1
        while lo <= hi {
            let mid = (lo + hi) / 2
            let s = segments[mid]
            if t < s.start { hi = mid - 1 } else if t >= s.end { lo = mid + 1 } else { return mid }
        }
        return nil
    }

    func viseme(at t: Double) -> Viseme {
        index(at: t).map { segments[$0].viseme } ?? .rest
    }

    /// The viseme at t and, near its end, how far to blend into the next one (0…0.5).
    func blend(at t: Double) -> (Viseme, Viseme, Double) {
        guard let k = index(at: t) else { return (.rest, .rest, 0) }
        let s = segments[k]
        let p = (t - s.start) / max(s.end - s.start, 1e-6)
        let next = k + 1 < segments.count && segments[k + 1].start - s.end < 0.03 ? segments[k + 1].viseme : .rest
        return (s.viseme, next, p > 0.6 ? (p - 0.6) / 0.4 * 0.5 : 0)
    }

    /// The mouth at time t for a given loudness.
    func mouth(at t: Double, energy: Double) -> MouthShape {
        let (a, b, k) = blend(at: t)
        let sa = MouthShape.speaking(a, energy: energy)
        guard k > 0 else { return sa }
        return sa.mixed(with: MouthShape.speaking(b, energy: energy), k)
    }
}

/// How loud the audio is, every 10 ms, as 0…1, normalised to the clip (TTS levels vary) with a fast attack and a
/// slower release, like a jaw. Made once from the decoded samples, then read at the playhead.
struct MouthEnvelope: Sendable, Equatable {
    static let frameRate = 100.0
    private(set) var values: [Float] = []
    private(set) var duration: Double = 0

    init(values: [Float], duration: Double) {
        self.values = values
        self.duration = duration
    }

    init(samples: [Float], sampleRate: Double) {
        guard sampleRate > 0, !samples.isEmpty else { return }
        duration = Double(samples.count) / sampleRate
        let hop = max(1, Int(sampleRate / Self.frameRate))
        let window = hop * 2
        let frames = (samples.count + hop - 1) / hop
        var db = [Float](repeating: -120, count: frames)
        samples.withUnsafeBufferPointer { s in
            for f in 0..<frames {
                let a = max(0, f * hop - hop / 2), b = min(s.count, a + window)
                guard b > a else { continue }
                var sum: Float = 0
                for k in a..<b { sum += s[k] * s[k] }
                let rms = (sum / Float(b - a)).squareRoot()
                db[f] = 20 * log10(rms + 1e-7)
            }
        }
        // normalise: the loud part of this clip (95th percentile) is "wide open", 34 dB below it is closed
        let sorted = db.sorted()
        let ceil = max(sorted[min(sorted.count - 1, Int(Double(sorted.count) * 0.95))], -34)
        let floor = ceil - 34
        var out = [Float](repeating: 0, count: frames)
        var level: Float = 0
        for f in 0..<frames {
            let x = min(1, max(0, (db[f] - floor) / (ceil - floor)))
            let target = pow(x, 1.6)                          // quiet hiss stays near closed
            level += (target - level) * (target > level ? 0.65 : 0.3)
            out[f] = level
        }
        values = out
    }

    /// Linear between frames; 0 before the start and after the end.
    func value(at t: Double) -> Double {
        guard !values.isEmpty, t >= 0, t <= duration else { return 0 }
        let x = t * Self.frameRate
        let k = Int(x)
        guard k + 1 < values.count else { return Double(values[min(k, values.count - 1)]) }
        let f = x - Double(k)
        return Double(values[k]) * (1 - f) + Double(values[k + 1]) * f
    }

    /// From the first to the last frame with sound (above `threshold`), in seconds.
    func voicedRange(threshold: Float = 0.1) -> (Double, Double)? {
        guard let a = values.firstIndex(where: { $0 > threshold }),
              let b = values.lastIndex(where: { $0 > threshold }) else { return nil }
        return (Double(a) / Self.frameRate, min(duration, Double(b + 1) / Self.frameRate))
    }
}

// What the face does, frame by frame, as plain numbers (FacePose): blinks, saccades, the eyelids and eyebrows of
// each state and mood, the mouth following the voice, the head's small bob and tilt while he talks. Pure Swift
// with a seeded random generator, so it is unit-tested; FaceView only draws the pose.

import Foundation

enum FaceState: Sendable, Equatable {
    case idle, listening, thinking, speaking

    var label: String {
        switch self {
        case .idle: "à toa"
        case .listening: "ouvindo"
        case .thinking: "pensando"
        case .speaking: "falando"
        }
    }
}

enum Mood: Sendable, Equatable {
    case neutral, happy, curious, sad, surprised

    /// A guess from what he is saying: enough for the eyebrows.
    static func of(_ text: String) -> Mood {
        let t = text.lowercased()
        let words = t.split(whereSeparator: { !$0.isLetter }).map(String.init)
        if words.first == "opa" || words.first == "uau" || words.first == "nossa" { return .surprised }
        if words.contains("não") || words.contains("desculpa") || t.contains("não consigo") { return .sad }
        if t.contains("?") { return .curious }
        if t.contains("!") { return .happy }
        return .neutral
    }
}

/// Everything the drawing needs. Distances are in face units (1 ≈ the face's width), angles in radians.
struct FacePose: Sendable, Equatable {
    var gaze = SIMD2<Double>(0, 0)       // where the eyes look, -1…1 (x right, y down)
    var blink = 0.0                      // 0 open … 1 shut
    var eyeScale = 1.0                   // bigger when attentive
    var squint = 0.0                     // 0…1, the lower lid up: a smile in the eyes
    var droop = 0.0                      // 0…1, the upper lid down: sleepy, sad, thinking
    var lidTilt = 0.0                    // -1…1, + = outer corners down (sad)
    var browRaise = 0.0                  // -1…1
    var browTilt = 0.0                   // -1…1, + = inner ends up (worried, curious)
    var mouth = MouthShape.rest
    var smile = 0.3                      // -1 frown … 1 smile (the closed mouth's curve and the corners)
    var cheeks = 0.3                     // 0…1, the orange blush
    var head = SIMD2<Double>(0, 0)       // offset
    var tilt = 0.0                       // head roll
    var breathe = 0.0                    // scale offset
    var listening = 0.0                  // 0…1, the "ears" (sound waves at the sides)
    var thinking = 0.0                   // 0…1, the dots
    var time = 0.0                       // seconds, for the drawing's own cycles (dots, waves)
}

struct FaceInputs: Sendable, Equatable {
    var state: FaceState = .idle
    var mood: Mood = .neutral
    var mouth: MouthShape = .rest        // from the voice, while speaking
    var energy = 0.0                     // loudness now, 0…1
    var lookAt: SIMD2<Double>?           // a finger on the screen (-1…1); nil = his own gaze
    var reduceMotion = false
}

/// A small, fast, seedable random generator (SplitMix64), so tests see the same face every run.
struct SplitMix: RandomNumberGenerator, Sendable {
    private var state: UInt64
    init(seed: UInt64) { state = seed }
    mutating func next() -> UInt64 {
        state &+= 0x9E37_79B9_7F4A_7C15
        var z = state
        z = (z ^ (z >> 30)) &* 0xBF58_476D_1CE4_E5B9
        z = (z ^ (z >> 27)) &* 0x94D0_49BB_1331_11EB
        return z ^ (z >> 31)
    }
}

struct FaceAnimator: Sendable {
    private(set) var pose = FacePose()
    private var rng: SplitMix
    private var t = 0.0
    private var gazeTarget = SIMD2<Double>(0, 0)
    private var nextSaccade = 0.8
    private var blinkStart: Double? = nil
    private var nextBlink = 1.6
    private var doubleBlink = false
    private var energy = 0.0
    private var lastState: FaceState = .idle

    static let blinkClose = 0.07, blinkOpen = 0.11

    init(seed: UInt64 = 0xC09) { rng = SplitMix(seed: seed) }

    private mutating func random(_ r: ClosedRange<Double>) -> Double { Double.random(in: r, using: &rng) }

    /// The expression a state and a mood ask for (the pose's slow parts head toward it).
    struct Expression: Equatable {
        var eyeScale = 1.0, squint = 0.0, droop = 0.06, lidTilt = 0.0
        var browRaise = 0.0, browTilt = 0.0, smile = 0.35, cheeks = 0.35, tilt = 0.0
    }

    static func expression(_ state: FaceState, _ mood: Mood) -> Expression {
        var x = Expression()
        switch state {
        case .idle: break
        case .listening:
            x.eyeScale = 1.08; x.droop = 0; x.browRaise = 0.35; x.browTilt = 0.2; x.smile = 0.25; x.tilt = 0.07
        case .thinking:
            x.eyeScale = 0.97; x.droop = 0.28; x.browRaise = 0.15; x.browTilt = -0.25; x.smile = 0.05
            x.tilt = -0.05
        case .speaking:
            x.droop = 0.02; x.browRaise = 0.1
        }
        switch mood {
        case .neutral: break
        case .happy:
            x.squint = 0.42; x.smile = 0.85; x.cheeks = 0.75; x.browRaise += 0.15
        case .curious:
            x.eyeScale += 0.05; x.browTilt = 0.45; x.browRaise += 0.15; x.tilt += 0.09
        case .sad:
            x.droop = 0.32; x.lidTilt = 0.55; x.browTilt = 0.6; x.smile = -0.25; x.cheeks = 0.2; x.browRaise -= 0.1
        case .surprised:
            x.eyeScale = 1.16; x.droop = 0; x.browRaise = 0.7; x.smile = 0.1
        }
        return x
    }

    /// Advance by dt seconds (clamped, so a hitch does not jump the face) and return the pose.
    mutating func step(dt rawDt: Double, _ input: FaceInputs) -> FacePose {
        let dt = min(max(rawDt, 0), 0.1)
        t += dt
        pose.time = t
        let still = input.reduceMotion
        func approach(_ x: inout Double, _ target: Double, rate: Double) {
            x += (target - x) * (1 - exp(-dt * rate))
        }

        // gaze: saccades (quick jumps, then still), a finger wins; Reduce Motion keeps the eyes steady
        if input.state != lastState {
            nextSaccade = t                                   // a new state: look somewhere new now
            if input.state == .listening || input.state == .speaking { gazeTarget = SIMD2(0, 0) }
            lastState = input.state
        }
        if let look = input.lookAt {
            let n = (look.x * look.x + look.y * look.y).squareRoot()
            gazeTarget = n > 1 ? look / n : look
        } else if still {
            gazeTarget = input.state == .thinking ? SIMD2(0.45, -0.55) : SIMD2(0, 0)
        } else if t >= nextSaccade {
            switch input.state {
            case .idle:
                let far = random(0...1) < 0.2
                let r = far ? random(0.55...0.95) : random(0...0.35)
                let a = random(0...(2 * .pi))
                gazeTarget = SIMD2(cos(a) * r, sin(a) * r * 0.7)
                nextSaccade = t + random(0.7...2.8)
                if far, random(0...1) < 0.4 { scheduleBlink() }
            case .listening:                                  // looking at you, tiny shifts
                gazeTarget = SIMD2(random(-0.12...0.12), random(-0.08...0.08))
                nextSaccade = t + random(1.2...2.6)
            case .thinking:                                   // up and to a side, wandering
                gazeTarget = SIMD2((random(0...1) < 0.5 ? -1 : 1) * random(0.35...0.6), random(-0.75...(-0.45)))
                nextSaccade = t + random(0.9...1.8)
            case .speaking:
                gazeTarget = SIMD2(random(-0.2...0.2), random(-0.12...0.1))
                nextSaccade = t + random(0.8...2.0)
            }
        }
        let gazeRate = input.lookAt != nil ? 14.0 : (still ? 6.0 : 32.0)
        approach(&pose.gaze.x, gazeTarget.x, rate: gazeRate)
        approach(&pose.gaze.y, gazeTarget.y, rate: gazeRate)

        // blinks: every few seconds, sometimes twice
        if blinkStart == nil, t >= nextBlink { scheduleBlink() }
        if let b = blinkStart {
            let s = t - b, total = Self.blinkClose + Self.blinkOpen
            if s < Self.blinkClose {
                pose.blink = s / Self.blinkClose
            } else if s < total {
                let o = (s - Self.blinkClose) / Self.blinkOpen
                pose.blink = 1 - o * o * (3 - 2 * o)
            } else {
                pose.blink = 0
                blinkStart = nil
                if doubleBlink {
                    doubleBlink = false
                    nextBlink = t + 0.12
                } else {
                    let base: ClosedRange<Double> = switch input.state {
                    case .listening: 3.5...6.5
                    case .speaking: 2.2...4.2
                    default: 2.0...5.5
                    }
                    nextBlink = t + random(base) * (still ? 1.4 : 1)
                    doubleBlink = random(0...1) < 0.15
                }
            }
        }

        // the slow expression
        let x = Self.expression(input.state, input.mood)
        approach(&pose.eyeScale, x.eyeScale, rate: 7)
        approach(&pose.squint, x.squint, rate: 6)
        approach(&pose.droop, x.droop, rate: 6)
        approach(&pose.lidTilt, x.lidTilt, rate: 6)
        approach(&pose.browRaise, x.browRaise + (input.state == .speaking ? 0.25 * energy : 0), rate: 9)
        approach(&pose.browTilt, x.browTilt, rate: 6)
        approach(&pose.smile, x.smile, rate: 6)
        approach(&pose.cheeks, x.cheeks, rate: 4)
        approach(&pose.listening, input.state == .listening ? 1 : 0, rate: 6)
        approach(&pose.thinking, input.state == .thinking ? 1 : 0, rate: 6)

        // the mouth follows the voice quickly (the voice already smooths the loudness)
        let mouthTarget = input.state == .speaking ? input.mouth : .rest
        approach(&pose.mouth.open, mouthTarget.open, rate: 30)
        approach(&pose.mouth.width, mouthTarget.width, rate: 22)
        approach(&energy, input.state == .speaking ? input.energy : 0, rate: 10)

        // the head: breathing, a slow sway, a nod with the syllables; none of it with Reduce Motion
        if still {
            pose.head = SIMD2(0, 0)
            pose.tilt = 0
            pose.breathe = 0
        } else {
            let sway = 0.018 * sin(2 * .pi * t / 7.3) + 0.012 * sin(2 * .pi * t / 3.1 + 1)
            let talk = input.state == .speaking ? 0.025 * sin(2 * .pi * t / 1.7) : 0
            approach(&pose.tilt, x.tilt + sway + talk, rate: 4)
            let bob = -0.022 * energy + 0.006 * sin(2 * .pi * t / 3.8)
            approach(&pose.head.y, bob, rate: 12)
            approach(&pose.head.x, 0.012 * pose.gaze.x, rate: 5)          // the head follows the eyes a bit
            approach(&pose.breathe, 0.008 * sin(2 * .pi * t / 3.8) + (input.state == .listening ? 0.02 : 0), rate: 5)
        }
        return pose
    }

    private mutating func scheduleBlink() {
        guard blinkStart == nil else { return }
        blinkStart = t
    }
}

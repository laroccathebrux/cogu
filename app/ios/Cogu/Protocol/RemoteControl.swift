// What the phone asks of the medula (ADR-005 §2, §4), as pure state: the BLE side calls `next()` 10 times a second
// and right away on a stop or a posture request. Pure Swift, unit-tested.

import Foundation

struct RemoteControl: Sendable {
    /// The last seq sent (the next command carries seq + 1, wrapping).
    private(set) var seq: UInt8 = 0
    private(set) var vx: Double = 0              // m/s
    private(set) var wz: Double = 0              // rad/s
    private(set) var posture: Posture = .stand
    private(set) var postureId: UInt8 = 0
    /// PARE latched: every command carries the STOP flag and zero velocity until `release()`.
    private(set) var stopped = false
    /// Synced with the medula's telemetry (postureId and seq taken from it), so connecting never replays a request.
    private(set) var synced = false

    /// The joystick, both axes in -1...1: forward up, turn right positive. Forward maps to 0.30 m/s, back to 0.10 m/s,
    /// turn to 1 rad/s (the medula's trained ranges; it clamps anyway). Ignored while stopped.
    mutating func setJoystick(forward: Double, right: Double) {
        guard !stopped else { return }
        let f = forward.isFinite ? min(1, max(-1, forward)) : 0
        let r = right.isFinite ? min(1, max(-1, right)) : 0
        vx = f >= 0 ? f * CoguProtocol.vxRange.upperBound : -f * CoguProtocol.vxRange.lowerBound
        wz = -r * CoguProtocol.wzRange.upperBound
    }

    /// A new posture request: the medula acts once per new id (stand from sitting or lying = "levanta").
    mutating func request(_ p: Posture) {
        posture = p
        postureId &+= 1
    }

    /// PARE: zero the velocity now; stays latched.
    mutating func stop() {
        stopped = true
        vx = 0
        wz = 0
    }

    mutating func release() { stopped = false }

    /// Takes the medula's last posture id and command seq from its telemetry, once per connection: the medula then
    /// sees no "new" posture request until the user asks for one (it may still be sitting from before, and a fresh
    /// app would otherwise send id 0 and stand it up).
    mutating func sync(with t: Telemetry) {
        guard !synced else { return }
        postureId = t.postureId
        seq = t.ack
        switch t.state {
        case .walking, .standingUp, .gettingUp: posture = .stand
        case .sittingDown, .sitting: posture = .sit
        case .lyingDown, .lying: posture = .lie
        }
        synced = true
    }

    /// A new connection: sync again from the next telemetry (the medula may have rebooted).
    mutating func unsync() { synced = false }

    /// The command to send now (the whole state, ADR-005 §2).
    mutating func next() -> Command {
        seq &+= 1
        return Command(seq: seq, vx: stopped ? 0 : vx, vy: 0, wz: stopped ? 0 : wz, posture: posture,
                       postureId: postureId, stop: stopped)
    }
}

/// Link quality, from what the phone sends and the telemetry that comes back. Times in seconds, any monotonic clock.
struct LinkStats: Sendable {
    private var sentAt = [Double?](repeating: nil, count: 256)
    private var lastTelemetrySeq: UInt8?
    private var lastAck: UInt8?
    private var arrivals: [Double] = []

    private(set) var commandsSent = 0
    private(set) var telemetryReceived = 0
    private(set) var telemetryLost = 0           // gaps in the telemetry seq
    private(set) var rejected = 0                // bad length, CRC, header or state
    private(set) var lastTelemetryAt: Double?
    /// Command sent -> telemetry acking it: includes the wait for the next 10 Hz telemetry (up to ~100 ms).
    private(set) var roundTrip: Double?
    private(set) var roundTripSmoothed: Double?

    mutating func didSend(seq: UInt8, at t: Double) {
        sentAt[Int(seq)] = t
        commandsSent += 1
    }

    mutating func didReceive(_ tel: Telemetry, at t: Double) {
        if let last = lastTelemetrySeq {
            let gap = Int(tel.seq &- last)
            if gap > 1 && gap < 128 { telemetryLost += gap - 1 }
        }
        lastTelemetrySeq = tel.seq
        telemetryReceived += 1
        lastTelemetryAt = t
        arrivals.append(t)
        arrivals.removeAll { t - $0 > 2 }
        if tel.ack != lastAck, let sent = sentAt[Int(tel.ack)], t >= sent, t - sent < 5 {
            let rtt = t - sent
            roundTrip = rtt
            roundTripSmoothed = roundTripSmoothed.map { 0.8 * $0 + 0.2 * rtt } ?? rtt
            sentAt[Int(tel.ack)] = nil
        }
        lastAck = tel.ack
    }

    mutating func didReject() { rejected += 1 }

    /// A new connection: the counters stay, the seq bookkeeping starts again.
    mutating func newConnection() {
        sentAt = [Double?](repeating: nil, count: 256)
        lastTelemetrySeq = nil
        lastAck = nil
        arrivals = []
        lastTelemetryAt = nil
        roundTrip = nil
        roundTripSmoothed = nil
    }

    /// Telemetry packets per second over the last second.
    func telemetryRate(at t: Double) -> Double { Double(arrivals.filter { t - $0 <= 1 }.count) }

    var lossPercent: Double {
        let total = telemetryReceived + telemetryLost
        return total == 0 ? 0 : 100 * Double(telemetryLost) / Double(total)
    }

    func telemetryAge(at t: Double) -> Double? { lastTelemetryAt.map { t - $0 } }
}

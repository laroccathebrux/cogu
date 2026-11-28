// The packets between the phone and the medula, version 1 (ADR-005). Pure Swift (Foundation only), no UIKit.
//
// The reference is sim/brain/protocol.py; firmware/medula/src/protocol.cpp is its C++ port. Both packets are at most
// 20 bytes (one BLE write or notification at the default MTU of 23). Every multi-byte field is little-endian; the last
// two bytes are a CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) of everything before them.
//
//   COMMAND, phone -> medula, 14 bytes, 10 times a second and at once on a stop or a new posture:
//     0 version << 4 | type (0x11) · 1 seq · 2-3 vx i16 mm/s · 4-5 vy i16 mm/s · 6-7 wz i16 mrad/s
//     8 posture (0 stand, 1 sit, 2 lie) · 9 posture_id · 10 flags (bit 0 STOP) · 11 reserved 0 · 12-13 crc
//
//   TELEMETRY, medula -> phone, 20 bytes, 10 times a second:
//     0 version << 4 | type (0x12) · 1 seq · 2 ack (last command seq taken) · 3 state · 4 posture_id (last acted on)
//     5 flags (bit 0 WATCHDOG, 1 LOW_BATTERY, 2 CUTOFF, 3 SERVO_FAULT) · 6-7 battery u16 mV
//     8-9 roll i16 cdeg · 10-11 pitch i16 cdeg · 12-13 vx i16 mm/s · 14-15 wz i16 mrad/s · 16 falls · 17 reserved · 18-19 crc
//
// The tests in CoguTests check these encoders byte for byte against the packets protocol.py prints.

import Foundation

enum CoguProtocol {
    static let version: UInt8 = 1
    static let commandType: UInt8 = 0x1
    static let telemetryType: UInt8 = 0x2
    static let commandSize = 14
    static let telemetrySize = 20

    /// The medula's own limits (walk v10's trained ranges, sim/brain/medula.py LIMITS): it clamps to these anyway.
    static let vxRange: ClosedRange<Double> = -0.10...0.30      // m/s
    static let vyRange: ClosedRange<Double> = -0.10...0.10      // m/s
    static let wzRange: ClosedRange<Double> = -1.0...1.0        // rad/s

    /// Without a valid command for this long the medula holds still (WATCHDOG flag): the phone must keep sending.
    static let watchdog: TimeInterval = 0.3
    /// The phone's command rate, and the medula's telemetry rate.
    static let rate: Double = 10

    /// CRC-16/CCITT-FALSE, as `binascii.crc_hqx(data, 0xFFFF)`. Check value: "123456789" -> 0x29B1.
    static func crc16<C: Collection>(_ data: C) -> UInt16 where C.Element == UInt8 {
        var crc: UInt16 = 0xFFFF
        for byte in data {
            crc ^= UInt16(byte) << 8
            for _ in 0..<8 {
                crc = (crc & 0x8000) != 0 ? (crc << 1) ^ 0x1021 : crc << 1
            }
        }
        return crc
    }

    /// `seq` comes after `last` (u8 counters that wrap): up to 127 ahead counts as newer.
    static func newer(_ seq: UInt8, than last: UInt8) -> Bool {
        let d = seq &- last
        return d > 0 && d < 128
    }

    /// Round half to even (as Python's `round()` and the firmware's `nearbyint`) and clamp to i16.
    static func i16(_ x: Double) -> Int16 {
        guard x.isFinite else { return x.isNaN ? 0 : (x > 0 ? .max : .min) }
        let r = x.rounded(.toNearestOrEven)
        return Int16(min(32767, max(-32768, r)))
    }

    static func u16(_ x: Double) -> UInt16 {
        guard x.isFinite else { return x.isNaN ? 0 : (x > 0 ? .max : 0) }
        return UInt16(min(65535, max(0, x.rounded(.toNearestOrEven))))
    }

    // little-endian helpers

    static func put(_ v: UInt16, into out: inout [UInt8]) {
        out.append(UInt8(v & 0xFF))
        out.append(UInt8(v >> 8))
    }

    static func put(_ v: Int16, into out: inout [UInt8]) { put(UInt16(bitPattern: v), into: &out) }

    static func u16(_ b: [UInt8], _ i: Int) -> UInt16 { UInt16(b[i]) | UInt16(b[i + 1]) << 8 }
    static func i16(_ b: [UInt8], _ i: Int) -> Int16 { Int16(bitPattern: u16(b, i)) }

    /// Appends the CRC of `body`.
    static func seal(_ body: [UInt8]) -> [UInt8] {
        var out = body
        put(crc16(body), into: &out)
        return out
    }

    /// Checks length, CRC and header (in that order, as the reference).
    static func open(_ data: [UInt8], size: Int, type: UInt8) throws(ProtocolError) {
        guard data.count == size else { throw .wrongLength(data.count, expected: size) }
        guard crc16(data[0..<(size - 2)]) == u16(data, size - 2) else { throw .badCRC }
        guard data[0] >> 4 == version, data[0] & 0x0F == type else { throw .badHeader(data[0]) }
    }
}

enum ProtocolError: Error, Equatable {
    case wrongLength(Int, expected: Int)
    case badCRC
    case badHeader(UInt8)
    case badPosture(UInt8)
    case badState(UInt8)
}

enum Posture: UInt8, CaseIterable, Sendable {
    case stand = 0, sit = 1, lie = 2
}

/// The medula's state (protocol.py STATES, in order).
enum MedulaState: UInt8, CaseIterable, Sendable {
    case walking = 0, sittingDown, sitting, lyingDown, lying, standingUp, gettingUp

    var label: String {
        switch self {
        case .walking: "Andando / em pé"
        case .sittingDown: "Sentando"
        case .sitting: "Sentado"
        case .lyingDown: "Deitando"
        case .lying: "Deitado"
        case .standingUp: "Levantando"
        case .gettingUp: "Levantando da queda"
        }
    }
}

struct TelemetryFlags: OptionSet, Sendable, Hashable {
    let rawValue: UInt8
    static let watchdog = TelemetryFlags(rawValue: 0x01)      // no command for 0.3 s: holding still
    static let lowBattery = TelemetryFlags(rawValue: 0x02)
    static let cutoff = TelemetryFlags(rawValue: 0x04)        // battery too low: sat down, ignores velocity and stand
    static let servoFault = TelemetryFlags(rawValue: 0x08)
}

/// Phone -> medula. Each command carries the whole state: losing one only delays it by 100 ms.
struct Command: Equatable, Sendable {
    static let stopFlag: UInt8 = 0x01

    var seq: UInt8 = 0
    var vx: Double = 0          // m/s, forward
    var vy: Double = 0          // m/s, left
    var wz: Double = 0          // rad/s, turn left
    var posture: Posture = .stand
    var postureId: UInt8 = 0    // +1 per new posture request: the medula acts once per new id
    var stop = false            // zero the velocity now, without the ramp

    func encode() -> [UInt8] {
        var b: [UInt8] = [CoguProtocol.version << 4 | CoguProtocol.commandType, seq]
        b.reserveCapacity(CoguProtocol.commandSize)
        CoguProtocol.put(CoguProtocol.i16(vx * 1000), into: &b)
        CoguProtocol.put(CoguProtocol.i16(vy * 1000), into: &b)
        CoguProtocol.put(CoguProtocol.i16(wz * 1000), into: &b)
        b += [posture.rawValue, postureId, stop ? Command.stopFlag : 0, 0]
        return CoguProtocol.seal(b)
    }

    var data: Data { Data(encode()) }

    static func decode(_ data: [UInt8]) throws(ProtocolError) -> Command {
        try CoguProtocol.open(data, size: CoguProtocol.commandSize, type: CoguProtocol.commandType)
        guard let posture = Posture(rawValue: data[8]) else { throw .badPosture(data[8]) }
        return Command(seq: data[1],
                       vx: Double(CoguProtocol.i16(data, 2)) / 1000,
                       vy: Double(CoguProtocol.i16(data, 4)) / 1000,
                       wz: Double(CoguProtocol.i16(data, 6)) / 1000,
                       posture: posture, postureId: data[9], stop: data[10] & Command.stopFlag != 0)
    }
}

/// Medula -> phone, 10 times a second.
struct Telemetry: Equatable, Sendable {
    var seq: UInt8 = 0
    var ack: UInt8 = 0                  // the last command seq the medula took
    var state: MedulaState = .walking
    var postureId: UInt8 = 0            // the last posture request it acted on
    var flags: TelemetryFlags = []
    var battery: Double = 8.4           // V
    var roll: Double = 0                // degrees (the medula's IMU)
    var pitch: Double = 0
    var vx: Double = 0                  // m/s, what the walker is doing now
    var wz: Double = 0                  // rad/s
    var falls: UInt8 = 0                // since power-on (wraps)

    func encode() -> [UInt8] {
        var b: [UInt8] = [CoguProtocol.version << 4 | CoguProtocol.telemetryType, seq, ack, state.rawValue, postureId,
                          flags.rawValue]
        b.reserveCapacity(CoguProtocol.telemetrySize)
        CoguProtocol.put(CoguProtocol.u16(battery * 1000), into: &b)
        CoguProtocol.put(CoguProtocol.i16(roll * 100), into: &b)
        CoguProtocol.put(CoguProtocol.i16(pitch * 100), into: &b)
        CoguProtocol.put(CoguProtocol.i16(vx * 1000), into: &b)
        CoguProtocol.put(CoguProtocol.i16(wz * 1000), into: &b)
        b += [falls, 0]
        return CoguProtocol.seal(b)
    }

    static func decode(_ data: [UInt8]) throws(ProtocolError) -> Telemetry {
        try CoguProtocol.open(data, size: CoguProtocol.telemetrySize, type: CoguProtocol.telemetryType)
        guard let state = MedulaState(rawValue: data[3]) else { throw .badState(data[3]) }
        return Telemetry(seq: data[1], ack: data[2], state: state, postureId: data[4],
                         flags: TelemetryFlags(rawValue: data[5]),
                         battery: Double(CoguProtocol.u16(data, 6)) / 1000,
                         roll: Double(CoguProtocol.i16(data, 8)) / 100,
                         pitch: Double(CoguProtocol.i16(data, 10)) / 100,
                         vx: Double(CoguProtocol.i16(data, 12)) / 1000,
                         wz: Double(CoguProtocol.i16(data, 14)) / 1000,
                         falls: data[16])
    }

    static func decode(_ data: Data) throws(ProtocolError) -> Telemetry { try decode([UInt8](data)) }
}

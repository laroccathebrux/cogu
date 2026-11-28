// The ADR-005 packets, byte for byte against sim/brain/protocol.py (Fixtures/protocol_examples.json, made by
// tools/export_fixtures.py), every one-byte corruption refused: the same checks as firmware/medula/test/test_native.cpp.

import Foundation
import Testing
@testable import Cogu

private final class BundleToken {}

struct Fixture: Decodable {
    struct Example: Decodable {
        let label: String
        let kind: String
        let reference: Bool
        let fields: [String: Double]
        let hex: String
        let decoded: [String: Double]
    }

    struct CRCCheck: Decodable {
        let ascii: String
        let crc: UInt16
    }

    let command_size: Int
    let telemetry_size: Int
    let crc_check: CRCCheck
    let examples: [Example]

    static let shared: Fixture = {
        let bundle = Bundle(for: BundleToken.self)
        let url = bundle.url(forResource: "protocol_examples", withExtension: "json")
            ?? bundle.url(forResource: "protocol_examples", withExtension: "json", subdirectory: "Fixtures")
        guard let url, let data = try? Data(contentsOf: url) else {
            fatalError("protocol_examples.json is not in the test bundle")
        }
        return try! JSONDecoder().decode(Fixture.self, from: data)
    }()

    static var commands: [Example] { shared.examples.filter { $0.kind == "command" } }
    static var telemetries: [Example] { shared.examples.filter { $0.kind == "telemetry" } }
}

extension Fixture.Example: CustomTestStringConvertible {
    var testDescription: String { label }

    var bytes: [UInt8] { hex.split(separator: " ").map { UInt8($0, radix: 16)! } }

    private func u8(_ d: [String: Double], _ k: String) -> UInt8 { UInt8(d[k]!) }

    func command(_ d: [String: Double]) -> Command {
        Command(seq: u8(d, "seq"), vx: d["vx"]!, vy: d["vy"]!, wz: d["wz"]!, posture: Posture(rawValue: u8(d, "posture"))!,
                postureId: u8(d, "posture_id"), stop: d["stop"]! != 0)
    }

    func telemetry(_ d: [String: Double]) -> Telemetry {
        Telemetry(seq: u8(d, "seq"), ack: u8(d, "ack"), state: MedulaState(rawValue: u8(d, "state"))!,
                  postureId: u8(d, "posture_id"), flags: TelemetryFlags(rawValue: u8(d, "flags")),
                  battery: d["battery"]!, roll: d["roll"]!, pitch: d["pitch"]!, vx: d["vx"]!, wz: d["wz"]!,
                  falls: u8(d, "falls"))
    }
}

@Suite("Protocol, ADR-005")
struct ProtocolTests {
    @Test func sizesAndCRCCheckValue() {
        #expect(CoguProtocol.commandSize == Fixture.shared.command_size)
        #expect(CoguProtocol.telemetrySize == Fixture.shared.telemetry_size)
        #expect(CoguProtocol.crc16(Array("123456789".utf8)) == 0x29B1)
        #expect(CoguProtocol.crc16(Array(Fixture.shared.crc_check.ascii.utf8)) == Fixture.shared.crc_check.crc)
    }

    @Test func fixtureHasTheFiveReferencePackets() {
        let reference = Fixture.shared.examples.filter(\.reference)
        #expect(reference.count == 5)
        // the same strings as firmware/medula/test/test_native.cpp
        #expect(reference.map(\.hex) == [
            "11 07 c8 00 00 00 f4 01 00 00 00 00 48 78",
            "11 08 00 00 00 00 00 00 00 00 01 00 63 21",
            "11 c8 00 00 00 00 00 00 01 03 00 00 c9 f0",
            "12 2a 07 00 00 00 aa 1e 96 00 bb fe c8 00 f4 01 00 00 5b c8",
            "12 ff c8 04 03 03 26 1b 00 00 00 00 00 00 00 00 02 00 7b d8",
        ])
    }

    @Test(arguments: Fixture.commands)
    func commandBytes(_ ex: Fixture.Example) throws {
        let encoded = ex.command(ex.fields).encode()
        #expect(encoded == ex.bytes, "\(ex.label)")
        let back = try Command.decode(ex.bytes)
        #expect(back == ex.command(ex.decoded))
        #expect(back.encode() == ex.bytes)
    }

    @Test(arguments: Fixture.telemetries)
    func telemetryBytes(_ ex: Fixture.Example) throws {
        let encoded = ex.telemetry(ex.fields).encode()
        #expect(encoded == ex.bytes, "\(ex.label)")
        let back = try Telemetry.decode(ex.bytes)
        #expect(back == ex.telemetry(ex.decoded))
        #expect(back.encode() == ex.bytes)
        #expect(try Telemetry.decode(Data(ex.bytes)) == back)
    }

    /// Any one corrupted byte is refused (XOR 0x5A, as protocol.py and the firmware test), and also every single-bit
    /// flip and every other value of each byte.
    @Test(arguments: Fixture.shared.examples)
    func everyOneByteCorruptionIsRefused(_ ex: Fixture.Example) {
        let good = ex.bytes
        var accepted: [String] = []
        for i in good.indices {
            for value in 0...255 where UInt8(value) != good[i] {
                var bad = good
                bad[i] = UInt8(value)
                let ok = ex.kind == "command" ? (try? Command.decode(bad)) != nil : (try? Telemetry.decode(bad)) != nil
                if ok { accepted.append("byte \(i) = 0x\(String(value, radix: 16))") }
            }
        }
        #expect(accepted.isEmpty, "\(ex.label): accepted \(accepted.prefix(5))")
    }

    @Test func xor5AMatchesTheReferenceCheck() {
        for ex in Fixture.shared.examples {
            for i in ex.bytes.indices {
                var bad = ex.bytes
                bad[i] ^= 0x5A
                if ex.kind == "command" {
                    #expect(throws: ProtocolError.self) { try Command.decode(bad) }
                } else {
                    #expect(throws: ProtocolError.self) { try Telemetry.decode(bad) }
                }
            }
        }
    }

    @Test func roundingAsTheReference() throws {
        let c = try Command.decode(Command(seq: 1, vx: -0.1234, vy: 0.05, wz: -1.0).encode())
        #expect(c.vx == -0.123 && c.vy == 0.05 && c.wz == -1.0)
        #expect(CoguProtocol.i16(0.5) == 0 && CoguProtocol.i16(1.5) == 2 && CoguProtocol.i16(-2.5) == -2)
        #expect(CoguProtocol.i16(1e9) == .max && CoguProtocol.i16(-1e9) == .min && CoguProtocol.i16(.nan) == 0)
    }

    @Test func wrongLengthOrTypeIsRefused() {
        let cmd = Command().encode()
        let tel = Telemetry().encode()
        #expect(throws: ProtocolError.wrongLength(0, expected: 14)) { try Command.decode([]) }
        #expect(throws: ProtocolError.wrongLength(13, expected: 14)) { try Command.decode(Array(cmd.dropLast())) }
        #expect(throws: ProtocolError.wrongLength(20, expected: 14)) { try Command.decode(tel) }   // a telemetry is not a command
        #expect(throws: ProtocolError.wrongLength(14, expected: 20)) { try Telemetry.decode(cmd) }
        #expect(throws: ProtocolError.wrongLength(21, expected: 20)) { try Telemetry.decode(tel + [0]) }
    }

    @Test func badHeaderPostureOrStateWithGoodCRCIsRefused() {
        var v2 = Array(Command().encode().dropLast(2))
        v2[0] = 0x21                                        // version 2
        #expect(throws: ProtocolError.badHeader(0x21)) { try Command.decode(CoguProtocol.seal(v2)) }
        var typeSwap = Array(Command().encode().dropLast(2))
        typeSwap[0] = 0x12
        #expect(throws: ProtocolError.badHeader(0x12)) { try Command.decode(CoguProtocol.seal(typeSwap)) }
        var posture = Array(Command().encode().dropLast(2))
        posture[8] = 3
        #expect(throws: ProtocolError.badPosture(3)) { try Command.decode(CoguProtocol.seal(posture)) }
        var state = Array(Telemetry().encode().dropLast(2))
        state[3] = 7
        #expect(throws: ProtocolError.badState(7)) { try Telemetry.decode(CoguProtocol.seal(state)) }
    }

    @Test func newerWrapsAsTheReference() {
        #expect(CoguProtocol.newer(0, than: 255))
        #expect(CoguProtocol.newer(5, than: 250))
        #expect(!CoguProtocol.newer(3, than: 3))
        #expect(!CoguProtocol.newer(2, than: 3))
        #expect(!CoguProtocol.newer(130, than: 2))
        #expect(CoguProtocol.newer(129, than: 2))
    }

    @Test func packetsFitOneBLEWrite() {
        #expect(Command().encode().count <= 20 && Telemetry().encode().count <= 20)
    }
}

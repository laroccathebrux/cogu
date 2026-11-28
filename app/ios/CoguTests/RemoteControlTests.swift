// The phone's side of ADR-005: whole-state commands, posture requests by id, the latched PARE, the sync on connect.

import Testing
@testable import Cogu

@Suite("RemoteControl and LinkStats")
struct RemoteControlTests {
    @Test func seqGoesUpByOneAndWraps() {
        var rc = RemoteControl()
        #expect(rc.next().seq == 1)
        #expect(rc.next().seq == 2)
        for _ in 0..<253 { _ = rc.next() }
        #expect(rc.next().seq == 0)                         // 256th packet wraps
        #expect(CoguProtocol.newer(rc.next().seq, than: 0))
    }

    @Test func joystickMapsToTheTrainedRanges() {
        var rc = RemoteControl()
        rc.setJoystick(forward: 1, right: 0)
        #expect(rc.next().vx == 0.30)
        rc.setJoystick(forward: -1, right: 1)
        let c = rc.next()
        #expect(c.vx == -0.10 && c.wz == -1.0 && c.vy == 0)  // right = turn right = negative wz
        rc.setJoystick(forward: 3, right: -7)                // out of range: clamped
        #expect(rc.next().vx == 0.30)
        #expect(rc.vx == 0.30 && rc.wz == 1.0)
    }

    @Test func stopIsLatchedAndRepeatedInEveryCommand() {
        var rc = RemoteControl()
        rc.setJoystick(forward: 1, right: 1)
        rc.stop()
        for _ in 0..<3 {
            let c = rc.next()
            #expect(c.stop && c.vx == 0 && c.wz == 0)
        }
        rc.setJoystick(forward: 1, right: 0)                 // ignored while stopped
        #expect(rc.next().vx == 0)
        rc.release()
        #expect(!rc.next().stop)
        rc.setJoystick(forward: 0.5, right: 0)
        #expect(rc.next().vx == 0.15)
    }

    @Test func postureRequestsGetANewIdEachTime() {
        var rc = RemoteControl()
        rc.request(.sit)
        let a = rc.next()
        #expect(a.posture == .sit && a.postureId == 1)
        #expect(rc.next().postureId == 1)                    // repeated, same request
        rc.request(.sit)                                     // asked again: a new request
        #expect(rc.next().postureId == 2)
        rc.request(.stand)
        let b = rc.next()
        #expect(b.posture == .stand && b.postureId == 3)
    }

    @Test func syncTakesTheMedulasPostureIdAndSeqOnce() {
        var rc = RemoteControl()
        rc.sync(with: Telemetry(seq: 9, ack: 250, state: .sitting, postureId: 41))
        #expect(rc.synced && rc.posture == .sit)
        let c = rc.next()
        #expect(c.postureId == 41 && c.seq == 251)           // no new request, and newer than the medula's last seq
        rc.sync(with: Telemetry(ack: 3, state: .lying, postureId: 7))   // already synced: ignored
        #expect(rc.next().postureId == 41)
        rc.unsync()
        rc.sync(with: Telemetry(ack: 3, state: .lying, postureId: 7))
        #expect(rc.posture == .lie && rc.next().postureId == 7)
    }

    @Test func linkStatsRoundTripLossAndRate() {
        var s = LinkStats()
        s.didSend(seq: 10, at: 1.00)
        s.didReceive(Telemetry(seq: 1, ack: 10), at: 1.08)
        #expect(abs(s.roundTrip! - 0.08) < 1e-9)
        s.didReceive(Telemetry(seq: 2, ack: 10), at: 1.18)   // same ack: no new sample
        #expect(abs(s.roundTrip! - 0.08) < 1e-9)
        s.didReceive(Telemetry(seq: 5, ack: 10), at: 1.48)   // seq 3 and 4 lost
        #expect(s.telemetryLost == 2 && s.telemetryReceived == 3)
        #expect(abs(s.lossPercent - 40) < 1e-9)
        #expect(s.telemetryRate(at: 1.5) == 3)
        #expect(s.telemetryRate(at: 2.3) == 1)
        #expect(abs(s.telemetryAge(at: 1.6)! - 0.12) < 1e-9)
        s.didReject()
        #expect(s.rejected == 1)
        s.newConnection()
        s.didReceive(Telemetry(seq: 200, ack: 0), at: 5)     // a new connection: no gap counted
        #expect(s.telemetryLost == 2)
    }
}

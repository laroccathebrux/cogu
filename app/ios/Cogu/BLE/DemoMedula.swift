// A pretend medula for the demo mode (DEBUG builds, launch argument `-demo`): it takes the commands the app would
// send and answers with plausible telemetry, so the screen can be designed and shown in the iOS Simulator, which
// has no Bluetooth. Nothing here runs in a release build.

#if DEBUG
import Foundation

struct DemoMedula {
    private(set) var telemetry = Telemetry(seq: 0, ack: 0, state: .sitting, postureId: 7, flags: [],
                                           battery: 7.86, roll: 0, pitch: 0, vx: 0, wz: 0, falls: 1)
    private var lastPostureId: UInt8 = 7
    private var transitionLeft: Double = 0
    private var target: MedulaState = .sitting
    private var command = Command(seq: 0, vx: 0, vy: 0, wz: 0, posture: .sit, postureId: 7, stop: false)
    private var t: Double = 0

    /// What the app sent (the medula keeps only the latest).
    mutating func receive(_ c: Command) {
        command = c
        telemetry.ack = c.seq
        guard c.postureId != lastPostureId else { return }
        lastPostureId = c.postureId
        telemetry.postureId = c.postureId
        switch (c.posture, telemetry.state) {
        case (.stand, .sitting), (.stand, .lying), (.stand, .sittingDown), (.stand, .lyingDown):
            start(.standingUp, then: .walking, seconds: 2.2)
        case (.sit, _) where telemetry.state != .sitting:
            start(.sittingDown, then: .sitting, seconds: 1.6)
        case (.lie, _) where telemetry.state != .lying:
            start(.lyingDown, then: .lying, seconds: 1.8)
        default:
            break
        }
    }

    /// 10 Hz.
    mutating func step(dt: Double) -> Telemetry {
        t += dt
        telemetry.seq &+= 1
        if transitionLeft > 0 {
            transitionLeft -= dt
            if transitionLeft <= 0 { telemetry.state = target }
        }
        let walking = telemetry.state == .walking && !command.stop
        let k = 0.25
        telemetry.vx += ((walking ? command.vx : 0) - telemetry.vx) * k
        telemetry.wz += ((walking ? command.wz : 0) - telemetry.wz) * k
        // the body sways a little; it leans into the walk
        let sway = telemetry.state == .walking ? 1.0 : 0.25
        telemetry.roll = sway * 1.6 * sin(t * 2.1) + (telemetry.state == .lying ? 84 : 0)
        telemetry.pitch = sway * 1.1 * sin(t * 1.3 + 0.7) + telemetry.vx * 22
        telemetry.battery = max(6.9, 7.86 - t * 0.0004)
        return telemetry
    }

    private mutating func start(_ state: MedulaState, then final: MedulaState, seconds: Double) {
        telemetry.state = state
        target = final
        transitionLeft = seconds
    }
}
#endif

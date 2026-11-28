// The Bluetooth link to the medula (firmware/medula/esp32/src/main.cpp): device "Cogu", one service, a command
// characteristic (write / write without response) and a telemetry one (read / notify, 10 Hz).
//
// While connected the phone sends the whole command 10 times a second (that is also the keep-alive: the medula holds
// still after 0.3 s without one), and at once on PARE or a posture request. It finds the Cogu by its service UUID or
// its name, reconnects on its own and remembers the board between launches.

@preconcurrency import CoreBluetooth
import Foundation
import Observation

@MainActor
@Observable
final class CoguLink: NSObject {
    static let serviceUUID = CBUUID(string: "c0901000-6f9b-4b3a-9c3e-436f67750001")
    static let commandUUID = CBUUID(string: "c0901001-6f9b-4b3a-9c3e-436f67750001")
    static let telemetryUUID = CBUUID(string: "c0901002-6f9b-4b3a-9c3e-436f67750001")
    static let deviceName = "Cogu"
    private static let savedPeripheralKey = "cogu.peripheral"

    enum Phase: Equatable {
        case starting, bluetoothOff, unauthorized, unsupported, scanning, connecting, discovering, connected, reconnecting

        var label: String {
            switch self {
            case .starting: "Iniciando o Bluetooth…"
            case .bluetoothOff: "Bluetooth desligado"
            case .unauthorized: "Sem permissão de Bluetooth (Ajustes › Cogu)"
            case .unsupported: "Este aparelho não tem Bluetooth LE"
            case .scanning: "Procurando o Cogu…"
            case .connecting: "Conectando…"
            case .discovering: "Abrindo os canais…"
            case .connected: "Conectado"
            case .reconnecting: "Ligação caiu, reconectando…"
            }
        }
    }

    private(set) var phase: Phase = .starting
    private(set) var telemetry: Telemetry?
    private(set) var stats = LinkStats()
    private(set) var control = RemoteControl()
    private(set) var rssi: Int?
    private(set) var peripheralName: String?
    /// The clock the view reads (ticks at 10 Hz so "telemetry age" moves even when nothing arrives).
    private(set) var now: Double = ProcessInfo.processInfo.systemUptime

    @ObservationIgnored private var central: CBCentralManager?
    @ObservationIgnored private var peripheral: CBPeripheral?
    @ObservationIgnored private var commandChr: CBCharacteristic?
    @ObservationIgnored private var telemetryChr: CBCharacteristic?
    @ObservationIgnored private var readyAt: Double?
    @ObservationIgnored private var reconnectSince: Double?
    @ObservationIgnored private var timer: Timer?
    @ObservationIgnored private var tick = 0
#if DEBUG
    /// Demo mode (launch argument `-demo`): a pretend medula instead of Bluetooth, for the simulator.
    @ObservationIgnored private var demo: DemoMedula?
#endif

    /// Wait this long for the first telemetry (to sync the posture id) before sending commands anyway.
    private static let syncTimeout = 1.0
    /// A pending reconnection that takes longer than this goes back to scanning (the board's address may change).
    private static let reconnectTimeout = 10.0

    var isConnected: Bool { phase == .connected }

    /// Commands go out once connected and synced (or after `syncTimeout` without telemetry).
    var isSending: Bool {
#if DEBUG
        // the demo has no characteristic, but waits for the sync like the real link (no surprise stand-up)
        if demo != nil, phase == .connected, let readyAt { return control.synced || now - readyAt >= Self.syncTimeout }
#endif
        guard phase == .connected, commandChr != nil, let readyAt else { return false }
        return control.synced || now - readyAt >= Self.syncTimeout
    }

    override init() {
        super.init()
        // The unit tests run inside this app: no Bluetooth there (and no permission prompt).
        guard ProcessInfo.processInfo.environment["XCTestConfigurationFilePath"] == nil else { return }
#if DEBUG
        if ProcessInfo.processInfo.arguments.contains("-demo") {
            demo = DemoMedula()
            peripheralName = "Cogu (demonstração)"
            phase = .connected
            readyAt = now
        } else {
            central = CBCentralManager(delegate: self, queue: .main)
        }
#else
        central = CBCentralManager(delegate: self, queue: .main)
#endif
        let timer = Timer(timeInterval: 1 / CoguProtocol.rate, repeats: true) { [weak self] _ in
            MainActor.assumeIsolated { self?.onTick() }
        }
        RunLoop.main.add(timer, forMode: .common)
        self.timer = timer
    }

    // MARK: what the UI asks for

    func setJoystick(forward: Double, right: Double) { control.setJoystick(forward: forward, right: right) }

    /// The joystick let go: zero now, without waiting for the next tick.
    func joystickReleased() {
        control.setJoystick(forward: 0, right: 0)
        sendNow()
    }

    /// PARE: latched, sent right away (and repeated in every command while stopped).
    func stop() {
        control.stop()
        sendNow()
    }

    func release() { control.release() }

    func request(_ posture: Posture) {
        control.request(posture)
        sendNow()
    }

    /// The app goes to the background: stop now (the medula's watchdog then holds it still).
    func enteredBackground() { stop() }

    // MARK: sending

    private func onTick() {
        now = ProcessInfo.processInfo.systemUptime
        tick += 1
#if DEBUG
        if demo != nil {
            if let tel = demo?.step(dt: 1 / CoguProtocol.rate) {
                telemetry = tel
                stats.didReceive(tel, at: now)
                if !control.synced { control.sync(with: tel) }
            }
            if isSending { send(control.next(), urgent: false) }
            rssi = -56 - (tick / 7) % 5
            return
        }
#endif
        if isSending { send(control.next(), urgent: false) }
        if phase == .connected, tick % 10 == 0 { peripheral?.readRSSI() }
        if phase == .reconnecting, let since = reconnectSince, now - since > Self.reconnectTimeout {
            if let p = peripheral { central?.cancelPeripheralConnection(p) }
            forgetPeripheral()
            startScanning()
        }
    }

    private func sendNow() {
        now = ProcessInfo.processInfo.systemUptime
        // A stop goes out even before the sync (it is always safe); a posture request waits for it.
        guard isSending || (control.stopped && phase == .connected && commandChr != nil) else { return }
        send(control.next(), urgent: true)
    }

    private func send(_ command: Command, urgent: Bool) {
#if DEBUG
        if demo != nil {
            demo?.receive(command)
            stats.didSend(seq: command.seq, at: ProcessInfo.processInfo.systemUptime)
            return
        }
#endif
        guard let peripheral, let chr = commandChr else { return }
        let props = chr.properties
        let type: CBCharacteristicWriteType
        if !urgent, props.contains(.writeWithoutResponse) {
            // the next tick carries the whole state again: skip if the radio queue is full
            guard peripheral.canSendWriteWithoutResponse else { return }
            type = .withoutResponse
        } else {
            type = props.contains(.write) ? .withResponse : .withoutResponse
        }
        peripheral.writeValue(command.data, for: chr, type: type)
        stats.didSend(seq: command.seq, at: ProcessInfo.processInfo.systemUptime)
    }

    // MARK: finding and connecting

    private func startScanning() {
        guard let central, central.state == .poweredOn else { return }
        phase = .scanning
        // no service filter: the name may come in the scan response; we match on either below
        central.scanForPeripherals(withServices: nil, options: [CBCentralManagerScanOptionAllowDuplicatesKey: false])
    }

    private func connect(_ p: CBPeripheral, reconnecting: Bool = false) {
        guard let central else { return }
        central.stopScan()
        peripheral = p
        peripheralName = p.name ?? Self.deviceName
        p.delegate = self
        phase = reconnecting ? .reconnecting : .connecting
        reconnectSince = reconnecting ? ProcessInfo.processInfo.systemUptime : nil
        central.connect(p, options: nil)        // no timeout on iOS: it completes when the board is in range
        UserDefaults.standard.set(p.identifier.uuidString, forKey: Self.savedPeripheralKey)
    }

    private func forgetPeripheral() {
        peripheral = nil
        commandChr = nil
        telemetryChr = nil
        readyAt = nil
        reconnectSince = nil
        rssi = nil
    }

    private func powerOn() {
        guard let central else { return }
        if let p = central.retrieveConnectedPeripherals(withServices: [Self.serviceUUID]).first {
            connect(p)
        } else if let saved = UserDefaults.standard.string(forKey: Self.savedPeripheralKey),
                  let id = UUID(uuidString: saved),
                  let p = central.retrievePeripherals(withIdentifiers: [id]).first {
            connect(p, reconnecting: true)      // pending; falls back to scanning after reconnectTimeout
        } else {
            startScanning()
        }
    }

    fileprivate func handleState(_ state: CBManagerState) {
        switch state {
        case .poweredOn:
            powerOn()
        case .poweredOff:
            forgetPeripheral()
            phase = .bluetoothOff
        case .unauthorized:
            phase = .unauthorized
        case .unsupported:
            phase = .unsupported
        default:
            phase = .starting
        }
    }

    fileprivate func handleDiscovery(_ p: CBPeripheral, advertisement: [String: Any]) {
        guard phase == .scanning else { return }
        let services = advertisement[CBAdvertisementDataServiceUUIDsKey] as? [CBUUID] ?? []
        let name = advertisement[CBAdvertisementDataLocalNameKey] as? String ?? p.name
        guard services.contains(Self.serviceUUID) || name == Self.deviceName else { return }
        connect(p)
    }

    fileprivate func handleConnected(_ p: CBPeripheral) {
        guard p == peripheral else { return }
        phase = .discovering
        reconnectSince = nil
        p.discoverServices([Self.serviceUUID])
    }

    fileprivate func handleDisconnected(_ p: CBPeripheral) {
        guard p == peripheral else { return }
        commandChr = nil
        telemetryChr = nil
        readyAt = nil
        rssi = nil
        control.unsync()
        stats.newConnection()
        connect(p, reconnecting: true)          // auto-reconnect: pending until the board is back
    }

    fileprivate func handleFailedToConnect(_ p: CBPeripheral) {
        guard p == peripheral else { return }
        forgetPeripheral()
        startScanning()
    }

    fileprivate func handleServices(_ p: CBPeripheral) {
        guard let service = p.services?.first(where: { $0.uuid == Self.serviceUUID }) else {
            central?.cancelPeripheralConnection(p)        // not our board after all
            return
        }
        p.discoverCharacteristics([Self.commandUUID, Self.telemetryUUID], for: service)
    }

    fileprivate func handleCharacteristics(_ p: CBPeripheral, service: CBService) {
        for chr in service.characteristics ?? [] {
            if chr.uuid == Self.commandUUID { commandChr = chr }
            if chr.uuid == Self.telemetryUUID { telemetryChr = chr }
        }
        guard commandChr != nil, let tel = telemetryChr else {
            central?.cancelPeripheralConnection(p)
            return
        }
        p.setNotifyValue(true, for: tel)
        p.readValue(for: tel)                   // the last telemetry right away, to sync the posture id
        control.unsync()
        stats.newConnection()
        readyAt = ProcessInfo.processInfo.systemUptime
        phase = .connected
    }

    fileprivate func handleValue(_ data: Data?, for uuid: CBUUID) {
        guard uuid == Self.telemetryUUID, let data else { return }
        let t = ProcessInfo.processInfo.systemUptime
        do {
            let tel = try Telemetry.decode(data)
            telemetry = tel
            stats.didReceive(tel, at: t)
            if !control.synced {
                control.sync(with: tel)
            }
        } catch {
            stats.didReject()
        }
    }

    fileprivate func handleRSSI(_ value: Int) { rssi = value }
}

// CoreBluetooth calls back on the main queue (the manager was made with `queue: .main`).
extension CoguLink: CBCentralManagerDelegate {
    nonisolated func centralManagerDidUpdateState(_ central: CBCentralManager) {
        let state = central.state
        MainActor.assumeIsolated { handleState(state) }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didDiscover peripheral: CBPeripheral,
                                    advertisementData: [String: Any], rssi RSSI: NSNumber) {
        nonisolated(unsafe) let ad = advertisementData
        MainActor.assumeIsolated { handleDiscovery(peripheral, advertisement: ad) }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didConnect peripheral: CBPeripheral) {
        MainActor.assumeIsolated { handleConnected(peripheral) }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didDisconnectPeripheral peripheral: CBPeripheral,
                                    error: Error?) {
        MainActor.assumeIsolated { handleDisconnected(peripheral) }
    }

    nonisolated func centralManager(_ central: CBCentralManager, didFailToConnect peripheral: CBPeripheral,
                                    error: Error?) {
        MainActor.assumeIsolated { handleFailedToConnect(peripheral) }
    }
}

extension CoguLink: CBPeripheralDelegate {
    nonisolated func peripheral(_ peripheral: CBPeripheral, didDiscoverServices error: Error?) {
        MainActor.assumeIsolated { handleServices(peripheral) }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didDiscoverCharacteristicsFor service: CBService,
                                error: Error?) {
        MainActor.assumeIsolated { handleCharacteristics(peripheral, service: service) }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didUpdateValueFor characteristic: CBCharacteristic,
                                error: Error?) {
        let data = characteristic.value
        let uuid = characteristic.uuid
        MainActor.assumeIsolated { handleValue(data, for: uuid) }
    }

    nonisolated func peripheral(_ peripheral: CBPeripheral, didReadRSSI RSSI: NSNumber, error: Error?) {
        let value = RSSI.intValue
        guard error == nil else { return }
        MainActor.assumeIsolated { handleRSSI(value) }
    }

    nonisolated func peripheralIsReady(toSendWriteWithoutResponse peripheral: CBPeripheral) {}
}

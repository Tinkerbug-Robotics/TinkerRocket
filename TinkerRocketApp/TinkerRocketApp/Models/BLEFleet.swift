//
//  BLEFleet.swift
//  TinkerRocketApp
//
//  Multi-device BLE manager — owns CBCentralManager, scanning, and
//  routes connection events to individual BLEDevice instances.
//  Extracted from BLEManager.swift for multi-device support.
//

import Foundation
import CoreBluetooth
import Combine
import UIKit

class BLEFleet: NSObject, ObservableObject {
    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    // MARK: - Published state

    @Published var isScanning = false
    // #394: true only when the user explicitly asked to add a device (the "Add"
    // button), false for automatic/background scans (auto-scan-on-disconnect,
    // session restore). The dashboard's "Add Device"
    // sheet gates on this so a returning unit re-pairing silently doesn't pop
    // an unsolicited modal.
    @Published var userInitiatedScan = false
    @Published var statusMessage = "Not connected"
    /// #1413: why Bluetooth is unavailable, so a view can offer a way forward
    /// instead of only naming the problem. See BluetoothAvailability.
    @Published var bluetoothAvailability: BluetoothAvailability = .unknown
    @Published var discoveredDevices: [DiscoveredDevice] = []

    /// Currently connected devices (for now, max 1 — multi-connect in PR #4).
    @Published var devices: [BLEDevice] = [] {
        didSet {
            for d in devices {
                if let id = d.peripheralID { lastInstances[id] = d }
            }
        }
    }

    /// The last instance the fleet held for each peripheral, kept after it
    /// drops (liveDevice). Not published: a screen's body reads it.
    private var lastInstances: [UUID: BLEDevice] = [:]

    /// Registry of every device ever provisioned/seen, keyed by hardware
    /// unitID.  Lives on the fleet (not a view) because BLEDevice feeds it
    /// on every config_identity readback — including for non-active devices.
    let knownDevices: KnownDeviceStore

    /// The owner codes on this phone (BLEFleetOwner.swift).
    let owners: OwnerCodeStore
    /// The board whose code is being entered.
    @Published var codeRequest: OwnerCodeRequest?
    @Published var ownerNotice: OwnerNotice?
    /// What there is to say or ask about owner codes that nobody tapped for: on
    /// the page, never over it (user, 2026-12-30).
    @Published var ownerLine: OwnerLine?
    /// So is a board that turned this phone away.
    @Published var codeNeeded: OwnerCodeRequest?
    /// The link "Make It Mine" was tapped for, until its board has a new owner.
    @Published var takingBack: UUID?
    /// It was connected after its two minutes were over.
    @Published var takeBackTooLate = false
    /// What the board of `watch` broadcasts.
    @Published private(set) var watched: OwnerBroadcast?
    private var watchedLink: UUID?
    /// Proofs in a row that a link ended on.
    var wrongCodes: [UUID: Int] = [:]

    /// The live BLEDevice for a hardware unitID, if that device is currently
    /// connected AND has completed its identity readback.  Used by the
    /// device manager to decide push-now vs queue-for-next-connect.
    func connectedDevice(unitID: String) -> BLEDevice? {
        guard !unitID.isEmpty else { return nil }
        return devices.first { $0.unitID == unitID }
    }

    /// Which connected device the dashboard is showing (`shownRocket`).
    @Published var activeDeviceID: UUID?

    /// The boards whose link dropped by itself, the last one last (`LostLink`).
    /// They are not among `devices`: nothing is sent to them, and voice and the
    /// settings sync leave them alone.
    @Published private(set) var lostLinks: [LostLink] = []

    /// The one of them that still has the dashboard, instead of a connected
    /// board: it was on screen when it dropped, and gets the screen back.
    @Published var heldLinkID: UUID?

    /// Latest usable rocket GPS fix per rocket.  Lives on the fleet
    /// (not on a BLEDevice) because BLEFleet destroys+recreates a
    /// BLEDevice on every BLE disconnect/reconnect — without an outer
    /// cache, the map would blank every time the phone briefly loses
    /// the base station.  In-memory only; cleared on app kill.  #140.
    /// Keyed by (networkID, rocketID) — rocket IDs are only unique per
    /// network, and two BS/rocket pairs on different networks may reuse
    /// an id (#390). The key uses the LIVE networkID at record time, so
    /// a fix recorded in the first ~second after connect (before the
    /// identity readback populates networkID) can land under nid 0 and
    /// be superseded once the real nid is known — harmless, the next
    /// valid fix re-latches under the right key.
    @Published var lastValidRocketFixes: [RocketKey: LastValidRocketFix] = [:]

    /// Rockets seen flying this app session: a live frame said INFLIGHT or
    /// LANDED, or carried the launch flag (a simulated flight does not count).
    /// On the fleet, not the BLEDevice or RemoteRocket, because both are
    /// rebuilt on every reconnect — and a reconnect is exactly what happens
    /// during a recovery walk. The base-station focus heal leaves a pinned
    /// rocket in this set alone, so the rocket that flew keeps the screen
    /// (lost, last fix) when it goes quiet on the ground. In-memory only.
    @Published private(set) var flownRockets: Set<RocketKey> = []

    /// What was seen of each rocket's flight, for its Flight card. On the
    /// fleet for the reason `flownRockets` is. Not `@Published`: it changes with
    /// a frame, and that redraws the card.
    private var flightWatches: [RocketKey: FlightWatch] = [:]

    /// The settings of the rocket that a board, by its hardware ID, is in. Set
    /// by the dashboard, which has them.
    var settingsOf: (String) -> RocketProfile? = { _ in nil }

    /// Of the rocket that the board `boardID` of `device` is in. nil when it is
    /// not known which that is: never another rocket's.
    private func settings(ofBoard boardID: UInt8, on device: BLEDevice) -> RocketProfile? {
        let board = device.isBaseStation
            ? knownDevices.heardBoard(boardID: boardID, by: device)?.unitID : device.unitID
        return board.flatMap(settingsOf)
    }

    private func recovery(ofBoard boardID: UInt8, on device: BLEDevice) -> RecoveryProfile? {
        settings(ofBoard: boardID, on: device).map { RecoveryProfile($0) }
    }

    /// Of the rocket that the callouts follow.
    private var voiceRecovery: RecoveryProfile? {
        guard let link = calloutLink, let rid = link.voiceStreamRocketID else { return nil }
        return recovery(ofBoard: rid, on: link)
    }

    /// What the app says of its rockets with no screen asking: a rocket that
    /// turned red on the pad, and the radio link (`FleetAlerts`).
    private(set) lazy var alerts = FleetAlerts(fleet: self)

    func flightSeen(of key: RocketKey?) -> FlightSeen? {
        key.flatMap { flightWatches[watchKey(of: $0)] }?.seen
    }

    /// In the first second of a link the network is not known yet
    /// (`LandingLog.sameRocket`).
    private func watchKey(of key: RocketKey) -> RocketKey {
        flightWatches[key] != nil ? key : flightWatches.keys.first { LandingLog.sameRocket($0, key) } ?? key
    }

    private func watchFlight(_ telemetry: TelemetryData, key: RocketKey, from device: BLEDevice) {
        let known = watchKey(of: key)
        var watch = flightWatches.removeValue(forKey: known) ?? FlightWatch()
        watch.note(telemetry, now: device.nowProvider(), padGapMs: {
            guard device.isBaseStation else { return 0 }
            return device.remoteRockets.first { $0.rocketID == key.rocketID }?.padGapMs(baseStation: device.rocketConfig) ?? 0
        }, recovery: { recovery(ofBoard: key.rocketID, on: device) })
        flightWatches[known.networkID == 0 ? key : known] = watch
    }

    /// Every rocket frame `BLEDevice` decodes, relayed or direct, under the
    /// rocket's own key: the flown latch, what the Flight card says, and the
    /// saved landings (the virtual rocket's scripted flights are not saved).
    func noteRocketFrame(_ telemetry: TelemetryData, key: RocketKey, from device: BLEDevice) {
        noteFlightProgress(telemetry, key: key)
        watchFlight(telemetry, key: key, from: device)
        alerts.noteFrame(telemetry, key: key, from: device)
        if device.peripheralID != VirtualRocketDriver.peripheralID {
            landingLog.noteFrame(telemetry, key: key)
        }
    }

    /// Latch `key` into `flownRockets` off one telemetry frame.
    func noteFlightProgress(_ telemetry: TelemetryData, key: RocketKey) {
        guard telemetry.data_status == .live, !telemetry.sim_active else { return }
        guard telemetry.state == "INFLIGHT" || telemetry.state == "LANDED"
                || telemetry.launch_flag else { return }
        if !flownRockets.contains(key) { flownRockets.insert(key) }
    }

    /// #390: roster rockets the user chose to hide from the dashboard.
    /// Everything discovered displays by default; hiding is a pure view
    /// filter (it never changes radios or command routing).
    @Published var hiddenRocketKeys: Set<RocketKey> = []

    /// #390: which base station's "pair" (the BS + the rockets it carries)
    /// the dashboard foregrounds. nil = auto (the first connected BS).
    /// Only set explicitly by the user via the pair switcher.
    @Published var foregroundBSID: UUID?

    /// #390: per-base-station radio focus (rocketID), keyed by peripheral
    /// identifier so it survives the BLEDevice recreation on reconnect.
    /// Auto-latched to the first rocket a BS hears; switched explicitly by
    /// the user. Pushed to the BS via SET_FOCUS_ROCKET when supported.
    @Published var bsFocus: [UUID: UInt8] = [:]

    /// Per-device OTA driver (#8 phase 2, #15 second pass).  Same rationale
    /// as lastValidRocketFixes: BLEDevice is recreated on each reconnect,
    /// so OTASession must live above it — otherwise the "Updated successfully"
    /// state on FirmwareUpdateView gets wiped by the post-OTA reboot's
    /// disconnect cycle. Keyed by peripheral.identifier (stable across
    /// reconnect for the same physical device).
    ///
    /// Not @Published: FirmwareUpdateView's body creates the session, and a
    /// publish from inside a body re-runs that body. Nothing observes the map;
    /// the screen observes the session it gets back.
    private(set) var otaSessions: [UUID: OTASession] = [:]

    /// Get-or-create the OTA driver for `device`. The same OTASession
    /// instance is returned across reconnects for the same peripheral.
    ///
    /// A device with no peripheral (the Virtual Rocket, the offline stand-in
    /// a rocket's board settings open on) has no reconnect to survive, so it
    /// keeps one session on the instance itself. The session finds no link,
    /// so a flash on it fails at OTA_BEGIN, before a byte is sent. It used to
    /// be keyed by a fresh UUID: every call made a new session, the publish
    /// re-ran the screen's body, and that call made the next one, so the
    /// screen hung at ~98 % CPU on the Virtual Rocket (2026-12-04).
    @MainActor
    func otaSession(for device: BLEDevice) -> OTASession {
        guard let id = device.peripheralID else {
            if let own = device.peripheralLessOTASession { return own }
            let session = OTASession(linkLookup: { nil })
            device.peripheralLessOTASession = session
            return session
        }
        if let existing = otaSessions[id] { return existing }
        let session = OTASession(fleet: self, peripheralID: id)
        otaSessions[id] = session
        return session
    }

    /// Whole-rocket update drivers (docs/plans/rocket-firmware-bundle.md),
    /// one per peripheral like `otaSessions`, and built on the same
    /// peripheral's OTASession so its reboot reconnect works unchanged. Not
    /// @Published, for the reason `otaSessions` is not.
    private(set) var rocketUpdateSessions: [UUID: RocketUpdateSession] = [:]

    /// Called with a board's hardware id when a rocket update on it has
    /// finished and the settings hold is lifted. The dashboard points it at
    /// the settings syncer, which then sends what it held back.
    var onRocketUpdateFinished: ((String) -> Void)?

    /// Get-or-create the rocket update driver for `device`.
    @MainActor
    func rocketUpdateSession(for device: BLEDevice) -> RocketUpdateSession {
        guard let id = device.peripheralID else {
            if let own = device.peripheralLessRocketUpdateSession { return own }
            let session = RocketUpdateSession(ota: otaSession(for: device),
                                              store: RocketUpdateStore.shared,
                                              linkLookup: { nil })
            device.peripheralLessRocketUpdateSession = session
            return session
        }
        if let existing = rocketUpdateSessions[id] { return existing }
        let session = RocketUpdateSession(
            ota: otaSession(for: device), store: RocketUpdateStore.shared,
            linkLookup: { [weak self] in
                self?.devices.first { $0.peripheralID == id }
            })
        session.onFinished = { [weak self] unit in self?.onRocketUpdateFinished?(unit) }
        rocketUpdateSessions[id] = session
        return session
    }

    /// The instance the fleet holds NOW for `device`'s peripheral.
    ///
    /// A screen keeps the BLEDevice it was opened with, and the fleet replaces
    /// that object on every disconnect/reconnect. After a reboot (the one an
    /// out-computer OTA causes, for example) the kept object is a dead copy:
    /// `isConnected` stays false for good and its identity fields stop at the
    /// drop. Resolving by peripheral, the key `otaSessions` and `bsFocus`
    /// already use, follows the link across that swap. With no live instance
    /// (between a drop and the reconnect, or after the link is gone) it is the
    /// last one the fleet held for that peripheral, disconnected: the versions
    /// it last heard, not the ones the screen was opened with. After a rocket
    /// update the phone may drop once the check has read the new versions, and
    /// the Device card read the pre-update ones under a green "Board updated"
    /// (2026-12-20).
    func liveDevice(for device: BLEDevice) -> BLEDevice {
        guard let id = device.peripheralID else { return device }
        return devices.first { $0.peripheralID == id } ?? lastInstances[id] ?? device
    }

    /// Convenience: the active device, or nil.
    var activeDevice: BLEDevice? {
        guard let id = activeDeviceID else { return devices.first }
        return devices.first { $0.peripheralID == id }
    }

    /// All remote rockets seen via connected base stations.
    var remoteRockets: [RemoteRocket] {
        devices.flatMap { $0.remoteRockets }
    }

    /// True if any device is connected.
    var isConnected: Bool {
        !devices.isEmpty
    }

    /// The dashboard is up: a board is connected, or one dropped and its last
    /// values are there until the flier closes the page.
    var showsDashboard: Bool { isConnected || !lostLinks.isEmpty }

    func lostLink(of device: BLEDevice?) -> LostLink? {
        lostLinks.first { $0.device === device }
    }

    var heldDevice: BLEDevice? { lostLinks.first { $0.id == heldLinkID }?.device }

    /// The base station of the page: `foregroundBaseStation`, or the one whose
    /// link dropped. Only to show it: commands and voice go by the former.
    var shownBaseStation: BLEDevice? {
        if let held = heldDevice, held.isBaseStation { return held }
        return foregroundBaseStation ?? lostLinks.last { $0.device.isBaseStation }?.device
    }

    // MARK: - Rocket roster (#390)

    /// Connected base-station links.
    var baseStations: [BLEDevice] {
        devices.filter { $0.isBaseStation && $0.isConnected }
    }

    /// #2210: the connected base station whose log of a rocket's flight is
    /// downloaded with the flight. One set to another network cannot have
    /// heard the rocket. Of several, the one on screen.
    func baseStation(hearing rocket: BLEDevice) -> BLEDevice? {
        guard !rocket.isBaseStation else { return nil }
        let fits = baseStations.filter {
            $0.networkID == 0 || rocket.networkID == 0 || $0.networkID == rocket.networkID
        }
        return fits.first { $0.peripheralID == foregroundBaseStation?.peripheralID } ?? fits.first
    }

    /// The base station whose pair is on screen: the user's explicit pick
    /// while that BS is still connected, else the first connected BS.
    var foregroundBaseStation: BLEDevice? {
        if let id = foregroundBSID,
           let bs = baseStations.first(where: { $0.peripheralID == id }) {
            return bs
        }
        return baseStations.first
    }

    /// #390: the link the map draws and the landing predictor listens to — the
    /// foreground base station when one is connected, since it is the session's
    /// infrastructure and outlasts a rocket's own link at launch, else the
    /// active link.  When that drops with the page still on it, or with
    /// nothing else connected, it stays: the map keeps its last fix, and the
    /// predictor its prediction.  Files and Settings are `barDevice`'s.
    var mapDevice: BLEDevice? {
        if let held = heldDevice, held.isBaseStation { return held }
        return foregroundBaseStation ?? activeDevice ?? heldDevice ?? lostLinks.last?.device
    }

    /// Every rocket currently known, merged across links (#390).
    var rockets: [RocketSubject] {
        RocketRoster.build(devices: devices, lost: lostLinks, knownDevices: knownDevices)
    }

    /// The roster minus rockets the user hid — what the dashboard shows.
    var displayedRockets: [RocketSubject] {
        rockets.filter { subject in
            guard let key = subject.key else { return true }  // identifying…
            return !hiddenRocketKeys.contains(key)
        }
    }

    /// The roster the dashboard is about: rockets the foreground base station
    /// carries, plus anything directly connected (an explicit user action
    /// always shows), plus identifying links.
    var scopedRockets: [RocketSubject] {
        let foreground = shownBaseStation
        return rockets.filter { subject in
            if subject.direct != nil || subject.lost != nil { return true }
            guard let fg = foreground else { return false }
            return subject.relays.contains { $0.baseStation === fg }
        }
    }

    /// `scopedRockets` minus the ones the user hid — one row each on the
    /// dashboard.  The one whose cards are on screen always has its row.  The
    /// map takes `scopedRockets`: a hidden rocket keeps its pin.
    var dashboardRockets: [RocketSubject] {
        let shown = shownRocket?.id
        return scopedRockets.filter { subject in
            guard let key = subject.key, subject.id != shown else { return true }
            return !hiddenRocketKeys.contains(key)
        }
    }

    /// Rocket IDs taken on `networkID` by anything but `unitID`: the
    /// registry's records plus every rocket the fleet hears right now (a rocket
    /// only ever seen through a base station has no registry record).
    func rocketIDsInUse(networkID: UInt8, excludingUnitID unitID: String) -> Set<UInt8> {
        var taken = knownDevices.rocketIDsInUse(networkID: networkID, excluding: unitID)
        for subject in rockets {
            guard let key = subject.key, key.networkID == networkID else { continue }
            // The board being set up, heard directly (and merged with its own
            // relay under the same key), is not "someone else".
            if let direct = subject.direct, direct.unitID == unitID { continue }
            taken.insert(key.rocketID)
        }
        return taken
    }

    /// Record a base station's sticky auto-focus (first rocket heard) so it
    /// survives that BLEDevice being recreated on reconnect. Never
    /// overwrites an existing choice — that's the point of stickiness.
    /// Pushes the pin to the BS too: its own auto pick is the same
    /// first-heard rocket, but pinning makes the agreement explicit and
    /// disables the BS-side silent fallback while the app is attached.
    func noteAutoFocus(baseStation: BLEDevice, rocketID: UInt8) {
        guard let pid = baseStation.peripheral?.identifier else { return }
        if bsFocus[pid] == nil {
            bsFocus[pid] = rocketID
            baseStation.sendSetFocusRocket(rocketID)
        }
    }

    /// User-driven focus switch for one base station. Re-pins the device's
    /// mirrored stream immediately (cached telemetry + latched fix) so the
    /// dashboard doesn't wait for the next frame, and pushes the pin to the
    /// BS (cmd 45) so hop-follow / stale re-push / uplink targeting move
    /// with it.
    func setFocus(baseStation: BLEDevice, rocketID: UInt8) {
        if let pid = baseStation.peripheral?.identifier {
            bsFocus[pid] = rocketID
        }
        baseStation.focusRocketID = rocketID
        // A deliberate choice — by the user or by the staleness heal — earns a
        // fresh grace window, so the newly pinned rocket cannot be re-healed
        // away before it has had a chance to transmit.
        baseStation.focusPinGraceUntil =
            Date().addingTimeInterval(BLEDevice.focusPinGraceInterval)
        if let remote = baseStation.remoteRockets.first(where: { $0.rocketID == rocketID }) {
            baseStation.telemetry = remote.telemetry
        }
        let key = RocketKey(networkID: baseStation.networkID, rocketID: rocketID)
        baseStation.lastValidRocketFix = lastValidRocketFixes[key]
        baseStation.refreshFocusedRelayFreshness()
        baseStation.sendSetFocusRocket(rocketID)
    }

    // MARK: - Private state

    /// nil until the phone may be asked about Bluetooth: making it asks.
    private var centralManager: CBCentralManager?
    /// Scan or Add was tapped before that, and goes on once Bluetooth is
    /// allowed: whether it was Add (`userInitiatedScan`).
    private var scanOnceAllowed: Bool?
    /// Bluetooth was just allowed, after that tap.
    var onBluetoothAllowed: (() -> Void)?
    private let serviceUUID = CBUUID(string: "4fafc201-1fb5-459e-8fcc-c5c9c331914b")

    // Reconnection state
    //
    // Owner's rule (2026-12-04): a link that drops stays down until the user
    // connects to it again by hand. With one board on a good link and another
    // on an intermittent one, the automatic reconnect kept reviving the flaky
    // board, which was confusing. So an unexpected drop no longer starts a
    // reconnect, and no scan or parked connect brings the board back.
    //
    // Two exceptions, both with an end (owner, 2026-12-28, `LinkLoss`): the
    // restart that a confirmed Power Off causes, and the base station on the
    // dashboard. Those are pending connects (`look(for:until:)`), as is what
    // the Reconnect button starts.
    //
    // And one deliberate flow: a firmware update of the board's
    // own computer reboots it, and the update waits up to 60 s for the board to
    // come back to confirm the new version (OTASession, step 7/8). That drop,
    // and only while the update is still waiting, takes the reboot reconnect
    // below.

    /// Whether a firmware update is waiting for the board on this link to come
    /// back from its reboot (`OTASession.awaitsRebootReconnect`). Re-asked at
    /// every attempt, so the reconnect stops once the update ends. A seam so
    /// the tests can say so without running an update; init points it at
    /// `otaSessions`.
    var rebootReconnectExpected: (UUID) -> Bool = { _ in false }

    /// #1087: PER-PERIPHERAL attempt counts for the reboot reconnect. One
    /// fleet-wide counter meant `didConnect` on any device zeroed it for all
    /// of them. Present only while a reboot reconnect is running.
    private var reconnectAttempts: [UUID: Int] = [:]
    /// #1087: the timeout CoreBluetooth does not have. Without it an attempt
    /// never resolves and the next one never comes.
    private var reconnectWatchdogs: [UUID: Timer] = [:]
    private let connectAttemptTimeout: TimeInterval = 12
    private let maxReconnectAttempts = 8
    /// Peripherals the USER asked to disconnect, awaiting their
    /// didDisconnectPeripheral callback (#836 item 8).
    ///
    /// This was a single fleet-wide Bool. disconnectAll() set it once and then
    /// cancelled every connection in a loop, but the FIRST didDisconnect
    /// consumed it — so with a base station and a rocket both up (an
    /// explicitly supported pairing), the second device fell through to the
    /// automatic-reconnect ladder and came back ~1 s later, to a board the
    /// user had just disconnected from: the syncer would attach to it and send
    /// what it is owed, pyro included.
    ///
    /// Per-peripheral, so each cancel is matched by exactly the callback it
    /// caused. It also fixes a second-order leak of the old Bool: disconnect()
    /// set it even when the device had no peripheral, and with no callback
    /// coming nothing ever cleared it — poisoning the next UNRELATED dropout
    /// into looking user-initiated.
    ///
    /// Since unexpected drops stopped reconnecting, a user disconnect and a
    /// drop differ only in the status line and in the scan list being cleared.
    /// The ledger still decides that, and it keeps a user disconnect from ever
    /// taking the reboot reconnect.
    /// Not private: a test has no peripheral to disconnect.
    var userInitiatedDisconnects = UserDisconnectLedger()
    // #571: ALL peripherals handed back by CoreBluetooth state restoration —
    // a BS + direct-rocket session restores two, and keeping only .first
    // silently lost the second (it never reappeared because the restored
    // link's isConnected suppressed the scan trigger).
    private var restoredPeripherals: [CBPeripheral] = []

    // Strong references to peripherals while a connection is in flight (#173).
    // CBCentralManager only retains peripherals weakly, so without our own
    // strong reference the CBPeripheral can be deallocated mid-connect (e.g.
    // when `discoveredDevices` is mutated), and CoreBluetooth cancels with
    // "API MISUSE: Cancelling connection for unused peripheral … Did you
    // forget to keep a reference to it?".  Held from connect() until the
    // connection resolves (didConnect / didFailToConnect / didDisconnect).
    private var connectingPeripherals: [UUID: CBPeripheral] = [:]

    /// What the boards' last connections left open of their settings. Every
    /// connection has a BLEDevice of its own; the board and what waits in its
    /// memory stay the same.
    private let leftOpenSettings = LeftOpenSettings()

    // #390: fleet-level views (roster, pinned rows) derive from state that
    // lives on child objects (device.remoteRockets, identity readbacks).
    // BLEFleet doesn't otherwise republish when a child mutates, so forward
    // each device's objectWillChange while it is connected.
    private var deviceObservers: [UUID: AnyCancellable] = [:]

    /// The same for the registry: what a pre-flight checklist says goes by what
    /// My Devices has of a board (its name, its ID, what kind it is).
    private var registryObserver: AnyCancellable?

    /// Wire a freshly connected device into the fleet: back-reference, what
    /// the board's last connection left open, focus re-seed (sticky across the
    /// BLEDevice recreation on reconnect), and child-change forwarding for
    /// roster-derived views.
    private func adopt(_ device: BLEDevice, peripheralID: UUID) {
        device.fleet = self
        device.leftOpenSettings = leftOpenSettings
        // #547: seed the type from the known-device registry before the
        // config_identity readback — renamed devices carry no TR- prefix
        // and can mis-parse via the legacy substring check.
        seedTypeFromRegistry(device, peripheralID: peripheralID)
        if let focus = bsFocus[peripheralID] {
            device.focusRocketID = focus
            // Arm the same grace window the first-latch path uses. Without it
            // the re-seeded pin is immediately eligible for the staleness check
            // in BLEDevice, whose roster is empty at this instant — so the
            // first rocket heard after every reconnect would steal focus.
            device.focusPinGraceUntil =
                Date().addingTimeInterval(BLEDevice.focusPinGraceInterval)
        }
        deviceObservers[peripheralID] = device.objectWillChange
            .sink { [weak self] _ in self?.objectWillChange.send() }
    }

    // MARK: - Voice routing (#829's iOS twin)

    /// The flight announcer, or nil when the dashboard hasn't handed one over.
    /// The dashboard OWNS it (an `@StateObject` on the root view); routing it
    /// onto a link lives HERE, at fleet scope, because it has to keep working
    /// while nothing is on screen.
    ///
    /// It used to be assigned from `DashboardView`'s `.onChange(of:)` handlers
    /// — the same shape #829 had to take out of Android's Compose starter, and
    /// wrong for the same reason.  Every reconnect builds a NEW `BLEDevice`
    /// whose `flightAnnouncer` starts nil, and SwiftUI does not run a stopped
    /// view's `onChange`.  So a link drop while the operator was in another app
    /// (filming the launch) left the announcer pointing at a dead object, and
    /// it never recovered: by the time the app came back the reconnect ladder
    /// had refilled `devices`, so the value read the same as it had before and
    /// the `onChange` never fired either.  Silence for the rest of the flight,
    /// with the toolbar speaker icon still green — it reports audio-session
    /// health, and the session was fine.  Nothing was wrong except the wire.
    var flightAnnouncer: (any TelemetryAnnouncer)? {
        didSet {
            flightAnnouncer?.recovery = { [weak self] in self?.voiceRecovery }
            flightAnnouncer?.voiceRocket = { [weak self] in self?.alerts.voiceRocket() }
            flightAnnouncer?.hasBaseStation = { [weak self] in self?.voiceDevice != nil }
            routeDeviceBindings()
        }
    }

    /// Where the settings syncer attaches, called with nil when no direct
    /// rocket link exists.  A closure rather than the syncer itself so the BLE
    /// layer stays free of settings-layer types — and so the routing is
    /// testable without building a real syncer and store.
    ///
    /// Same story as `flightAnnouncer`: this used to be decided inside
    /// `DashboardView.attachActiveDevice()`, so a reconnect while the app was
    /// backgrounded left the syncer bound to a dead BLEDevice.  Lower stakes
    /// than the voice bug — an unsynced rocket says that it is one
    /// (`ActiveRocketSyncer.state(of:)`) — but the same defect, and #375
    /// exists precisely because silent non-sync is how an unsynced rocket
    /// reached the pad.
    var onDirectRocketChange: ((BLEDevice?) -> Void)? {
        didSet { routeProfileSync() }
    }

    /// The flight computer whose settings are synced.  Of those connected
    /// directly it is the active device, else the one it was, else the one
    /// connected first.  nil when there is none: settings only go over a
    /// direct link.
    var directRocket: BLEDevice? {
        let connected = devices.filter { $0.isConnected && $0.deviceType == .rocket }
        return [activeDevice, boundRocket].compactMap { $0 }.first { device in connected.contains { $0 === device } }
            ?? connected.first
    }

    /// The one handed to `onDirectRocketChange` last.
    private weak var boundRocket: BLEDevice?

    /// The settings or the tools of `device` are opened: it is the active
    /// device now, so its settings are the ones synced.  Not a base station:
    /// it takes none, and the toolbar is its own while it is connected.
    func makeActive(_ device: BLEDevice) {
        guard device.isConnected, device.deviceType == .rocket, let id = device.peripheralID,
              activeDeviceID != id else { return }
        activeDeviceID = id
    }

    /// The link of the board whose settings or tools are open, or that speaks
    /// for the rocket whose checklist is; nil with none.  Settings and tools
    /// stay open while a firmware update restarts the board.
    var openedLink: UUID? {
        didSet {
            if let openedLink, let device = device(forLink: openedLink) { makeActive(device) }
        }
    }

    /// The boards to ask about setting them up, the first in front: never set
    /// up on this phone, and not asked about on this connection.  The flight
    /// computer whose settings are synced comes before the active device: with
    /// a base station active it is the one connected beside it.
    var boardsToSetUp: [BLEDevice] {
        [directRocket, activeDevice].compactMap { $0 }
            .filter { !knownDevices.isProvisioned($0.unitID) && !$0.asked.contains(.setUp) }
    }

    /// The link that a flight is called out from: the foreground base station,
    /// and only ever a base station.  It speaks one rocket, `voiceRocketKey`,
    /// so callouts never interleave two rockets.
    ///
    /// A direct rocket link used to win here (full frame rate), with the base
    /// station as the fallback.  But a direct link always leaves range at
    /// launch, so on every flight with the rocket paired on the pad voice sat
    /// on a link that was already gone until the drop was noticed, then moved
    /// to the base station mid-boost — and moved back whenever the rocket
    /// briefly reconnected.  Whether the callouts followed the rocket or the
    /// base station depended on whether the rocket happened to be paired.
    /// With no base station connected no real flight is called out; a simulated
    /// one is, from `calloutLink`.
    var voiceDevice: BLEDevice? { foregroundBaseStation }

    /// The link that holds the announcer: `voiceDevice`, or with no base station
    /// connected the direct rocket, for its simulated flights and nothing else
    /// (`BLEDevice.callOutSimulatedFlight`). A simulated flight stays on the
    /// bench, so the link does not leave it (user, 2026-12-30: a simulated
    /// flight on Bluetooth alone was silent, with the voice on).
    var calloutLink: BLEDevice? { voiceDevice ?? directRocket }

    /// The rocket the callouts follow: the computer the dashboard is showing,
    /// usually the followed one (`VoiceRocketPolicy`). Its pinned row
    /// has a speaker.
    var voiceRocketKey: RocketKey? {
        if let bs = voiceDevice {
            return bs.voiceRocketID.map { RocketKey(networkID: bs.networkID, rocketID: $0) }
        }
        guard let rocket = directRocket, rocket.telemetry.sim_active else { return nil }
        return RocketKey(networkID: rocket.networkID, rocketID: rocket.rocketID)
    }

    /// The in-flight landing predictor (#156) — one for the app, here beside
    /// the links, as Android's `AppContainer` holds its own.  #1939: it was the
    /// map screen's `@StateObject`, so it predicted only while the map was
    /// open and lost the prediction and the pad winds whenever the flyer went
    /// back to the dashboard.  The fleet routes it (`routeLandingPredictor`);
    /// the map only reads it.  Not `@Published`: it republishes at telemetry
    /// rate, and only the map should redraw for that.
    let landingPredictor = LandingPredictor()

    /// The last three flights' landing information, on disk, for a flyer
    /// whose app closed before they reached the rocket (`LandingLog`).  Fed
    /// every rocket frame (`noteRocketFrame`) and the predictor's output
    /// (`noteLandingPrediction`).  Not `@Published`, like the predictor.
    let landingLog: LandingLog

    /// The rocket the predictor's link carries: a base station's followed
    /// rocket, or a direct link's own.  nil for the virtual rocket.
    var landingPredictorRocketKey: RocketKey? {
        guard let d = landingPredictor.device,
              d.peripheralID != VirtualRocketDriver.peripheralID else { return nil }
        if d.isBaseStation {
            return d.focusRocketID.map { RocketKey(networkID: d.networkID, rocketID: $0) }
        }
        return d.rocketID > 0 ? RocketKey(networkID: d.networkID, rocketID: d.rocketID) : nil
    }

    private func noteLandingPrediction(_ p: LandingPrediction, from frame: TelemetryData) {
        guard let key = landingPredictorRocketKey else { return }
        landingLog.notePrediction(p, from: frame, key: key)
    }

    /// Re-run every binding the fleet owns.  Idempotent and cheap — safe to
    /// call from any state change, and called from several deliberately
    /// overlapping ones.
    func routeDeviceBindings() {
        routeAnnouncer()
        routeProfileSync()
        routeLandingPredictor()
    }

    /// Point the landing predictor at the link the map draws
    /// (`mapDevice`), whether or not the map is on screen; with no link,
    /// unsubscribe and keep the pin and the winds.  `attach` is a no-op for
    /// the link it already follows and resets only for another device.
    func routeLandingPredictor() {
        if let device = mapDevice {
            landingPredictor.attach(device: device)
        } else {
            landingPredictor.detach()
        }
    }

    /// Point the announcer at `calloutLink` and clear it everywhere else.
    func routeAnnouncer() {
        let link = calloutLink
        for device in devices where device !== link {
            device.flightAnnouncer = nil
        }
        link?.flightAnnouncer = flightAnnouncer
        recordLinksForAudio(voice: voiceDevice)
    }

    /// The audio record (#2052), set by the dashboard with the announcer.
    /// Nil in tests, so they write nothing.
    var audioEvents: AudioEventLog?
    private var lastAudioLinks: String?

    /// One line in the audio record whenever the link the callouts follow,
    /// the link on screen, or the number of links changes, so a speaker
    /// icon that turned orange can be set beside a switch of device.
    private func recordLinksForAudio(voice: BLEDevice?) {
        guard let audioEvents else { return }
        let links = "callouts follow \(voice?.displayName ?? "no base station"); "
            + "on screen \(mapDevice?.displayName ?? "nothing"); "
            + "\(devices.count) linked"
        guard links != lastAudioLinks else { return }
        lastAudioLinks = links
        audioEvents.record("links: \(links)")
    }

    /// Hand the current direct rocket — or nil — to whoever is binding.
    /// Not de-duplicated: `ActiveRocketSyncer.attach` is documented idempotent
    /// for the same device+store pair and deliberately falls through to a full
    /// re-attach for a new object, which is exactly the reconnect case.
    func routeProfileSync() {
        let rocket = directRocket
        boundRocket = rocket
        onDirectRocketChange?(rocket)
    }

    /// Re-route on the fleet-level changes that can move the voice device or
    /// the map's link (`activeDeviceID`, for the landing predictor).
    /// `@Published` fires in `willSet`, so this hops to the next main-queue
    /// turn: reading `devices` synchronously here would see the roster as it
    /// was BEFORE the connect or disconnect that woke us.
    ///
    /// The per-device transitions (`isConnected`, `deviceType` resolving after
    /// the identity readback) come in synchronously through `BLEDevice`'s own
    /// `didSet`s instead, so a base station's disconnect or reconnect edge
    /// moves voice without any delay.
    private func startBindingRouting() {
        Publishers.Merge3(
            $devices.map { _ in () },
            $foregroundBSID.map { _ in () },
            $activeDeviceID.map { _ in () }
        )
        .receive(on: DispatchQueue.main)
        .sink { [weak self] in self?.routeDeviceBindings() }
        .store(in: &bindingRouting)
    }

    private var bindingRouting = Set<AnyCancellable>()

    // MARK: - Init

    /// `knownDevices` is a seam for tests, which must not write the real
    /// registry (UserDefaults.standard); the app uses the default.  So is
    /// `landingLog`: without one a fleet keeps its saved landings in memory,
    /// and only the app's (`init()`) writes the file in Application Support.
    /// So are the owner codes, which the app keeps in the Keychain, and whether
    /// the phone was ever asked about Bluetooth.
    init(knownDevices: KnownDeviceStore, landingLog: LandingLog? = nil, owners: OwnerCodeStore? = nil,
         isBluetoothAsked: Bool = CBCentralManager.authorization != .notDetermined) {
        self.knownDevices = knownDevices
        self.owners = owners ?? OwnerCodeStore(storage: MemoryOwnerCodes())
        self.landingLog = landingLog ?? LandingLog(fileURL: nil)
        super.init()
        registryObserver = knownDevices.objectWillChange
            .sink { [weak self] _ in self?.objectWillChange.send() }
        // The rocket the frame names, which need not be the active one.
        landingPredictor.settings = { [weak self] frame, device in
            self?.settings(ofBoard: UInt8(clamping: frame.source_rocket_id ?? 0), on: device)
        }
        // Called inside the predictor's frame handling, so the key is read
        // while its link is still the one it predicted for.
        landingPredictor.onPrediction = { [weak self] p, frame in
            self?.noteLandingPrediction(p, from: frame)
        }
        self.landingLog.nameFor = { [weak self] key in
            self?.rockets.first { $0.key.map { LandingLog.sameRocket($0, key) } ?? false }?.givenName
        }
        rebootReconnectExpected = { [weak self] id in
            self?.otaSessions[id]?.awaitsRebootReconnect ?? false
        }
        requestLink = { [weak self] device in
            guard let self, let peripheral = device.peripheral else { return }
            // Retained as any other connect (#173).
            self.connectingPeripherals[peripheral.identifier] = peripheral
            // Off: asked again once it is on (centralManagerDidUpdateState).
            if self.centralManager?.state == .poweredOn { self.centralManager?.connect(peripheral, options: nil) }
        }
        cancelLink = { [weak self] device in
            guard let self, let peripheral = device.peripheral, self.centralManager?.state == .poweredOn else { return }
            self.centralManager?.cancelPeripheralConnection(peripheral)
        }
        // At once when it was: iOS hands back the links it kept.
        if isBluetoothAsked { startBluetooth() } else { bluetoothAvailability = .notAsked }
        startBindingRouting()
    }

    private func startBluetooth() {
        centralManager = CBCentralManager(
            delegate: self,
            queue: nil,
            options: [CBCentralManagerOptionRestoreIdentifierKey: "TinkerRocketBLE"]
        )
    }

    override convenience init() {
        self.init(knownDevices: KnownDeviceStore(), landingLog: LandingLog(), owners: .shared)
        lookLimitStore = .standard
    }

    // MARK: - Boards whose link dropped

    /// The clock of the limits below: the wall's, which goes on while the app
    /// sleeps. A seam for the tests.
    var nowProvider: () -> Date = { Date() }

    /// Asks iOS for the link of a dropped board. It has no timeout and holds
    /// while the app sleeps. A seam, with the next: a CBPeripheral cannot be
    /// built in a test.
    var requestLink: (BLEDevice) -> Void = { _ in }
    /// Takes that back, or ends a link that came too late.
    var cancelLink: (BLEDevice) -> Void = { _ in }

    /// When each base station dropped lately (`LinkLoss.looksFor`).
    private var baseStationDrops: [UUID: [Date]] = [:]
    private var lookTimers: [UUID: Timer] = [:]

    /// The limits on disk, by peripheral: iOS may close the app while it
    /// sleeps, keep the pending connect, and start the app again with the link.
    /// nil in tests, which must not write the app's own defaults.
    private var lookLimitStore: UserDefaults?
    private static let lookLimitsKey = "bleLookingUntil"
    private var lookLimits: [String: Double] {
        get { lookLimitStore?.dictionary(forKey: Self.lookLimitsKey) as? [String: Double] ?? [:] }
        set { lookLimitStore?.set(newValue, forKey: Self.lookLimitsKey) }
    }

    /// Reconnect was tapped: look for the board until it connects or the flier
    /// stops it.
    func look(for id: UUID) { look(for: id, until: nil) }

    private func look(for id: UUID, until limit: Date?) {
        guard let i = lostLinks.firstIndex(where: { $0.id == id }) else { return }
        endLookTimer(id)
        lostLinks[i].looking = limit.map(LostLink.Looking.until) ?? .untilFound
        if let limit {
            lookLimits[id.uuidString] = limit.timeIntervalSince1970
            lookTimers[id] = Timer.scheduledTimer(withTimeInterval: limit.timeIntervalSince(nowProvider()),
                                                  repeats: false) { [weak self] _ in
                // The phone's clock may have been set back in between.
                self?.endOverdueLooks(at: max(limit, self?.nowProvider() ?? limit))
            }
        }
        requestLink(lostLinks[i].device)
    }

    /// At a limit, and when the app wakes up past one.
    func endOverdueLooks(at now: Date) {
        for link in lostLinks where link.isLooking && link.isTooLate(at: now) { stopLooking(for: link.id) }
    }

    func stopLooking(for id: UUID) {
        guard let i = lostLinks.firstIndex(where: { $0.id == id }), lostLinks[i].isLooking else { return }
        endLookTimer(id)
        lostLinks[i].looking = .ended
        connectingPeripherals[id] = nil
        cancelLink(lostLinks[i].device)
    }

    private func endLookTimer(_ id: UUID) {
        lookTimers.removeValue(forKey: id)?.invalidate()
        if lookLimits[id.uuidString] != nil { lookLimits[id.uuidString] = nil }
    }

    /// The flier is done with it: nothing looks for it or shows it any more.
    func forget(_ id: UUID) {
        stopLooking(for: id)
        lostLinks.removeAll { $0.id == id }
        if heldLinkID == id { heldLinkID = nil }
    }

    func forgetLostLinks() { lostLinks.map(\.id).forEach(forget) }

    /// A dropped rocket that a base station took over, and nobody looks for:
    /// its old values are not to come back when that base station goes too.
    private func forgetTakenOver() {
        let shown = rockets.compactMap(\.lost)
        for link in lostLinks where !link.device.isBaseStation && !link.isLooking
            && !shown.contains(where: { $0 === link.device }) { forget(link.id) }
    }

    /// The link of `device` dropped by itself: the dashboard keeps it, and the
    /// app looks for it where `LinkLoss` says so.
    private func keep(_ device: BLEDevice, link id: UUID, at now: Date, wasOnScreen: Bool, wasBaseOfPage: Bool,
                      wasPoweringOff: Bool) {
        lostLinks.removeAll { $0.id == id }
        lostLinks.append(LostLink(id: id, device: device, droppedAt: now, poweringOff: wasPoweringOff))
        let isBase = device.isBaseStation
        // A base station still hears that rocket, which goes on from there.
        guard isBase || wasPoweringOff || rockets.contains(where: { $0.lost === device }) else {
            lostLinks.removeLast()
            return
        }
        // A rocket leaves the page to a board that is still connected, as it
        // always has; its own row stays. Not when the flier has just asked it to
        // power off, and a base station's page is the flight.
        if wasOnScreen, isBase || wasPoweringOff || devices.isEmpty { heldLinkID = id }

        let earlier = (baseStationDrops[id] ?? []).map { now.timeIntervalSince($0) }
        if isBase {
            baseStationDrops[id] = (baseStationDrops[id] ?? [])
                .filter { now.timeIntervalSince($0) < LinkLoss.dropsWithinSec } + [now]
        }
        if let sec = LinkLoss.looksFor(isBaseStation: isBase, onDashboard: wasBaseOfPage,
                                       poweringOff: wasPoweringOff && !device.comesBackFromPowerOff,
                                       earlierDrops: earlier) {
            look(for: id, until: now.addingTimeInterval(sec))
        }
    }

    // MARK: - Scanning

    func startScanning(userInitiated: Bool = false) {
        guard let centralManager else {
            // The first one: the phone asks about Bluetooth.
            scanOnceAllowed = userInitiated
            return startBluetooth()
        }
        guard centralManager.state == .poweredOn else {
            // #1413: say which way it is not ready. The callers that gate on
            // bluetoothAvailability.canScan never reach this, but the
            // automatic paths (scan-on-disconnect, session restore) do.
            bluetoothAvailability = BluetoothAvailability(centralManager.state)
            statusMessage = bluetoothAvailability == .unknown
                ? "Bluetooth not ready" : bluetoothAvailability.headline
            return
        }
        owners.reload()   // one may have come from the user's other phone
        discoveredDevices = []
        statusMessage = "Scanning..."
        isScanning = true
        userInitiatedScan = userInitiated  // #394: only the "Add" button drives the sheet
        centralManager.scanForPeripherals(withServices: [serviceUUID], options: nil)

        DispatchQueue.main.asyncAfter(deadline: .now() + 15) { [weak self] in
            if self?.isScanning == true {
                self?.stopScanning()
                if self?.devices.isEmpty == true {
                    if self?.discoveredDevices.isEmpty == true {
                        self?.statusMessage = "No devices found"
                    } else {
                        self?.statusMessage = "Scan complete"
                    }
                }
            }
        }
    }

    func stopScanning() {
        centralManager?.stopScan()
        // Stopped before it found anything: the status line must not go on
        // saying that it scans.
        if isScanning, discoveredDevices.isEmpty, devices.isEmpty { statusMessage = "Not connected" }
        isScanning = false
        userInitiatedScan = false  // #394
    }

    // MARK: - Connection

    func connect(to device: DiscoveredDevice) { connect(device.peripheral, name: device.name) }

    /// The board of an owner code that was entered, or of "Make It Mine". iOS
    /// knows its peripheral: it was in a scan.
    func connect(link id: UUID, name: String) {
        guard let peripheral = discoveredDevices.first(where: { $0.id == id })?.peripheral
                ?? centralManager?.retrievePeripherals(withIdentifiers: [id]).first else {
            statusMessage = "Connection failed"
            takeBackEnded(id)
            return
        }
        connect(peripheral, name: name)
    }

    private func connect(_ peripheral: CBPeripheral, name: String) {
        stopWatching()
        stopScanning()
        statusMessage = "Connecting to \(name)..."
        // Retain the peripheral for the duration of the connect (#173).
        connectingPeripherals[peripheral.identifier] = peripheral
        // By hand, so whatever the app was doing about it is over.
        if let i = lostLinks.firstIndex(where: { $0.id == peripheral.identifier }) {
            endLookTimer(peripheral.identifier)
            lostLinks[i].looking = .untilFound
        }
        centralManager?.connect(peripheral, options: nil)
    }

    /// What one board broadcasts, for as long as it is asked: whether it can be
    /// taken back changes while the page is up.
    func watch(_ id: UUID) {
        stopScanning()
        watchedLink = id
        watched = nil
        guard centralManager?.state == .poweredOn else { return }
        centralManager?.scanForPeripherals(withServices: [serviceUUID],
                                          options: [CBCentralManagerScanOptionAllowDuplicatesKey: true])
    }

    func stopWatching() {
        guard watchedLink != nil else { return }
        watchedLink = nil
        watched = nil
        if !isScanning { centralManager?.stopScan() }
    }

    func disconnect(_ device: BLEDevice) {
        // It dropped by itself while the flier was asked.
        if let lost = lostLink(of: device) { return forget(lost.id) }
        // Virtual rocket: no peripheral, no CoreBluetooth teardown — stop
        // the driver and remove directly (the didDisconnect path can never
        // fire for it).
        if device === virtualDriver?.device {
            virtualDriver?.stop()
            virtualDriver = nil
            device.onDisconnect()
            devices.removeAll { $0 === device }
            deviceObservers[VirtualRocketDriver.peripheralID] = nil
            return
        }
        if let peripheral = device.peripheral {
            userInitiatedDisconnects.mark(peripheral.identifier)
            centralManager?.cancelPeripheralConnection(peripheral)
        }
    }

    /// Disconnect all devices, and be done with those that dropped.
    func disconnectAll() {
        forgetLostLinks()
        if let v = virtualDriver {
            v.stop()
            v.device.onDisconnect()
            devices.removeAll { $0 === v.device }
            deviceObservers[VirtualRocketDriver.peripheralID] = nil
            virtualDriver = nil
        }
        // Mark EVERY peripheral before cancelling any: each cancel is matched
        // by its own callback, so one shared flag could only ever cover one.
        for device in devices {
            if let peripheral = device.peripheral {
                userInitiatedDisconnects.mark(peripheral.identifier)
                centralManager?.cancelPeripheralConnection(peripheral)
            }
        }
    }

    // MARK: - Virtual Rocket (iOS twin of Android demo mode, 2026-07-30)

    private var virtualDriver: VirtualRocketDriver?

    /// True while the virtual rocket is in the fleet (the picker's button
    /// flips to a hint instead of stacking duplicates).
    var virtualRocketActive: Bool { virtualDriver != nil }

    /// Whether `device` is the virtual base station.  Its scripted flights
    /// look like any relayed rocket's (no sim flag), and its network and
    /// board IDs can match a real board's, so what it shows must never be
    /// kept as a real rocket's record (the pre-flight checklist asks).
    func isVirtualRocket(_ device: BLEDevice) -> Bool {
        device === virtualDriver?.device
    }

    /// Add the virtual base station + its scripted rocket to the fleet.
    /// Idempotent; runs entirely without CoreBluetooth (works in the
    /// Simulator, on the couch, in a talk).
    func startVirtualRocket() {
        guard virtualDriver == nil else { return }
        let driver = VirtualRocketDriver()
        virtualDriver = driver
        // The same wiring a real link gets: without the fleet back-reference
        // the fix cache never fills (no map pins), focus never reaches
        // bsFocus, and roster views do not hear the device change.
        adopt(driver.device, peripheralID: VirtualRocketDriver.peripheralID)
        devices.append(driver.device)
        driver.start()
    }

    // MARK: - Device lookup

    private func device(for peripheral: CBPeripheral) -> BLEDevice? {
        device(forLink: peripheral.identifier)
    }

    private func device(forLink id: UUID) -> BLEDevice? {
        devices.first { $0.peripheralID == id }
    }

    /// Seed a just-created BLEDevice's type from what we already know,
    /// BEFORE the config_identity readback arrives.  Registry knowledge
    /// wins over BLEDevice.init's name parse (as in the scan list,
    /// BoardText.scanRow): the firmware advertises the raw user-set name, so a
    /// renamed device either parses .unknown or — worse — mis-parses via
    /// the legacy substring check (a rocket called "SUBSONIC" reads as a
    /// base station), and a wrong role at connect latches the settings
    /// syncer (#375).  Prefers the scan-time DiscoveredDevice identity:
    /// peripheral.name is iOS-cached and can be nil/stale after a
    /// re-flash, while the scan response carried the real name.  The
    /// readback's "dt" still overrides everything ~1 s later.
    private func seedTypeFromRegistry(_ device: BLEDevice, peripheralID: UUID) {
        let discovered = discoveredDevices.first { $0.id == peripheralID }
        let advertisedName = discovered?.name ?? device.connectedDeviceName
        if let known = discovered?.knownType
            ?? knownDevices.deviceType(forAdvertisedName: advertisedName) {
            device.deviceType = known
        }
    }

    // MARK: - Last-valid rocket fix cache (#140)

    /// Called by BLEDevice on every telemetry packet.  Updates the
    /// cached fix when the packet carries a usable GPS solution, and
    /// returns the resulting fix (new or pre-existing) so the caller
    /// can mirror it onto its own @Published property — including the
    /// hydrate-on-reconnect case where a brand-new BLEDevice's first
    /// packet has no GPS but a prior session cached one.
    @discardableResult
    func recordRocketFix(from telemetry: TelemetryData,
                         key: RocketKey) -> LastValidRocketFix? {
        let cached = lastValidRocketFixes[key]
        if let fresh = LastValidRocketFix.fromTelemetry(telemetry, rocketID: key.rocketID)?.keepingAltitude(of: cached) {
            // A repeat of an old packet: the direct link may have heard more since.
            if telemetry.data_status == .stale, let cached, cached.fixDate >= fresh.fixDate { return cached }
            lastValidRocketFixes[key] = fresh
            return fresh
        }
        // #2157, T05-S1: no usable position in this packet.  The base station
        // may remember one from before this phone was listening.
        if let kept = LastValidRocketFix.keptByBaseStation(telemetry, rocketID: key.rocketID),
           cached.map({ kept.fixDate.timeIntervalSince($0.fixDate) > LastValidRocketFix.keptFixMargin }) ?? true {
            lastValidRocketFixes[key] = kept
            return kept
        }
        return cached
    }
}

// MARK: - CBCentralManagerDelegate

extension BLEFleet: CBCentralManagerDelegate {

    func centralManager(_ central: CBCentralManager,
                       willRestoreState dict: [String: Any]) {
        // #571: keep EVERY restored peripheral, not just .first — a two-device
        // session (BS + direct rocket) restores both, and dropping one here
        // lost it for the whole relaunched session.
        if let peripherals = dict[CBCentralManagerRestoredStatePeripheralsKey] as? [CBPeripheral],
           !peripherals.isEmpty {
            print("[BLE] State restoration: holding \(peripherals.count) peripheral(s): "
                  + peripherals.map { $0.name ?? "unknown" }.joined(separator: ", "))
            restoredPeripherals = peripherals
        }
    }

    func centralManagerDidUpdateState(_ central: CBCentralManager) {
        bluetoothAvailability = BluetoothAvailability(central.state)
        if scanOnceAllowed != nil, CBCentralManager.authorization == .allowedAlways {
            onBluetoothAllowed?()
            onBluetoothAllowed = nil
        }
        switch central.state {
        case .poweredOn:
            statusMessage = "Bluetooth ready"
            // #571: resume every restored peripheral that is still connected.
            // Those links never dropped: iOS kept them up while the app was
            // relaunched, so resuming them is not a reconnect.
            var anyNotConnected = false
            for p in restoredPeripherals {
                guard p.state == .connected else {
                    // Restored but the link didn't survive. It stays down until
                    // the user connects (owner's rule): the scan below only
                    // lists it. A connect still pending from before the
                    // relaunch (an older build's parked reconnect, say) would
                    // bring it back on its own, so cancel that here.
                    if p.state == .connecting {
                        central.cancelPeripheralConnection(p)
                    }
                    anyNotConnected = true
                    continue
                }
                // The app had stopped looking for it by the time it came
                // (`lookLimits`).
                if let limit = lookLimits[p.identifier.uuidString], nowProvider().timeIntervalSince1970 > limit {
                    central.cancelPeripheralConnection(p)
                    anyNotConnected = true
                    continue
                }
                print("[BLE] Restored peripheral still connected — resuming \(p.name ?? "unknown")")
                let device = BLEDevice(peripheral: p, name: p.name ?? "Restored")
                // #290: mirror the didConnect path. Without the fleet backref,
                // fleet?.recordRocketFix() no-ops, so lastValidRocketFix never
                // populates and the map marker / direction arrow / landing anchor
                // stay blank for the whole restored session.
                adopt(device, peripheralID: p.identifier)
                device.onConnect()
                devices.append(device)
                if activeDeviceID == nil { activeDeviceID = p.identifier }
            }
            restoredPeripherals = []
            // Bluetooth was off and is back: what the app was looking for it
            // still is. Any other limit on disk was an earlier launch's.
            endOverdueLooks(at: nowProvider())
            let looking = Set(lostLinks.filter(\.isLooking).map(\.id.uuidString))
            lookLimits = lookLimits.filter { looking.contains($0.key) }
            for link in lostLinks where link.isLooking { requestLink(link.device) }
            // Scan when anything is missing: nothing restored at all, or a
            // restored link that didn't survive the relaunch. The scan only
            // fills the list; connecting is the user's tap. (When every
            // restored link resumed, behave as before — no scan while
            // connected.)
            if let userInitiated = scanOnceAllowed {
                scanOnceAllowed = nil
                startScanning(userInitiated: userInitiated)
            } else if !showsDashboard || anyNotConnected {
                startScanning()
            }
        default:
            // #1413: every non-ready state, with its headline and its advice
            // in one place. The strings are unchanged; what is new is that the
            // views can now see WHICH state it is.
            statusMessage = bluetoothAvailability.headline
        }
    }

    func centralManager(_ central: CBCentralManager,
                       didDiscover peripheral: CBPeripheral,
                       advertisementData: [String: Any],
                       rssi RSSI: NSNumber) {
        // peripheral.name is iOS-cached and is nil on a fresh-scan discovery
        // until iOS has connected at least once or otherwise persisted the
        // name (e.g. an active pair). After a firmware re-flash that wipes
        // bond state, the cache is invalidated and peripheral.name comes
        // back nil even though the device is advertising correctly — the
        // name lives in the scan-response payload, surfaced through
        // advertisementData[CBAdvertisementDataLocalNameKey]. Prefer that
        // when present so the prefix filter works on first discovery.
        let advertisedName = advertisementData[CBAdvertisementDataLocalNameKey] as? String
        let name = advertisedName ?? peripheral.name ?? "Unknown"
        let owner = OwnerBroadcast(advertisementData[CBAdvertisementDataManufacturerDataKey] as? Data)
        if let owner { owners.noteLink(peripheral.identifier, label: owner.hasOwner ? owner.label.hex : nil) }
        if watchedLink != nil {
            if watchedLink == peripheral.identifier, watched != owner { watched = owner }
            return
        }
        print("Discovered: \(name) RSSI: \(RSSI)")

        // No name filter here: the scan is already service-UUID-filtered
        // (scanForPeripherals(withServices:)), so anything delivered to this
        // callback IS a TinkerRocket board.  The old belt-and-suspenders
        // TR-*/Tinker name guard silently dropped every device renamed
        // through My Devices — the firmware advertises the raw user-set
        // unit name; only factory defaults carry the TR-R-/TR-B- prefix.

        if let idx = discoveredDevices.firstIndex(where: { $0.id == peripheral.identifier }) {
            discoveredDevices[idx].rssi = RSSI.intValue
            if let owner { discoveredDevices[idx].owner = owner }
            // Upgrade the name when a later report brings a real one. The
            // board carries its name in the SCAN RESPONSE — flags plus the
            // 128-bit service UUID leave only 8 characters of the 31-byte
            // primary payload, too few for a unit name — and iOS reports the
            // plain ADV_IND before the scan response merges into it, so a
            // peripheral's FIRST sighting routinely has no local name and
            // falls back to peripheral.name (the iOS-cached GAP name).
            // Latching that first value pinned the fallback in the row
            // forever, even once the real name arrived milliseconds later.
            // Only a genuinely advertised name upgrades (never the
            // peripheral.name fallback), so the row can't flap between the
            // two sources.
            if let advertisedName, advertisedName != discoveredDevices[idx].name {
                discoveredDevices[idx].name = advertisedName
                discoveredDevices[idx].knownType =
                    knownDevices.deviceType(forAdvertisedName: advertisedName)
            }
        } else {
            let device = DiscoveredDevice(
                id: peripheral.identifier,
                peripheral: peripheral,
                name: name,
                rssi: RSSI.intValue,
                // Renames happen through this app, so a renamed device's
                // advertised name matches its registry record — recover the
                // type the name prefix no longer carries.
                knownType: knownDevices.deviceType(forAdvertisedName: name),
                owner: owner
            )
            discoveredDevices.append(device)
        }
        statusMessage = "Found \(discoveredDevices.count) device\(discoveredDevices.count == 1 ? "" : "s")"
    }

    func centralManager(_ central: CBCentralManager,
                       didConnect peripheral: CBPeripheral) {
        let name = peripheral.name ?? "Unknown"
        print("Connected to \(name)")
        linkDidConnect(BLEDevice(peripheral: peripheral, name: name),
                       link: peripheral.identifier, name: name)
    }

    func centralManager(_ central: CBCentralManager,
                       didDisconnectPeripheral peripheral: CBPeripheral,
                       error: Error?) {
        let deviceName = device(for: peripheral)?.connectedDeviceName ?? peripheral.name ?? "Unknown"
        print("Disconnected from \(deviceName)")
        linkDidDrop(peripheral.identifier, name: deviceName) { [weak self] in
            self?.scheduleReconnect(peripheral)
        }
    }

    func centralManager(_ central: CBCentralManager,
                       didFailToConnect peripheral: CBPeripheral,
                       error: Error?) {
        print("Failed to connect: \(error?.localizedDescription ?? "Unknown error")")
        connectDidFail(peripheral.identifier) { [weak self] in
            self?.scheduleReconnect(peripheral)
        }
    }
}

// MARK: - Link events (the delegate's bodies, keyed by link identifier)
//
// A CBPeripheral can't be built in a test, so the decisions live here, keyed by
// the peripheral's identifier. The delegate passes the one thing that needs
// the real peripheral, the reboot reconnect, as a closure.

extension BLEFleet {

    /// A link came up: the user's own connect, a still-pending connect from
    /// before, or the reboot reconnect of a firmware update.
    func linkDidConnect(_ device: BLEDevice, link id: UUID, name: String) {
        let lost = lostLinks.first { $0.id == id }
        if let lost, lost.isTooLate(at: nowProvider()) {
            // iOS held the pending connect while the app slept.
            if lost.isLooking { stopLooking(for: id) } else { cancelLink(device) }
            return
        }
        // A reboot reconnect that landed is over; for any other connect this
        // clears nothing.
        endRebootReconnect(id)
        // The same board, by its peripheral: a renamed one's name does not say
        // which kind it is.
        if let lost, device.deviceType == .unknown { device.deviceType = lost.device.deviceType }
        // Connection resolved — the BLEDevice now owns the peripheral (#173).
        connectingPeripherals[id] = nil
        // Any pending user-disconnect marker for this peripheral is now stale:
        // it is connected again, so the NEXT disconnect is a drop (#836 item 8).
        userInitiatedDisconnects.forget(id)

        adopt(device, peripheralID: id)
        device.onConnect()
        devices.append(device)
        if let lost {
            endLookTimer(id)
            lostLinks.removeAll { $0.id == id }
            if lost.poweringOff { device.awaitPowerOff() }
        }

        // A board that connects never takes the dashboard from one already on
        // it: it becomes active only when nothing is, or when it is back from a
        // restart with its settings or tools still open.  One that dropped while
        // it was on screen, and still is, goes on where it was.
        if heldLinkID == id {
            heldLinkID = nil
            activeDeviceID = id
            if device.isBaseStation, foregroundBaseStation !== device { foregroundBSID = id }
        } else if activeDeviceID == nil {
            activeDeviceID = id
        } else if openedLink == id {
            makeActive(device)
        }

        statusMessage = "Connected to \(name)"
    }

    /// A link ended. A board that dropped stays disconnected until the user
    /// connects to it again (owner's rule, 2026-12-04): no reconnect, no scan,
    /// no parked connect. The exceptions are the two of `LinkLoss` (`keep`), and
    /// the reboot a firmware update of that board causes, while the update still
    /// waits for it; `reconnect` starts that.
    ///
    /// The other boards are left alone: only this link's device, observer and
    /// pending connect go, and the active board changes only when it is the
    /// one that dropped (it then falls to the base station that still hears its
    /// rocket, else to the next connected board, or none).
    func linkDidDrop(_ id: UUID, name: String, reconnect: () -> Void) {
        forgetTakenOver()
        let dropped = device(forLink: id)
        let onScreen = shownRocket
        let shown = onScreen.flatMap { $0.direct === dropped ? $0.key : nil }
        let wasOnScreen = heldDevice?.isBaseStation != true && onScreen?.lost == nil
            && dropped === (onScreen?.direct ?? foregroundBaseStation)
        let wasBaseOfPage = dropped === shownBaseStation
        // A direct rocket only once it was called out: until then the announcer
        // still has the flight of a base station that may come back.
        let wasVoice = dropped === voiceDevice || dropped?.voiceStreamRocketID != nil
        let wasPoweringOff = dropped?.isPoweringOff == true
        // A board that does not take the code is not looked for: the app asks.
        let byUser = userInitiatedDisconnects.consume(id) || proofFailed(dropped, link: id)
        let restarts = !byUser && rebootReconnectExpected(id)
        let now = nowProvider()
        if byUser || restarts {
            dropped?.onDisconnect()
            // The board no longer has the announcer: the routing took it away.
            if wasVoice { flightAnnouncer?.reset() }
        } else {
            dropped?.onDrop(at: now)
        }
        devices.removeAll { $0.peripheralID == id }
        // No longer connecting/connected — drop the strong ref (#173).
        connectingPeripherals[id] = nil
        deviceObservers[id] = nil  // #390

        if activeDeviceID == id {
            activeDeviceID = (baseStation(takingOver: shown) ?? devices.first)?.peripheralID
        }

        if byUser {
            endRebootReconnect(id)
            statusMessage = "Disconnected"
            discoveredDevices = []
            if devices.isEmpty {
                UIApplication.shared.isIdleTimerDisabled = false
            }
            return
        }

        // Nothing was connected on this link: a pending connect ended (one the
        // reboot reconnect's watchdog cancelled, or a restored one). There is
        // no drop to report, and a running reboot reconnect has already taken
        // its next step.
        guard let dropped else { return }

        if restarts {
            reconnect()
            return
        }
        endRebootReconnect(id)
        statusMessage = "Disconnected from \(name)"
        keep(dropped, link: id, at: now, wasOnScreen: wasOnScreen, wasBaseOfPage: wasBaseOfPage,
             wasPoweringOff: wasPoweringOff)
        // Another base station speaks from here on, of another flight. With
        // none, the flight's own state stays: the callouts go on where they
        // were once the link is back. The drop itself is on the screen and is
        // never spoken (owner, 2026-12-29: a Bluetooth link is not called out).
        if wasVoice, voiceDevice != nil { flightAnnouncer?.reset() }
    }

    /// A connect attempt failed. Only a running reboot reconnect tries again;
    /// a failed connect of the user's own is theirs to retry.
    func connectDidFail(_ id: UUID, reconnect: () -> Void) {
        // Connection attempt resolved (failed) — release the strong ref (#173).
        connectingPeripherals[id] = nil
        reconnectWatchdogs.removeValue(forKey: id)?.invalidate()
        userInitiatedDisconnects.forget(id)
        statusMessage = "Connection failed"
        takeBackEnded(id)
        // #1087: a failure mid-reconnect takes the next attempt instead of
        // ending the reconnect. scheduleReconnect re-asks whether the update
        // still waits.
        if reconnectAttempts[id] != nil {
            reconnect()
        } else if lostLinks.contains(where: { $0.id == id && $0.isLooking }) {
            // What looks for a dropped board goes on looking, a little later: a
            // failure can come back at once.
            DispatchQueue.main.asyncAfter(deadline: .now() + 1) { [weak self] in
                guard let self, let link = self.lostLinks.first(where: { $0.id == id }), link.isLooking else { return }
                self.requestLink(link.device)
            }
        }
    }

    /// One attempt of the reboot reconnect for ONE peripheral (#1087).
    ///
    /// Runs only while `rebootReconnectExpected` says a firmware update still
    /// waits for this board, and asks again before every attempt, so it stops
    /// once the update ends (verified, failed, cancelled). Spaced 1, 2, 4, 8,
    /// 8, 8, 8, 8 s apart, each armed with a watchdog because
    /// `centralManager.connect` has no timeout of its own. Out of attempts, it
    /// stops: the update reports its own timeout. Nothing parks a connect or
    /// scans for the board afterwards.
    private func scheduleReconnect(_ peripheral: CBPeripheral) {
        let id = peripheral.identifier
        guard rebootReconnectExpected(id) else {
            endRebootReconnect(id)
            return
        }
        let attempt = (reconnectAttempts[id] ?? 0) + 1
        guard attempt <= maxReconnectAttempts else {
            endRebootReconnect(id)
            statusMessage = "Disconnected from \(peripheral.name ?? "device")"
            return
        }
        reconnectAttempts[id] = attempt
        statusMessage = "Reconnecting (\(attempt)/\(maxReconnectAttempts))..."
        // #291: capped backoff.
        let delay = min(8.0, pow(2.0, Double(attempt - 1)))
        DispatchQueue.main.asyncAfter(deadline: .now() + delay) { [weak self] in
            guard let self = self, self.device(for: peripheral) == nil else { return }
            guard self.rebootReconnectExpected(id) else {
                self.endRebootReconnect(id)
                return
            }
            // Retain across the reconnect attempt too (#173).
            self.connectingPeripherals[id] = peripheral
            self.centralManager?.connect(peripheral, options: nil)
            self.armConnectWatchdog(peripheral)
        }
    }

    /// Give up on the pending connect and take the next attempt (#1087).
    private func armConnectWatchdog(_ peripheral: CBPeripheral) {
        let id = peripheral.identifier
        reconnectWatchdogs.removeValue(forKey: id)?.invalidate()
        reconnectWatchdogs[id] = Timer.scheduledTimer(withTimeInterval: connectAttemptTimeout,
                                                      repeats: false) { [weak self] _ in
            guard let self = self else { return }
            self.reconnectWatchdogs.removeValue(forKey: id)
            guard self.device(for: peripheral) == nil else { return }
            self.centralManager?.cancelPeripheralConnection(peripheral)
            self.connectingPeripherals[id] = nil
            self.scheduleReconnect(peripheral)
        }
    }

    /// Forget a reboot reconnect for this link, if one is running.
    private func endRebootReconnect(_ id: UUID) {
        reconnectAttempts[id] = nil
        reconnectWatchdogs.removeValue(forKey: id)?.invalidate()
    }
}

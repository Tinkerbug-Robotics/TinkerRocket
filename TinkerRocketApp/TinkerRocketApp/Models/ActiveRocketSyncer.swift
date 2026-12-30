//
//  ActiveRocketSyncer.swift
//  TinkerRocketApp
//
//  Keeps the connected board and its rocket's settings the same
//  (docs/plans/rockets-and-devices.md, "When a board connects").
//
//  A rocket has one set of settings, and a board flies in one rocket. What the
//  rocket owns and the board has yet to confirm (the board is *owed* it) is
//  sent; the rest is read from the board. Connecting is no command (#915): a
//  board that is owed nothing is read and never written.
//
//  It is one function, `run()`, called again after anything it depends on
//  changes: the store, the readback, a write answered, a telemetry frame. It
//  works from the state at hand and remembers nothing between two runs, so one
//  run too many changes nothing. What the connection has shown is the device's
//  (SettingsLink), so it outlives an attach. It has no timers: the board's own
//  telemetry says how long something has taken.
//

import Foundation
import Combine

final class ActiveRocketSyncer: ObservableObject {

    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    enum SyncState: Equatable {
        /// Not attached, or a base station.
        case idle
        /// No readback or hardware ID yet, or the flight computer has not
        /// answered.
        case reading
        /// Connected directly, and the syncer is attached to another flight
        /// computer: that one's name.
        case otherBoard(String)
        /// The board is in no rocket: nothing is read or sent until the user
        /// picks one. With the reason, when the app took it out of its rocket.
        case needsRocket(UnassignReason?)
        /// The flight computer is off or starting. The groups owed; none: its
        /// settings can't be checked before it runs.
        case waitingForPower([ConfigGroup])
        /// The flight computer refuses settings in flight.
        case waitingInFlight([ConfigGroup])
        /// The out computer hands on no command while it sends a file.
        case waitingForDownload([ConfigGroup])
        case sending([ConfigGroup])
        /// The pyro config was written. The flight computer has yet to report
        /// it as its own.
        case confirmingPyro
        /// The board holds pyro settings this phone neither read from it nor
        /// sent it, and the rocket has a change of its own waiting for it:
        /// nothing is written until a person says which stay (`pyroQuestion`).
        case asksPyro
        case synced
        case failed(String)

        /// What the state says, the same on Android. nil: nothing.
        var text: String? {
            switch self {
            case .idle:
                return nil
            case .reading:
                return ActiveRocketSyncer.readingText
            case .otherBoard(let name):
                return BoardText.notSynced(board: name)
            case .needsRocket:
                return "Not in a rocket. Choose the rocket this board flies in"
            case .waitingForPower(let groups):
                return groups.isEmpty ? "Power on the rocket to check its settings."
                    : "Power on the rocket to send: \(ConfigGroup.names(groups))."
            case .waitingInFlight(let groups):
                return "Not sent in flight: \(ConfigGroup.names(groups))."
            case .waitingForDownload(let groups):
                return "Not sent during a file download: \(ConfigGroup.names(groups))."
            case .sending(let groups):
                return "Sending the rocket's settings to this board: \(ConfigGroup.names(groups))..."
            case .confirmingPyro:
                return "Waiting for the flight computer to confirm: \(ConfigGroup.pyro.label)."
            case .asksPyro:
                return ActiveRocketSyncer.asksPyroText
            case .synced:
                return "This board has the rocket's settings"
            case .failed(let reason):
                return reason
            }
        }
    }

    /// What `SyncState.asksPyro` asks about: the pyro settings on the board,
    /// and the rocket's that wait for it.
    struct PyroQuestion: Equatable {
        let rocketId: UUID
        let onBoard: [StoredPyroChannel]
        let ofRocket: [StoredPyroChannel]
    }

    /// What the app knows of a calibration the board's record lacks. Shared by
    /// mag cal and sensor cal.
    enum CalAdvisory: Equatable {
        case none
        case missing               // no cal anywhere — run calibration
        case rocketHasUnsavedCal   // the board carries a cal the app has not saved
    }

    @Published private(set) var syncState: SyncState = .idle
    /// Not nil exactly while the state is `asksPyro`; `answerPyro` answers it.
    @Published private(set) var pyroQuestion: PyroQuestion?
    /// The state is that of a write that failed. Send All, which it names,
    /// writes the settings again.
    @Published private(set) var writeFailed = false
    /// The board is in a rocket and has answered, or won't: what the rocket's
    /// settings show was read from it or is on its way to it.
    @Published private(set) var isMatched = false
    /// The same for the pyro channels: the limits of one that fires on the way
    /// up are in a report of their own.
    @Published private(set) var isPyroMatched = false

    // For the connection, while the board stays in one rocket.

    /// The groups the rocket took from the board, and whether it owned nothing
    /// that applies to the board before.
    @Published private(set) var readGroups: [ConfigGroup] = []
    @Published private(set) var isFirstRead = false
    /// The groups sent to the board that it has confirmed, but for what the
    /// rocket would refuse now.
    @Published private(set) var sentGroups: [ConfigGroup] = []

    /// Settings the board does not report back, by name: the app shows the
    /// rocket's values for them and cannot check them against the board.
    @Published private(set) var unreportedGroups: [String] = []

    @Published private(set) var magCalAdvisory: CalAdvisory = .none
    @Published private(set) var sensorCalAdvisory: CalAdvisory = .none

    /// Whether the app must send this rocket no settings now: a whole-rocket
    /// firmware update is running on it or was left unfinished, so its two
    /// computers may disagree, and a pyro config the new out computer saves is
    /// one the old flight computer refuses (RocketUpdatePlan.holdsSettings,
    /// docs/plans/rocket-firmware-bundle.md). The board is still read, and
    /// stays owed what it is owed. Set by the dashboard; every run asks, and
    /// `refresh()` when a hold ends sends what it kept back. Nothing is held
    /// by default.
    var settingsHold: (BLEDevice) -> Bool = { _ in false }

    private weak var device: BLEDevice?
    private weak var store: RocketProfileStore?
    private var cancellables = Set<AnyCancellable>()
    private var runScheduled = false
    /// The rocket `readGroups`, `isFirstRead` and `sentGroups` are about, and
    /// the one the board is synced with.
    private var shownRocketId: UUID?
    /// `sentGroups`, with what the rocket would refuse now.
    private var delivered: Set<ConfigGroup> = []
    private var magCalReadPending = false
    private var sensorCalReadPending = false

    /// Which role the current attach ran under.  A renamed device can
    /// mis-parse its type from the BLE name until config_identity lands
    /// (e.g. a rocket called "SUBSONIC" reads as a base station via the
    /// legacy substring check), so the role at attach time isn't final —
    /// see the re-evaluation in attach().
    private var attachedAsBaseStation = false

    // MARK: - Texts, the same on Android

    static let readingText = "Reading this board's settings..."
    static let heldText = "Settings not sent: the firmware update has not finished. "
        + "Finish it in Settings > Firmware."
    static let unsavedText = "Settings not sent: the last change could not be saved on this phone. "
        + "Check its free storage."

    /// The sync state while a person has yet to say which pyro settings stay.
    static let asksPyroText = "Pyro settings not sent: this board has other pyro settings than its rocket. "
        + "Choose which to keep."

    static func writeFailedText(_ groups: [ConfigGroup]) -> String {
        "The board did not take: \(ConfigGroup.names(groups)). They are sent again at the next connect, "
            + "or with Send All Settings to Board."
    }

    static func readText(_ groups: [ConfigGroup], first: Bool, rocket: String) -> String {
        first ? "Read this board's settings into \(rocket)"
            : "Rocket updated from this board: \(ConfigGroup.names(groups))"
    }

    static func sentText(_ groups: [ConfigGroup]) -> String {
        "Sent the rocket's settings to this board: \(ConfigGroup.names(groups))."
    }

    static func unreportedText(_ names: [String]) -> String {
        "This board doesn't report them: \(names.joined(separator: ", "))"
    }

    // MARK: - What a board's screens ask

    /// Of two flight computers connected directly, only the attached one is
    /// read and sent.
    func isAttached(_ device: BLEDevice) -> Bool { device === self.device }

    /// Another one that is connected directly says which one is synced.
    func state(of device: BLEDevice) -> SyncState {
        if isAttached(device) { return syncState }
        guard device.isConnected, !device.isBaseStation else { return .idle }
        guard let synced = self.device, !attachedAsBaseStation else { return .reading }
        return .otherBoard(synced.boardName)
    }

    /// The state as `rocketId`'s checklist reads it. A board that is moved is in
    /// its next rocket a moment before `run`. What the state says until then,
    /// that it is synced or what it was not sent, is about the rocket it left.
    func state(of device: BLEDevice, in rocketId: UUID) -> SyncState {
        isAttached(device) && !device.isBaseStation && shownRocketId != rocketId ? .reading : state(of: device)
    }

    /// Whether the rocket's settings can be shown as the board's. Until then
    /// they may still change to what it reports.
    func isMatched(_ device: BLEDevice) -> Bool { isMatched && isAttached(device) }

    /// The same for the pyro channels.
    func isPyroMatched(_ device: BLEDevice) -> Bool { isPyroMatched && isAttached(device) }

    /// What a screen that waits for that says.
    func waitingText(for device: BLEDevice) -> String {
        isMatched(device) ? Self.readingText : state(of: device).text ?? Self.readingText
    }

    /// Whether the board takes settings now, and is sent any: not while what is
    /// kept about the boards can't be saved (`RocketProfileStore.boardsUnsaved`).
    /// What a screen says happens now, and not at the next connect, goes by this.
    func canTakeSettings(_ device: BLEDevice) -> Bool {
        canTake(device) && store?.boardsUnsaved != true
    }

    /// Its flight computer runs, it is not in flight, no firmware update is
    /// holding, and it sends no file. What the app waits for goes by this: the
    /// board still answers what it was sent before.
    private func canTake(_ device: BLEDevice) -> Bool {
        isAttached(device) && device.isConnected && !attachedAsBaseStation
            && device.settingsLink.power == .on && !settingsHold(device) && !device.isBusyWithFile
    }

    // MARK: - Lifecycle

    func attach(device: BLEDevice, store: RocketProfileStore) {
        // Idempotent for the same device+store pair (#375): the fleet hands
        // the link over again on every roster change. A NEW device object
        // (reconnects create one) falls through to a full re-attach.
        //
        // Exception: if the device's ROLE changed since we attached (the
        // config_identity readback corrected a name-based mis-parse), fall
        // through and re-attach under the right role — otherwise a rocket
        // first mis-read as a base station is silently never synced for the
        // whole session (the #375 failure mode, back through a different
        // door).
        if device === self.device && store === self.store
            && attachedAsBaseStation == device.isBaseStation { return }

        detach()
        self.device = device
        self.store = store
        attachedAsBaseStation = device.isBaseStation

        // A base station takes no settings.
        guard !device.isBaseStation else { return }

        // Visible from the first moment: "connected but not read" must not
        // render as silent .idle (#375 — that silence is how an unsynced
        // rocket reached the pad).
        syncState = .reading

        store.saveAgain()

        // Everything a run depends on. Each fires once here, too, which is the
        // first run.
        let changes: [AnyPublisher<Void, Never>] = [
            store.$boards.map { _ in () }.eraseToAnyPublisher(),
            store.$boardsUnsaved.map { _ in () }.eraseToAnyPublisher(),
            store.$profiles.map { _ in () }.eraseToAnyPublisher(),
            device.$rocketConfig.map { _ in () }.eraseToAnyPublisher(),
            device.$unitID.map { _ in () }.eraseToAnyPublisher(),
            // Every frame, one like the last too: time has passed for what the
            // app waits for (SettingsLink).
            device.$telemetry.map { _ in () }.eraseToAnyPublisher(),
            device.$isDownloading.map { _ in () }.eraseToAnyPublisher(),
            device.$sendsFile.map { _ in () }.eraseToAnyPublisher(),
            device.commandWriteAnswers.eraseToAnyPublisher(),
            // The versions a firmware hold goes by, and the board's family.
            device.$firmwareVersion.map { _ in () }.eraseToAnyPublisher(),
            device.$fcFirmwareVersion.map { _ in () }.eraseToAnyPublisher(),
            device.$fcBoardRev.map { _ in () }.eraseToAnyPublisher(),
            device.$ocBoardRev.map { _ in () }.eraseToAnyPublisher(),
        ]
        Publishers.MergeMany(changes)
            .sink { [weak self] in self?.refresh() }
            .store(in: &cancellables)

        // The state of the other flight computers has this one's name in My
        // Devices, which can change while a screen shows it.
        device.fleet?.knownDevices.objectWillChange
            .sink { [weak self] _ in self?.objectWillChange.send() }
            .store(in: &cancellables)

        // Connect-time cal READ replies (only honoured right after we ask).
        device.$magCalStatus
            .compactMap { $0 }
            .receive(on: DispatchQueue.main)
            .sink { [weak self] status in self?.handleMagCalStatus(status) }
            .store(in: &cancellables)

        device.$sensorCalStatus
            .compactMap { $0 }
            .receive(on: DispatchQueue.main)
            .sink { [weak self] status in self?.handleSensorCalStatus(status) }
            .store(in: &cancellables)
    }

    func detach() {
        cancellables.removeAll()
        device?.settingsLink.dropWaits()
        // The user's own choice again, where an Unassigned board had none.
        store?.restoreActive()
        device = nil
        store = nil
        attachedAsBaseStation = false
        forgetShown()
        magCalReadPending = false
        sensorCalReadPending = false
        syncState = .idle
        pyroQuestion = nil
        writeFailed = false
        isMatched = false
        isPyroMatched = false
        magCalAdvisory = .none
        sensorCalAdvisory = .none
        unreportedGroups = []
    }

    /// Something `run` depends on changed: run at the next main-queue turn,
    /// once for everything that changes until then.
    func refresh() {
        guard !runScheduled else { return }
        runScheduled = true
        DispatchQueue.main.async { [weak self] in
            guard let self else { return }
            self.runScheduled = false
            self.run()
        }
    }

    // MARK: - The sync

    private func run() {
        guard let device, let store, device.isConnected, !attachedAsBaseStation else { return }
        let canTake = canTake(device)
        let now = device.nowProvider()

        if let rocketId = store.rocketOfBoard(device.unitID), rocketId != shownRocketId {
            forgetShown()
            shownRocketId = rocketId
        }

        // The waits that are over take effect first.
        let askAgain = endWaits(device, store, canTake: canTake, now)

        // Then read and send, again until that changes nothing: what is read
        // can be owed to the board itself, and what is delivered can be read.
        for _ in 0..<12 {
            let before = (store.boards, store.profiles, device.settingsLink.writes)
            readAndSend(device, store, canTake: canTake)
            if before == (store.boards, store.profiles, device.settingsLink.writes) { break }
        }

        // What is missing now is waited for. The flight computer's word on a
        // pyro config is asked for as soon as it is due: one that already held
        // what was written has nothing new to report.
        if awaits(.ask, device, store, canTake: canTake), let write = device.settingsLink.pyroWritten?.write,
           askAgain || device.settingsLink.askedAbout != write {
            device.settingsLink.askedAbout = write
            device.requestConfig()
        }
        for wait in SettingsLink.Wait.allCases {
            device.settingsLink.wait(for: wait, while: awaits(wait, device, store, canTake: canTake), from: now)
        }
        show(device, store, canTake: canTake)
    }

    /// One pass of the sync: what the board holds is read into its rocket, and
    /// what it is owed is sent.
    private func readAndSend(_ device: BLEDevice, _ store: RocketProfileStore, canTake: Bool) {
        let unitID = device.unitID
        guard device.settingsLink.isIdentified, device.settingsLink.hasReadback, let report = device.settingsLink.report
        else { return }
        guard let rocketId = store.rocketOfBoard(unitID), let rocket = store.settings(of: rocketId) else {
            store.suspendActive()
            return
        }
        if store.activeId != rocketId { store.setActive(rocketId) }

        let applying = ConfigGroup.applying(to: device.boardFamily)
        let answered = device.settingsLink.answered(canTake: canTake)

        // An erased or replaced flight computer is asked about, not read: its
        // defaults would become the rocket's, and be sent to its other boards.
        let tooOldFor = store.tooOldFor(unitID)
        if device.settingsLink.storedAtFirstReport == false,
           lostSettings(of: rocket, among: applying.subtracting(store.owed(to: unitID)), report, device.settingsLink,
                        tooOldFor: tooOldFor) {
            store.unassignBoard(unitID, reason: .erased)
            return
        }

        // The board was sent these when its firmware was too old for them, and
        // now it reports them: it has newer firmware, and has them at their
        // defaults. That is no change made on the board, so they are sent
        // again, not read.
        let learned = tooOldFor.intersection(rocket.owned).intersection(applying)
            .subtracting(store.owed(to: unitID)).filter { report.hasAll(of: $0, in: rocket) }
        if !learned.isEmpty {
            device.settingsLink.noteLost(learned)
            store.owe(learned, to: unitID, pyroHeld: report.storedPyro(over: rocket, link: device.settingsLink))
        }

        // Nor is a battery type nobody has set on the board a change made on it.
        if applying.contains(.battery), Self.neverGiven(rocket, report, device.settingsLink) {
            store.owe([.battery], to: unitID)
        }

        read(applying.subtracting(store.owed(to: unitID)), from: report, answered: answered, into: rocket,
             device: device, store: store, applying: applying)
        guard answered || device.settingsLink.waitUsedUp else { return }
        // Read while it is owed no pyro settings: the board and its rocket
        // agree on them.
        if !store.owed(to: unitID).contains(.pyro) { store.pyroAgreed(unitID) }
        guard canTake else { return }
        // Opened again, the app would go by the file. A board that was sent what
        // the file does not say it is owed would be read, and what it was sent
        // for one rocket taken for another's.
        if !store.boardsUnsaved { send(applying, from: rocketId, to: device, store: store) }
        if !device.settingsLink.calibrationsSynced { syncCalibrations(device: device, store: store) }
    }

    /// Whether what a flight computer with nothing stored reports shows that it
    /// lost `rocket`'s settings: the rocket owns pyro channels, or a part of a
    /// group is back at the factory default where the rocket's is not. `groups`:
    /// those the board is not owed. One it was sent says nothing: the report may
    /// be older. Nor does one that its firmware was `tooOldFor`: it never held
    /// that.
    private func lostSettings(of rocket: RocketProfile, among groups: Set<ConfigGroup>, _ report: RocketConfig,
                              _ link: SettingsLink, tooOldFor: Set<ConfigGroup>) -> Bool {
        let factory = RocketProfile.makeDefault(name: "")
        return groups.intersection(rocket.owned).contains { g in
            guard link.sent[g] == nil, link.failed[g] == nil else { return false }
            if g == .pyro { return true }
            if g == .battery { return false }   // the out computer's own
            if tooOldFor.contains(g) { return false }
            // A part that has not been reported stays as the settings the report
            // is laid over, so it is the same in both and says nothing.
            guard report.vouches(for: g, link: link),
                  let overFactory = report.reported(g, over: factory, link: link),
                  let overRocket = report.reported(g, over: rocket, link: link) else { return false }
            return zip(g.partsSameOnWire(overFactory, factory), g.partsSameOnWire(overRocket, rocket))
                .contains { $0 && !$1 }
        }
    }

    /// Whether the board has never been given a battery type while its rocket
    /// has one that is not the default: a board that was erased, say. One that
    /// was sent it on this connection has it, whatever an older report says.
    private static func neverGiven(_ rocket: RocketProfile, _ report: RocketConfig, _ link: SettingsLink) -> Bool {
        report.batteryTypeNeverSet && rocket.owned.contains(.battery)
            && rocket.batteryType != BatteryType.lipo.rawValue
            && link.sent[.battery] == nil && link.failed[.battery] == nil
    }

    /// The groups the board only ever reports from the out computer's copy.
    private static let reportedUnchecked: Set<ConfigGroup> = [.servo, .pid, .rollControl, .imuRate, .gnssLog]

    /// Take what the board holds for `groups`, those it is not owed. A value it
    /// was sent stands for the readback, which may be older, and stays owed
    /// until the board has confirmed it. After a write that failed, the value
    /// sent before that one stands, or else the readback counts; either way it
    /// is owed to the board: the failed write may have got there all the same.
    private func read(_ groups: Set<ConfigGroup>, from report: RocketConfig, answered: Bool, into rocket: RocketProfile,
                      device: BLEDevice, store: RocketProfileStore, applying: Set<ConfigGroup>) {
        // The flight computer now reports another pyro config than the one it
        // had confirmed: it is owed the rocket's again.
        if groups.contains(.pyro), rocket.owned.contains(.pyro), let last = device.settingsLink.sent[.pyro],
           last.confirmed, ConfigGroup.pyro.same(last.settings, rocket),
           report.showsPyro(of: last.settings, link: device.settingsLink) == false {
            device.settingsLink.noteLost([.pyro])
        }

        let link = device.settingsLink
        var values = rocket
        var changed: Set<ConfigGroup> = []
        var vouched: Set<ConfigGroup> = []
        var unconfirmed: Set<ConfigGroup> = []
        for g in groups {
            let last = link.sent[g]
            let holds: RocketProfile
            if let last {
                holds = last.settings
                vouched.insert(g)
            } else {
                guard let reported = report.reported(g, over: rocket, link: link) else { continue }
                let vouches = answered && report.vouches(for: g, link: link)
                if rocket.owned.contains(g) && !vouches { continue }
                holds = reported
                if vouches { vouched.insert(g) }
            }
            if vouched.contains(g), last?.confirmed == false || link.failed[g] != nil { unconfirmed.insert(g) }
            // Equal at the precision it is reported in: the rocket keeps its
            // own digits.
            if !g.sameOnWire(holds, rocket) {
                g.copy(from: holds, into: &values)
                changed.insert(g)
            }
        }
        store.owe(unconfirmed, to: device.unitID, pyroHeld: link.sent[.pyro].map { Self.pyroChannels($0.settings) })
        store.take(values, changed: changed, vouched: vouched, from: device.unitID)

        // The out computer reports its copy unchecked. A value in it that the
        // flight computer would refuse is not one the board holds.
        if let now = store.settings(of: rocket.id) {
            store.owe(applying.intersection(now.owned).intersection(Self.reportedUnchecked)
                .filter { SettingsLimits.refuses($0, now) }, to: device.unitID)
        }

        let taken = changed.union(vouched.subtracting(rocket.owned)).intersection(vouched)
        if !taken.isEmpty {
            if rocket.owned.isDisjoint(with: applying) { set(\.isFirstRead, true) }
            set(\.readGroups, ConfigGroup.ordered(taken.union(readGroups)))
        }
    }

    /// Send what the board is owed. A value already written on this connection
    /// is waited for, not written again.
    private func send(_ applying: Set<ConfigGroup>, from rocketId: UUID, to device: BLEDevice,
                      store: RocketProfileStore) {
        guard let rocket = store.settings(of: rocketId) else { return }
        var done: Set<ConfigGroup> = []
        for g in ConfigGroup.ordered(store.owed(to: device.unitID).intersection(applying)) {
            if g == .pyro, device.settingsLink.report?.pyroAnswer(to: rocket, link: device.settingsLink) == .holds {
                device.settingsLink.notePyroConfirmed(rocket)
                done.insert(g)
                continue
            }
            if SettingsLimits.refuses(g, rocket) { continue }
            if let failed = device.settingsLink.failed[g] {
                if g.same(failed, rocket) { continue }
            } else if let last = device.settingsLink.sent[g], last.write != nil, g.same(last.settings, rocket) {
                if last.confirmed { done.insert(g) }
                continue
            }
            if g == .pyro, let report = device.settingsLink.report {
                // Not over pyro settings this phone has not seen: a person is
                // asked first. What the board holds now, and what it is about
                // to, are known from here on.
                let link = device.settingsLink
                guard report.pyroSend(of: rocket, over: store.pyroOver(of: device.unitID), link: link) == .send
                else { continue }
                store.pyroHeld([report.storedPyro(over: rocket, link: link), Self.pyroChannels(rocket)]
                    .compactMap { $0 }, on: device.unitID)
            }
            let writes = device.settingsLink.writes
            Self.send(g, profile: rocket, to: device)
            if device.settingsLink.writes > writes { device.settingsLink.noteSent(g, from: rocket) }
        }
        deliver(done, to: device, store: store)
    }

    private func deliver(_ groups: Set<ConfigGroup>, to device: BLEDevice, store: RocketProfileStore) {
        let done = groups.intersection(store.owed(to: device.unitID))
        guard !done.isEmpty, let rocket = store.settings(of: store.rocketOfBoard(device.unitID)) else { return }
        delivered.formUnion(done)
        store.delivered(done, to: device.unitID,
                        tooOldFor: done.filter { device.settingsLink.report?.hasAll(of: $0, in: rocket) != true })
    }

    // MARK: - The waits

    /// Whether the app waits for `wait` now. Only while the board can take
    /// settings: nothing gets on otherwise.
    private func awaits(_ wait: SettingsLink.Wait, _ device: BLEDevice, _ store: RocketProfileStore,
                        canTake: Bool) -> Bool {
        let link = device.settingsLink
        guard canTake else { return false }
        switch wait {
        case .answer: return !link.answered(canTake: canTake) && !link.waitUsedUp
        case .taken: return link.taken < link.acknowledged
        case .limits, .ask, .late: break
        }

        guard link.isIdentified, let rocket = store.settings(of: store.rocketOfBoard(device.unitID)) else { return false }
        let pyroOwed = store.owed(to: device.unitID).contains(.pyro)
        if wait == .limits {
            return link.limitsMissing && !link.limitsWaitUsedUp
                && (!pyroOwed || link.report?.pyroAnswer(to: rocket, link: link) == .limitsToCome
                    || pyroSend(to: device, store, rocket: rocket, canTake: canTake) == .wait)
        }
        // The pyro config of the rocket was written and has been taken.
        guard pyroOwed, link.flightComputerReported, let last = link.pyroWritten, link.taken >= last.place,
              ConfigGroup.pyro.same(last.settings, rocket) else { return false }
        return wait == .ask || link.report?.pyroAnswer(to: rocket, link: link) == .other
    }

    /// The waits that are over, and for something still missing, take effect.
    /// Returns whether the board is to be asked for its readback again.
    private func endWaits(_ device: BLEDevice, _ store: RocketProfileStore, canTake: Bool, _ now: Date) -> Bool {
        func isOver(_ wait: SettingsLink.Wait) -> Bool {
            device.settingsLink.isOver(wait) && awaits(wait, device, store, canTake: canTake)
        }
        if isOver(.answer) { device.settingsLink.waitUsedUp = true }
        if isOver(.limits) { device.settingsLink.limitsWaitUsedUp = true }
        while isOver(.taken) {
            // What that confirms is delivered while the rocket still has the
            // value sent.
            let confirmed = device.settingsLink.noteTaken(at: now)
            guard let rocket = store.settings(of: store.rocketOfBoard(device.unitID)) else { continue }
            deliver(confirmed.filter { g in
                device.settingsLink.sent[g].map { g.same($0.settings, rocket) } ?? false
            }, to: device, store: store)
        }
        // The pyro config never got there: the out computer acknowledges a
        // command that it has no room for, too, and drops it.
        if isOver(.late) { device.settingsLink.noteLost([.pyro]) }
        guard isOver(.ask) else { return false }
        device.settingsLink.wait(for: .ask, while: false, from: now)
        return true
    }

    /// Whether the rocket's pyro settings, where they are owed and to be
    /// written now, go out over what the board holds (`RocketConfig.pyroSend`).
    /// `.send` also where there is nothing to hold back.
    private func pyroSend(to device: BLEDevice, _ store: RocketProfileStore, rocket: RocketProfile,
                          canTake: Bool) -> RocketConfig.PyroSend {
        let link = device.settingsLink
        guard canTake, link.isIdentified, link.answered(canTake: canTake) || link.waitUsedUp, !store.boardsUnsaved,
              let report = link.report,
              store.owed(to: device.unitID).intersection(ConfigGroup.applying(to: device.boardFamily)).contains(.pyro),
              // A rocket would refuse them: the state says that.
              !SettingsLimits.refuses(.pyro, rocket) else { return .send }
        return report.pyroSend(of: rocket, over: store.pyroOver(of: device.unitID), link: link)
    }

    /// A person's answer to `pyroQuestion`. `keepBoards`: the pyro settings on
    /// the board stay, and the rocket takes them, as from any board that was
    /// changed elsewhere. Otherwise the rocket's are sent over the ones the
    /// person was shown; should the board hold others again by then, the
    /// question comes again.
    func answerPyro(keepBoards: Bool) {
        guard let device, let store, let question = pyroQuestion else { return }
        if keepBoards {
            device.settingsLink.forget(.pyro)
            store.keepPyro(ofBoard: device.unitID)
        } else {
            store.pyroHeld([question.onBoard.map(\.config)], on: device.unitID)
        }
        refresh()
    }

    // MARK: - What the screens show

    private func show(_ device: BLEDevice, _ store: RocketProfileStore, canTake: Bool) {
        let link = device.settingsLink
        guard link.isIdentified, link.hasReadback else {
            set(\.pyroQuestion, nil)
            return show(.reading)
        }
        set(\.unreportedGroups, link.report?.unreportedGroups(on: device.boardFamily) ?? [])
        // The record has it by now, whoever saved it.
        let saved = store.calibrations(of: device.unitID)
        if saved.mag != nil { set(\.magCalAdvisory, .none) }
        if saved.sensor != nil { set(\.sensorCalAdvisory, .none) }
        guard let rocket = store.settings(of: store.rocketOfBoard(device.unitID)) else {
            forgetShown()
            set(\.pyroQuestion, nil)
            return show(.needsRocket(store.unassignReason(of: device.unitID)))
        }
        let owed = store.owed(to: device.unitID).intersection(ConfigGroup.applying(to: device.boardFamily))
        // Of what the rocket would refuse now the state says that it is not
        // sent. That the value before it was is not said beside that.
        let refused = SettingsLimits.notSent(owed, rocket).map(\.group)
        set(\.sentGroups, ConfigGroup.ordered(delivered.subtracting(refused)))
        let matched = link.answered(canTake: canTake) || link.waitUsedUp
        let failed = ConfigGroup.ordered(owed).filter { link.failed[$0] != nil }
        let state = state(of: device, owed: owed, failed: failed, rocket: rocket, matched: matched,
                          unsaved: store.boardsUnsaved,
                          pyroSend: pyroSend(to: device, store, rocket: rocket, canTake: canTake))
        set(\.pyroQuestion, state != .asksPyro ? nil : link.report?.storedPyro(over: rocket, link: link).map {
            PyroQuestion(rocketId: rocket.id, onBoard: $0.map(StoredPyroChannel.init),
                         ofRocket: Self.pyroChannels(rocket).map(StoredPyroChannel.init))
        })
        // Owed to the board, the channels are the rocket's own, limits and all.
        show(state, matched: matched,
             pyroMatched: matched && (owed.contains(.pyro) || !link.limitsMissing || link.limitsWaitUsedUp),
             writeFailed: !failed.isEmpty && state == .failed(Self.writeFailedText(failed)))
    }

    /// The first of these that applies. `failed`: the groups owed whose last
    /// write failed.
    private func state(of device: BLEDevice, owed: Set<ConfigGroup>, failed: [ConfigGroup], rocket: RocketProfile,
                       matched: Bool, unsaved: Bool, pyroSend: RocketConfig.PyroSend) -> SyncState {
        let link = device.settingsLink
        let groups = ConfigGroup.ordered(owed)
        if let refused = SettingsLimits.notSent(owed, rocket).first { return .failed(refused.why) }
        if !owed.isEmpty && settingsHold(device) { return .failed(Self.heldText) }
        if unsaved { return .failed(Self.unsavedText) }
        switch link.power {
        case .unknown:
            return .reading
        case .off:
            if !owed.isEmpty || !matched { return .waitingForPower(groups) }
        case .inFlight:
            if !owed.isEmpty { return .waitingInFlight(groups) }
        case .on:
            break
        }
        if !owed.isEmpty && device.isBusyWithFile { return .waitingForDownload(groups) }
        if !matched { return .reading }
        switch pyroSend {
        case .ask: return .asksPyro
        // The limits are part of what the board holds: it is still read.
        case .wait: return .reading
        case .send: break
        }
        if !failed.isEmpty { return .failed(Self.writeFailedText(failed)) }
        if groups == [.pyro], link.isAcknowledged(.pyro), !link.namesNoSource { return .confirmingPyro }
        return owed.isEmpty ? .synced : .sending(groups)
    }

    private func show(_ state: SyncState, matched: Bool = false, pyroMatched: Bool = false,
                      writeFailed: Bool = false) {
        set(\.syncState, state)
        set(\.writeFailed, writeFailed)
        set(\.isMatched, matched)
        set(\.isPyroMatched, pyroMatched)
    }

    private func forgetShown() {
        shownRocketId = nil
        set(\.readGroups, [])
        set(\.isFirstRead, false)
        delivered = []
        set(\.sentGroups, [])
    }

    /// Publish `value` only when it is another one: a run too many redraws
    /// nothing.
    private func set<T: Equatable>(_ published: ReferenceWritableKeyPath<ActiveRocketSyncer, T>, _ value: T) {
        if self[keyPath: published] != value { self[keyPath: published] = value }
    }

    // MARK: - Send All

    /// Every setting as the app shows it becomes the rocket's own, and all of
    /// them are written to the board again: what the app offers for settings a
    /// board cannot report.
    func sendAllSettings() {
        guard let device, let store, device.isConnected, device.settingsLink.isIdentified,
              device.settingsLink.hasReadback else { return }
        let groups = store.sendAll(to: device.unitID, family: device.boardFamily)
        guard !groups.isEmpty else { return }
        device.settingsLink.sendAgain(groups)
        device.settingsLink.calibrationsSynced = false
        refresh()
    }

    // MARK: - Config groups on the wire

    /// The four pyro channels of `profile`, as sendPyroConfig and
    /// PyroTriggerRule take them, each with its ascent limits (tilt when it
    /// fires, tilt since launch, min height, min climb, delay until).
    static func pyroChannels(_ profile: RocketProfile) -> [PyroChannelConfig] {
        [
            (profile.pyro1Enabled, profile.pyro1TriggerMode, profile.pyro1TriggerValue,
             profile.pyro1MaxTiltDeg, profile.pyro1MaxTiltEverDeg,
             profile.pyro1AscentMinHeightM, profile.pyro1AscentMinClimbMps,
             profile.pyro1UntilOn, profile.pyro1UntilTiltDeg, profile.pyro1UntilMaxDelayS),
            (profile.pyro2Enabled, profile.pyro2TriggerMode, profile.pyro2TriggerValue,
             profile.pyro2MaxTiltDeg, profile.pyro2MaxTiltEverDeg,
             profile.pyro2AscentMinHeightM, profile.pyro2AscentMinClimbMps,
             profile.pyro2UntilOn, profile.pyro2UntilTiltDeg, profile.pyro2UntilMaxDelayS),
            (profile.pyro3Enabled, profile.pyro3TriggerMode, profile.pyro3TriggerValue,
             profile.pyro3MaxTiltDeg, profile.pyro3MaxTiltEverDeg,
             profile.pyro3AscentMinHeightM, profile.pyro3AscentMinClimbMps,
             profile.pyro3UntilOn, profile.pyro3UntilTiltDeg, profile.pyro3UntilMaxDelayS),
            (profile.pyro4Enabled, profile.pyro4TriggerMode, profile.pyro4TriggerValue,
             profile.pyro4MaxTiltDeg, profile.pyro4MaxTiltEverDeg,
             profile.pyro4AscentMinHeightM, profile.pyro4AscentMinClimbMps,
             profile.pyro4UntilOn, profile.pyro4UntilTiltDeg, profile.pyro4UntilMaxDelayS),
        ]
    }

    /// Send one config group of `profile` to the board: one command write. The
    /// senders make none for a value the rocket would refuse (#1775, and an
    /// antenna offset out of range).
    static func send(_ group: ConfigGroup, profile: RocketProfile, to device: BLEDevice) {
        switch group {
        case .servo:
            device.sendServoConfig(
                biases: [profile.servoBias1, profile.servoBias2,
                         profile.servoBias3, profile.servoBias4],
                hz: profile.servoHz, minUs: profile.servoMinUs, maxUs: profile.servoMaxUs,
                finMinDeg: profile.finMinDeg, finMaxDeg: profile.finMaxDeg)
        case .pid:
            device.sendPIDConfig(
                kp: profile.pidKp, ki: profile.pidKi, kd: profile.pidKd,
                minCmd: profile.pidMinCmd, maxCmd: profile.pidMaxCmd)
        case .servoEnable:
            device.sendServoControlConfig(enabled: profile.servoControlEnabled)
        case .gainSchedule:
            device.sendGainScheduleConfig(enabled: profile.gainScheduleEnabled)
        case .rollControl:
            device.sendRollControlConfig(useAngleControl: profile.useAngleControl,
                                         rollDelayMs: profile.rollDelayMs,
                                         rateCapDps: profile.rateCapDps,
                                         kpAngle: profile.kpAngle,
                                         integralSepThreshold: profile.integralSepThreshold,
                                         rollMinSpeedMps: profile.rollMinSpeedMps)
        case .rollProfile:
            // mode byte is a legacy wire field (pre-v4 firmware); always send .angle
            device.sendRollProfile(waypoints: profile.rollWaypoints.map {
                (time: $0.timeSeconds, angle: $0.angleDeg, mode: RollSegmentMode.angle.rawValue)
            })
        case .flightStabilization:
            device.sendFlightStabilizationConfig(enabled: profile.flightStabilizationEnabled,
                                      navGain: profile.pnNavGain, maxAccel: profile.pnMaxAccel,
                                      accelToFin: profile.pnAccelToFin, maxFinDeg: profile.pnMaxFinDeg,
                                      minSpeed: profile.pnMinSpeed, coastDelayMs: profile.pnCoastDelayMs,
                                      targetMode: profile.pnTargetMode,
                                      targetE: profile.pnTargetE, targetN: profile.pnTargetN,
                                      targetAlt: profile.pnTargetAltM,
                                      kpPos: profile.pnKpPos, kdVel: profile.pnKdVel,
                                      flightStabilizationLaw: profile.pnFlightStabilizationLaw,
                                      tiltLimitBoostDeg: profile.pnTiltLimitBoostDeg,
                                      tiltLimitCoastDeg: profile.pnTiltLimitCoastDeg)
        case .finLayout:
            device.sendFinConfig(ringMode: profile.finRingMode,
                                 servoAtSlot: profile.finServoAtSlot,
                                 reverse: profile.finReverse,
                                 rollReverse: profile.finRollReverse)
        case .camera:
            device.sendCameraConfig(cameraType: profile.cameraType)
        case .imuOrient:
            device.sendImuOrientationConfig(profile.imuOrientSetting)
        case .imuRate:
            device.sendImuRateConfig(profile.imuRateHz)
        case .gnssLog:
            device.sendGnssLogConfig(profile.gnssLogSetting)   // an out computer without cmd 79 ignores it
        case .antennaOffset:
            device.sendAntennaOffsetConfig(profile.antennaOffset)   // and one without cmd 81 this
        case .battery:
            device.sendBatteryType(profile.batteryType)             // and one without cmd 88 this
        case .pyro:
            device.sendPyroConfig(channels: pyroChannels(profile))
        }
    }

    /// Ring mode from the reported azimuths: "+" is the on-axis set
    /// {0,90,180,270}, "×" the 45°-rotated one.  Anything else is treated as
    /// "+" — the settings have no third mode, and the azimuths still round-trip
    /// through finServoAtSlot.
    static func ringModeFromAzimuths(_ az: [Float]) -> UInt8 {
        let rotated = az.contains { a in
            let m = (a.truncatingRemainder(dividingBy: 90) + 90)
                .truncatingRemainder(dividingBy: 90)
            return abs(m - 45) < 1
        }
        return rotated ? 1 : 0
    }

    /// Invert the app's slot→servo mapping from the azimuths the FC reports.
    /// `finServoAtSlot[s]` is the servo (1-4) sitting at ring slot s, and the
    /// FC is told each servo's azimuth — so slot index is the azimuth's
    /// position in the ring.  Returns nil if the azimuths don't describe four
    /// distinct slots, in which case the layout is left alone rather than
    /// guessed at.
    static func slotsFromAzimuths(_ az: [Float]) -> [Int]? {
        guard az.count == 4 else { return nil }
        var slots = [Int](repeating: 0, count: 4)
        var filled = Set<Int>()
        for (servoIdx, a) in az.enumerated() {
            let norm = (a.truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)
            // FLOOR, not round-to-nearest: a slot IS a quadrant of the ring,
            // and the "×" layout's azimuths (45/135/225/315) land exactly on
            // rounding ties — where Swift breaks away from zero and Kotlin
            // breaks to even, so the two platforms derived DIFFERENT fin
            // mappings from the same rocket.  Flooring has no tie to break
            // and gives 0...3 for both ring modes.
            let slot = min(max(Int((norm / 90).rounded(.down)), 0), 3)
            if filled.contains(slot) { return nil }   // two servos, one slot
            filled.insert(slot)
            slots[slot] = servoIdx + 1                // servos are 1-based
        }
        return filled.count == 4 ? slots : nil
    }

    /// Equal once both sides are rounded to the decimals the value is
    /// serialised at in the readback JSON.
    ///
    /// #1090: compare the two values EXACTLY as the firmware serialises them —
    /// `snprintf("%.*f", decimals, (double)v)` — which is what this comment
    /// always claimed. The old form did a Float multiply and `.rounded()`
    /// (ties away from zero) while Android widened to Double and used
    /// `Math.round` (ties up), so the two platforms disagreed in two separate
    /// ways: settings holding -20.05 against a rocket reporting "%.1f"
    /// "-20.0" made iOS compute exactly -200.5, round to -201, conclude they
    /// differed, overwrite them and say so on EVERY connect, while Android
    /// stayed quiet. `String(format:)` is the C
    /// formatter, so this is the firmware's own rounding, ties included;
    /// Android matches it with BigDecimal/HALF_EVEN (its `String.format`
    /// rounds ties UP and would not agree).
    static func same(_ a: Float, _ b: Float, decimals: Int) -> Bool {
        a == b || String(format: "%.\(decimals)f", a) == String(format: "%.\(decimals)f", b)
    }

    // MARK: - Calibrations

    /// Push the board its own saved calibrations, once per connection, when it
    /// can take them. Where the app has none, ask the board whether it carries
    /// one, to offer saving it (rather than silently overwriting either side).
    private func syncCalibrations(device: BLEDevice, store: RocketProfileStore) {
        device.settingsLink.calibrationsSynced = true
        let saved = store.calibrations(of: device.unitID)
        if let cal = saved.mag {
            device.sendMagCalApply(cx: cal.offsetX, cy: cal.offsetY, cz: cal.offsetZ,
                                   fieldR_uT: cal.fieldR_uT, residualUT: cal.residualUT)
        } else {
            magCalReadPending = true
            device.sendMagCalRead()
        }
        if let cal = saved.sensor {
            device.sendSensorCalApply(gyroX: cal.gyroX, gyroY: cal.gyroY, gyroZ: cal.gyroZ,
                                      hgX: cal.hgX, hgY: cal.hgY, hgZ: cal.hgZ)
        } else {
            sensorCalReadPending = true
            device.sendSensorCalRead()
        }
    }

    private func handleMagCalStatus(_ status: MagCalStatus) {
        guard magCalReadPending else { return }   // only our connect-time READ
        magCalReadPending = false
        magCalAdvisory = (status.subType == .applied) ? .rocketHasUnsavedCal : .missing
    }

    private func handleSensorCalStatus(_ status: SensorCalStatus) {
        guard sensorCalReadPending else { return }
        sensorCalReadPending = false
        sensorCalAdvisory = status.valid ? .rocketHasUnsavedCal : .missing
    }

    /// Save the calibration the board carries into its record: the action of
    /// the `rocketHasUnsavedCal` advisory, which goes once the record has it.
    /// Which rocket it was made in nobody knows.
    func saveMagCalFromBoard() {
        // #1074: `BLEDevice.unitID` starts "" and is only filled by the
        // config_identity readback ~1 s after connect; a cal tagged with an
        // empty board id belongs to no board. The advisory stays up, so the
        // operator can accept again a moment later.
        guard let device, let store, !device.unitID.isEmpty,
              let status = device.magCalStatus, status.subType == .applied else { return }
        store.saveMagCal(MagCalData(status: status, unitID: device.unitID), for: device.unitID)
    }

    func saveSensorCalFromBoard() {
        // #1074: same empty-unit-id guard as the mag cal above.
        guard let device, let store, !device.unitID.isEmpty,
              let status = device.sensorCalStatus, status.valid else { return }
        store.saveSensorCal(SensorCalData(status: status, unitID: device.unitID), for: device.unitID)
    }

    /// After the six-face screen saved the high-g's alignment: the board's
    /// saved sensor cal with the bias its flight computer now uses, or the
    /// connect-time push would put the older bias back under the new alignment.
    /// nil: nothing to change (no cal saved).
    static func sensorCalAfterHighGSave(saved: SensorCalData?, bias: [Float]) -> SensorCalData? {
        guard var cal = saved, bias.count == 3 else { return nil }
        cal.hgX = bias[0]
        cal.hgY = bias[1]
        cal.hgZ = bias[2]
        return cal
    }
}

extension MagCalData {
    /// Snapshot a cal status frame into a savable cal, tagged with the board it
    /// was captured on. The rocket it was made in is not known from that.
    init(status: MagCalStatus, unitID: String) {
        self.init(offsetX: status.offsetX,
                  offsetY: status.offsetY,
                  offsetZ: status.offsetZ,
                  fieldR_uT: status.fieldR_uT,
                  residualUT: status.residualUT,
                  calibratedOnUnitID: unitID,
                  calibratedAt: Date())
    }
}

extension SensorCalData {
    /// Snapshot a sensor cal readback into a savable cal, tagged with the board
    /// it was captured on.
    init(status: SensorCalStatus, unitID: String) {
        self.init(gyroX: status.gyroX,
                  gyroY: status.gyroY,
                  gyroZ: status.gyroZ,
                  hgX: status.hgX,
                  hgY: status.hgY,
                  hgZ: status.hgZ,
                  calibratedOnUnitID: unitID,
                  calibratedAt: Date())
    }
}

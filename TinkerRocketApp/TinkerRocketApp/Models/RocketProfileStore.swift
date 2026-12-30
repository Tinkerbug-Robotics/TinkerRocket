//
//  RocketProfileStore.swift
//  TinkerRocketApp
//
//  Owns the rockets, the one set of settings each has (RocketProfile), what is
//  kept about each board (BoardRecord) and the active rocket (#132; rockets
//  and devices: docs/plans/rockets-and-devices.md).
//
//  Persistence is one JSON file per rocket (Rockets/<uuid>.json), one per
//  rocket's settings (RocketSettings/<uuid>.json) and one for all boards
//  (Boards.json), under Application Support, plus the active rocket's id in
//  UserDefaults.  One file per rocket keeps each write small and means a
//  single corrupt file can't take down the whole set — it's skipped on load
//  and the rest survive.  A rocket's own file is written last and removed
//  first, so a rocket that is there has its settings.  The directory +
//  UserDefaults are injectable so the store can be unit-tested against a temp
//  dir without touching the real app state.
//
//  A person's edit (`edit`), a board's report (`take`) and Send All are the
//  only ways a rocket's settings change, all through `write`.
//

import Combine
import UIKit

final class RocketProfileStore: ObservableObject {
    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    /// Every rocket, sorted by name.
    @Published private(set) var rockets: [Rocket] = []
    /// Every rocket's settings, one each with the rocket's id, sorted by name.
    @Published private(set) var profiles: [RocketProfile] = []
    /// What is kept about each flight computer, by hardware ID: the only thing
    /// that says which rocket a board is in.
    @Published private(set) var boards: [String: BoardRecord] = [:]
    /// The active rocket: the one of the board whose settings are synced, or were
    /// last. nil when there is none, and while the attached board is in no rocket.
    @Published private(set) var activeId: UUID?
    /// What is kept about the boards could not be written: opened again, the
    /// app would not know which rocket a board was put in, or what it is owed.
    @Published private(set) var boardsUnsaved = false
    /// A rocket's settings, or its own file, could not be written: opened again,
    /// the app would have it as it was before the last change, or not at all.
    /// It is said (`BoardText.changesUnsaved`), and holds nothing back.
    @Published private(set) var changesUnsaved = false

    /// Why a board became Unassigned, for the prompt. Until the app is closed.
    private var unassignReasons: [String: UnassignReason] = [:]

    // What has changed and is not in its file yet. A file that could not be
    // written (a full disk, say) is tried again at the next change, and by
    // `saveAgain`.
    private var boardsToWrite = false
    private var unsavedSettings: Set<UUID> = []
    private var unsavedRockets: Set<UUID> = []
    /// The records of an older build that were converted, until what they became
    /// is written.
    private var convertedRecords: [URL] = []
    private var cancellables: Set<AnyCancellable> = []

    private let rocketsDir: URL
    private let settingsDir: URL
    private let boardsURL: URL
    /// The records of builds before 2026-12-22.
    private let legacyDir: URL
    private let defaults: UserDefaults

    private static let activeIdKey = "activeRocketId"

    // Of the builds before 2026-12-22.
    private static let legacyActiveIdKey = "activeRocketProfileId"
    private static let legacyRocketOfBoardKey = "rocketOfBoard.v1"
    private static let migratedKey = "rocketProfilesMigratedV1"
    private static let rocketsMigratedKey = "rocketsMigratedV2"
    private static let convertedFolder = "Before 2026-12-22"

    /// `directory` (tests) holds everything: the older builds' records
    /// directly, the rest as under Application Support. `boardFamily` says
    /// what a board is, for the conversion of an older build's store: My
    /// Devices' word, or nil for a board it does not know.
    init(directory: URL? = nil, defaults: UserDefaults = .standard, notifications: NotificationCenter = .default,
         boardFamily: (String) -> BoardFamily? = { _ in nil }) {
        self.defaults = defaults
        let base = directory ?? FileManager.default.urls(for: .applicationSupportDirectory,
                                                         in: .userDomainMask)[0]
        rocketsDir = base.appendingPathComponent("Rockets", isDirectory: true)
        settingsDir = base.appendingPathComponent("RocketSettings", isDirectory: true)
        boardsURL = base.appendingPathComponent("Boards.json")
        legacyDir = directory ?? base.appendingPathComponent("RocketProfiles", isDirectory: true)
        for dir in [rocketsDir, settingsDir] {
            try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        }

        load(boardFamily: boardFamily)

        // Storage is freed outside the app, and the app is most often ended
        // while it is out of sight.
        for name in [UIApplication.didEnterBackgroundNotification, UIApplication.willEnterForegroundNotification] {
            notifications.publisher(for: name)
                .sink { [weak self] _ in self?.saveAgain() }
                .store(in: &cancellables)
        }
    }

    // MARK: - Rockets

    func rocket(_ id: UUID?) -> Rocket? {
        guard let id else { return nil }
        return rockets.first { $0.id == id }
    }

    /// Add a rocket with factory-default settings, owning none of them.
    @discardableResult
    func addRocket(name: String) -> Rocket {
        let rocket = Rocket(name: dedupedRocketName(name))
        insert(rocket, settings: .makeDefault(name: rocket.name))
        return rocket
    }

    func renameRocket(_ id: UUID, to newName: String) {
        let name = newName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !name.isEmpty else { return }
        let deduped = dedupedRocketName(name, besides: id)
        if deduped != rocket(id)?.name { updateRocket(id) { $0.name = deduped } }
    }

    /// Mutate a rocket, bump `updatedAt` and persist. Its settings carry a copy
    /// of its name and recovery (screens, flight records, the voice callouts,
    /// the landing predictor and Drift Cast read them off the active settings),
    /// so an edit reaches them too.
    func updateRocket(_ id: UUID, _ mutate: (inout Rocket) -> Void) {
        guard let idx = rockets.firstIndex(where: { $0.id == id }) else { return }
        mutate(&rockets[idx])
        Self.follow(settings(of: id)?.pyroMain, &rockets[idx])
        rockets[idx].updatedAt = Date()
        let rocket = rockets[idx]
        sortRockets()
        unsavedRockets.insert(id)
        if var copy = settings(of: id) {
            let before = copy
            Self.copyRocketFields(rocket, into: &copy)
            if copy != before { replace(copy) }
        }
        saveChanges()
    }

    /// One main deploy height: where the pyro channel fires, when one does on
    /// altitude (`PyroMain`).
    private static func follow(_ main: PyroMain?, _ r: inout Rocket) {
        if let main { r.mainDeployAltAglFt = main.altitudeFt }
    }

    /// The rocket's name and recovery, as its settings carry them.
    static func copyRocketFields(_ r: Rocket, into p: inout RocketProfile) {
        p.name = r.name
        p.hasDrogue = r.hasDrogue
        p.drogueRateFps = r.drogueRateFps
        p.mainRateFps = r.mainRateFps
        p.mainDeployAltAglFt = r.mainDeployAltAglFt
    }

    /// Delete a rocket and its settings. Its boards become Unassigned first
    /// (nothing on them changes). The caller removes its pre-flight checklist
    /// (PreflightStore is separate).
    func deleteRocket(_ id: UUID) {
        var left = boards
        for unitID in boards(in: id) {
            left[unitID]?.rocketId = nil
            left[unitID]?.lastRocketId = nil
            left[unitID]?.owed = []
            left[unitID]?.pyroOver = nil
        }
        if left != boards { replaceBoards(left) }
        rockets.removeAll { $0.id == id }
        unsavedRockets.remove(id)
        try? FileManager.default.removeItem(at: rocketURL(id))
        profiles.removeAll { $0.id == id }
        unsavedSettings.remove(id)
        try? FileManager.default.removeItem(at: settingsURL(id))
        if activeId == id || defaults.string(forKey: Self.activeIdKey) == id.uuidString {
            setActive(nil)
        }
        // What waited for its files does no longer.
        saveChanges()
    }

    /// A new rocket like `id`, "<name> copy": notes, recovery, settings and the
    /// groups it owns. No boards.
    @discardableResult
    func duplicateRocket(_ id: UUID) -> Rocket? {
        guard let src = rocket(id), var settings = settings(of: id) else { return nil }
        var copy = src
        copy.id = UUID()
        copy.name = dedupedRocketName("\(src.name) copy")
        copy.createdAt = Date()
        copy.updatedAt = copy.createdAt
        settings.createdAt = copy.createdAt
        settings.updatedAt = copy.createdAt
        insert(copy, settings: settings)
        return copy
    }

    private func insert(_ rocket: Rocket, settings: RocketProfile) {
        var settings = settings
        settings.id = rocket.id
        Self.copyRocketFields(rocket, into: &settings)
        profiles.append(settings)
        sortProfiles()
        unsavedSettings.insert(rocket.id)
        rockets.append(rocket)
        sortRockets()
        unsavedRockets.insert(rocket.id)
        saveChanges()
    }

    // MARK: - A rocket's settings

    /// The rocket's settings: never nil for a rocket that exists.
    func settings(of rocketId: UUID?) -> RocketProfile? {
        guard let rocketId else { return nil }
        return profiles.first { $0.id == rocketId }
    }

    /// The groups the rocket has a chosen value for.
    func owned(by rocketId: UUID) -> Set<ConfigGroup> {
        settings(of: rocketId)?.owned ?? []
    }

    /// The one way a rocket's settings change. The `changed` groups take their
    /// values from `values`, the `own` groups become the rocket's, and every
    /// board in the rocket but `except` is owed the owned groups that changed
    /// or are newly owned (the board was never known to hold those, whatever
    /// their values).
    private func write(_ rocketId: UUID, _ values: RocketProfile, changed: Set<ConfigGroup>,
                       own: Set<ConfigGroup>, except: String?) {
        guard let before = settings(of: rocketId) else { return }
        let newly = own.subtracting(before.owned)
        guard !changed.isEmpty || !newly.isEmpty else { return }
        var after = before
        for g in changed { g.copy(from: values, into: &after) }
        after.owned = before.owned.union(newly)
        after.updatedAt = Date()
        // A number no file can hold (NaN, infinity) is not taken: what a board
        // is sent is what the app still knows after a restart.
        guard Self.encoded(after) != nil else { return }

        let owe = after.owned.intersection(changed.union(newly))
        // Until the change the rocket's pyro settings were what a board held
        // that was not owed them: sent to it, or read from it.
        let held = ActiveRocketSyncer.pyroChannels(before)
        var owing = boards
        for unitID in boards(in: rocketId) where unitID != except {
            owing[unitID]?.owe(owe, pyroHeld: held)
        }
        if owing != boards { replaceBoards(owing) }
        if let idx = rockets.firstIndex(where: { $0.id == rocketId }) {
            var rocket = rockets[idx]
            Self.follow(after.pyroMain, &rocket)
            if rocket != rockets[idx] {
                rocket.updatedAt = Date()
                rockets[idx] = rocket
                unsavedRockets.insert(rocketId)
                Self.copyRocketFields(rocket, into: &after)
            }
        }
        replace(after)
        saveChanges()
    }

    /// A person's edit, from any screen: every group it changed, and `extra`,
    /// become the rocket's own and are owed to every board in it, the connected
    /// one included. The syncer sends them. An edit that changes nothing, and
    /// owns nothing new, does nothing. (The rocket's name and recovery are
    /// `updateRocket`'s: what `mutate` does to their copies here is dropped.)
    func edit(_ rocketId: UUID, own extra: Set<ConfigGroup> = [], _ mutate: (inout RocketProfile) -> Void) {
        guard let before = settings(of: rocketId) else { return }
        var after = before
        mutate(&after)
        let changed = ConfigGroup.changed(from: before, to: after)
        write(rocketId, after, changed: changed, own: changed.union(extra), except: nil)
    }

    /// What `unitID` was read for, into its rocket: the `changed` groups take
    /// the board's values, the `vouched` ones become the rocket's own, and the
    /// rocket's other boards are owed the difference.
    func take(_ values: RocketProfile, changed: Set<ConfigGroup>, vouched: Set<ConfigGroup>,
              from unitID: String) {
        guard let rocketId = rocketOfBoard(unitID) else { return }
        write(rocketId, values, changed: changed, own: vouched, except: unitID)
    }

    // MARK: - Boards

    /// The rocket a board flies in now. nil = Unassigned.
    func rocketOfBoard(_ unitID: String) -> UUID? { boards[unitID]?.rocketId }

    /// The boards flying in a rocket, by hardware ID.
    func boards(in rocketId: UUID) -> [String] {
        boards.filter { $0.value.rocketId == rocketId }.map(\.key).sorted()
    }

    /// The rocket an Unassigned board was last in, while that rocket exists.
    func lastRocket(of unitID: String) -> UUID? { rocket(boards[unitID]?.lastRocketId)?.id }

    /// Why the app took the board out of its rocket, if it did so by itself.
    func unassignReason(of unitID: String) -> UnassignReason? { unassignReasons[unitID] }

    /// The groups the board has yet to confirm.
    func owed(to unitID: String) -> Set<ConfigGroup> { boards[unitID]?.owed ?? [] }

    /// The groups it was sent and its firmware does not have all of
    /// (`BoardRecord.tooOldFor`).
    func tooOldFor(_ unitID: String) -> Set<ConfigGroup> { boards[unitID]?.tooOldFor ?? [] }

    /// The name a flight downloaded from the board is filed under: its
    /// rocket's, else that of the rocket it was last in.
    func rocketName(ofBoard unitID: String) -> String? {
        rocket(rocketOfBoard(unitID) ?? lastRocket(of: unitID))?.name
    }

    /// Put a board in a rocket. It holds some other rocket's settings, whether
    /// or not it was here before, so it is owed every group the rocket owns.
    func moveBoard(_ unitID: String, to rocketId: UUID) {
        guard !unitID.isEmpty, let settings = settings(of: rocketId),
              rocketOfBoard(unitID) != rocketId else { return }
        var record = boards[unitID] ?? BoardRecord()
        record.rocketId = rocketId
        record.lastRocketId = nil
        record.owed = settings.owned
        record.tooOldFor = []
        // The question before the move said what the board is sent.
        record.pyroOver = .anything
        unassignReasons[unitID] = nil
        replaceBoard(unitID, record)
    }

    /// Take a board out of its rocket: it keeps the settings it holds, and
    /// nothing is read from it or sent to it until it is in a rocket again.
    func unassignBoard(_ unitID: String, reason: UnassignReason? = nil) {
        guard var record = boards[unitID], let rocketId = record.rocketId else { return }
        record.rocketId = nil
        record.lastRocketId = rocketId
        record.owed = []
        record.tooOldFor = []
        record.pyroOver = nil
        unassignReasons[unitID] = reason
        replaceBoard(unitID, record)
    }

    /// The board has confirmed `groups`, and its firmware does not have all of
    /// `tooOldFor`, some of them.
    func delivered(_ groups: Set<ConfigGroup>, to unitID: String, tooOldFor: Set<ConfigGroup> = []) {
        guard var record = boards[unitID], !record.owed.isDisjoint(with: groups) else { return }
        record.owed.subtract(groups)
        record.tooOldFor = record.tooOldFor.subtracting(groups).union(tooOldFor)
        if groups.contains(.pyro) { record.pyroOver = nil }
        replaceBoard(unitID, record)
    }

    /// The board has yet to confirm `groups`. `pyroHeld`: the pyro settings it
    /// is known to hold, if pyro is new among them.
    func owe(_ groups: Set<ConfigGroup>, to unitID: String, pyroHeld: [PyroChannelConfig]? = nil) {
        guard var record = boards[unitID], !groups.isSubset(of: record.owed) else { return }
        record.owe(groups, pyroHeld: pyroHeld)
        replaceBoard(unitID, record)
    }

    // MARK: - Pyro settings the phone has not seen

    /// What the board may be sent its rocket's pyro settings over
    /// (`BoardRecord.pyroOver`).
    func pyroOver(of unitID: String) -> PyroOver? { boards[unitID]?.pyroOver }

    /// The board is known to hold one of `settings` now: it reported them as a
    /// write of the rocket's went out, a person saw them and said to send, or
    /// they were written to it. Only while it is owed pyro.
    func pyroHeld(_ settings: [[PyroChannelConfig]], on unitID: String) {
        guard var record = boards[unitID], record.owed.contains(.pyro) else { return }
        let over = (record.pyroOver ?? PyroOver()).with(settings)
        guard over != record.pyroOver else { return }
        record.pyroOver = over
        replaceBoard(unitID, record)
    }

    /// The board was read while it is owed no pyro settings: it and its rocket
    /// agree on them, and what it was to be sent them over is settled.
    func pyroAgreed(_ unitID: String) {
        guard var record = boards[unitID], record.pyroOver != nil, !record.owed.contains(.pyro) else { return }
        record.pyroOver = nil
        replaceBoard(unitID, record)
    }

    /// A person keeps the pyro settings the board has, over the rocket's change
    /// that was waiting for it: the board is owed none, and is read like any
    /// board that was changed elsewhere.
    func keepPyro(ofBoard unitID: String) {
        guard var record = boards[unitID], record.owed.contains(.pyro) else { return }
        record.owed.remove(.pyro)
        record.pyroOver = nil
        replaceBoard(unitID, record)
    }

    /// Send All: a person sends the board every setting as shown, so each
    /// group that applies to a board of `family` becomes the rocket's own and
    /// is owed to the board. Pyro only when the rocket owns it or a channel is
    /// on: four channels off that nobody chose are not sent. Returns the groups.
    @discardableResult
    func sendAll(to unitID: String, family: BoardFamily?) -> Set<ConfigGroup> {
        guard let rocketId = rocketOfBoard(unitID), let settings = settings(of: rocketId) else { return [] }
        var groups = ConfigGroup.applying(to: family)
        if !settings.owned.contains(.pyro), !LegacySettings.isChosen(.pyro, in: settings) {
            groups.remove(.pyro)
        }
        write(rocketId, settings, changed: [], own: groups, except: nil)
        owe(groups, to: unitID)
        // A person sent them, whatever the board holds.
        if var record = boards[unitID], record.owed.contains(.pyro), record.pyroOver != .anything {
            record.pyroOver = .anything
            replaceBoard(unitID, record)
        }
        return groups
    }

    /// The board's saved calibrations.
    func calibrations(of unitID: String) -> (mag: MagCalData?, sensor: SensorCalData?) {
        (boards[unitID]?.magCal, boards[unitID]?.sensorCal)
    }

    /// Keep a calibration in the record of the board it was made on, whether
    /// or not the board is in a rocket. False: it was not kept. It is another
    /// board's, or it has a number no file can hold (NaN, infinity), and then
    /// no board could be saved.
    @discardableResult
    func saveMagCal(_ cal: MagCalData, for unitID: String) -> Bool {
        guard !unitID.isEmpty, cal.calibratedOnUnitID == unitID, Self.encoded(cal) != nil else { return false }
        var record = boards[unitID] ?? BoardRecord()
        record.magCal = cal
        replaceBoard(unitID, record)
        return true
    }

    /// The calibration screen hears that a magnetometer calibration is applied;
    /// `before` is what it had heard last. One that the user has just accepted
    /// was made in the rocket the board is in. Otherwise the board was only
    /// asked, and says which one it has: it is the saved one when the offset is
    /// that one's, and else nobody knows which rocket it was made in.
    func saveMagCal(applied status: MagCalStatus, after before: MagCalSubType?, for unitID: String) {
        var cal = MagCalData(status: status, unitID: unitID)
        // With its own date: opening the screen makes no new one.
        if boards[unitID]?.magCal?.hasOffset(of: cal) == true { return }
        if before == .review || before == .verifying { cal.rocketId = rocketOfBoard(unitID) }
        saveMagCal(cal, for: unitID)
    }

    /// The board's magnetometer calibration, where this phone was there when it
    /// was made: only then are its date and its rocket known. One that the
    /// phone read from the board has the date it was read, and no rocket.
    /// `heard`: what the board says now, which can be another one.
    func magCalMadeHere(_ unitID: String, heard: MagCalStatus? = nil) -> (at: Date, rocketId: UUID)? {
        guard let cal = boards[unitID]?.magCal, let rocketId = cal.rocketId else { return nil }
        if let heard, heard.subType == .applied, !cal.hasOffset(of: MagCalData(status: heard, unitID: unitID)) {
            return nil
        }
        return (cal.calibratedAt, rocketId)
    }

    /// `BoardCalibration.magNote` for a board whose own word is `value`, and
    /// whether the calibration is from another rocket than the one it is in.
    func magCalNote(_ unitID: String, _ value: Bool?, heard: MagCalStatus? = nil) -> (text: String, isElsewhere: Bool)? {
        guard value == true, let made = magCalMadeHere(unitID, heard: heard) else { return nil }
        let current = rocketOfBoard(unitID), isElsewhere = current != nil && current != made.rocketId
        return (BoardCalibration.magNote(date: made.at.formatted(date: .abbreviated, time: .omitted),
                                         rocket: rocket(made.rocketId)?.name,
                                         current: isElsewhere ? rocket(current)?.name : nil), isElsewhere)
    }

    /// For the question before the board is put in `rocketId` (nil: a new
    /// rocket): whether it has a magnetometer calibration that is not known to
    /// be from there, and the name of the rocket it is from, while that exists.
    func magCalElsewhere(_ unitID: String, than rocketId: UUID?) -> (isElsewhere: Bool, rocket: String?) {
        guard let cal = boards[unitID]?.magCal, cal.rocketId == nil || cal.rocketId != rocketId else {
            return (false, nil)
        }
        return (true, rocket(cal.rocketId)?.name)
    }

    @discardableResult
    func saveSensorCal(_ cal: SensorCalData, for unitID: String) -> Bool {
        guard !unitID.isEmpty, cal.calibratedOnUnitID == unitID, Self.encoded(cal) != nil else { return false }
        var record = boards[unitID] ?? BoardRecord()
        record.sensorCal = cal
        replaceBoard(unitID, record)
        return true
    }

    /// The settings of the rocket the board flies in, or nil. `holding`: only
    /// when they are what the board holds for that group, because the rocket
    /// owns it and the board is owed nothing of it.
    func profile(boundToUnitID unitID: String, holding group: ConfigGroup? = nil) -> RocketProfile? {
        guard let settings = settings(of: rocketOfBoard(unitID)) else { return nil }
        if let group, !settings.owned.contains(group) || owed(to: unitID).contains(group) { return nil }
        return settings
    }

    /// The same for the board that `baseStation` follows
    /// (`KnownDeviceStore.followedBoard`). nil when it is not one board's for
    /// sure, when the board has never been on a direct Bluetooth link (no
    /// record, so no unitID) or when it is in no rocket — never the ACTIVE
    /// rocket's settings, which belong to the board that is synced, or was last.
    func profile(ofBoardFollowedBy baseStation: BLEDevice, knownDevices: KnownDeviceStore,
                 holding group: ConfigGroup? = nil) -> RocketProfile? {
        guard let record = knownDevices.followedBoard(of: baseStation) else { return nil }
        return profile(boundToUnitID: record.unitID, holding: group)
    }

    // MARK: - The active rocket

    var activeRocket: Rocket? { rocket(activeId) }

    /// The active rocket's settings, or nil if there is none (valid empty state
    /// — the UI prompts the user to pick or create one).
    var activeProfile: RocketProfile? { settings(of: activeId) }

    /// Make `id` the active rocket and remember it. Nothing is sent.
    func setActive(_ id: UUID?) {
        defaults.set(id?.uuidString, forKey: Self.activeIdKey)
        if activeId != id { activeId = id }
    }

    /// No active rocket while a board in no rocket is the attached one. In
    /// memory only: `restoreActive` brings the remembered one back.
    func suspendActive() {
        if activeId != nil { activeId = nil }
    }

    func restoreActive() {
        let saved = defaults.string(forKey: Self.activeIdKey).flatMap(UUID.init(uuidString:))
        let id = rocket(saved)?.id
        if activeId != id { activeId = id }
    }

    // MARK: - Persistence

    private func rocketURL(_ id: UUID) -> URL { rocketsDir.appendingPathComponent("\(id.uuidString).json") }
    private func settingsURL(_ id: UUID) -> URL { settingsDir.appendingPathComponent("\(id.uuidString).json") }

    private static func encoded<T: Encodable>(_ value: T) -> Data? {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        return try? encoder.encode(value)
    }

    /// False: the file could not be written, and the old one is still there.
    @discardableResult
    private func save<T: Encodable>(_ value: T, to url: URL) -> Bool {
        guard let data = Self.encoded(value) else { return false }
        return (try? data.write(to: url, options: .atomic)) != nil
    }

    /// A rocket's settings, changed. `saveChanges` follows.
    private func replace(_ settings: RocketProfile) {
        guard let idx = profiles.firstIndex(where: { $0.id == settings.id }) else { return }
        var all = profiles
        all[idx] = settings
        profiles = Self.sorted(all)
        unsavedSettings.insert(settings.id)
    }

    /// The boards, changed: one write for all of them.
    private func replaceBoards(_ records: [String: BoardRecord]) {
        boards = records
        boardsToWrite = true
        saveChanges()
    }

    private func replaceBoard(_ unitID: String, _ record: BoardRecord) {
        var all = boards
        all[unitID] = record
        replaceBoards(all)
    }

    /// Write what is not in its file yet, so that the app can be stopped after
    /// any of the writes. The boards go before the settings, and no settings
    /// are written without them: the app then owes a board something it already
    /// has, which is harmless, while the other way round the board's next report
    /// would undo the edit. Only a new rocket's first settings go before the
    /// boards, and nothing is written without them: a board put in that rocket
    /// is sent nothing then (`boardsUnsaved`). A rocket goes last, after its
    /// settings, which it is never without. When all is written, the converted
    /// records of an older build are put away.
    private func saveChanges() {
        if saveFirstSettings() {
            if boardsToWrite { boardsToWrite = !save(boards, to: boardsURL) }
            if !boardsToWrite {
                for settings in profiles where unsavedSettings.contains(settings.id) {
                    if save(settings, to: settingsURL(settings.id)) { unsavedSettings.remove(settings.id) }
                }
                for rocket in rockets where unsavedRockets.subtracting(unsavedSettings).contains(rocket.id) {
                    if save(rocket, to: rocketURL(rocket.id)) { unsavedRockets.remove(rocket.id) }
                }
                if unsavedSettings.isEmpty && unsavedRockets.isEmpty { putConvertedRecordsAway() }
            }
        }
        publishUnsaved()
    }

    /// The settings of the rockets that have no settings file yet. False: one
    /// could not be written.
    private func saveFirstSettings() -> Bool {
        for settings in profiles where unsavedSettings.contains(settings.id)
            && !FileManager.default.fileExists(atPath: settingsURL(settings.id).path) {
            guard save(settings, to: settingsURL(settings.id)) else { return false }
            unsavedSettings.remove(settings.id)
        }
        return true
    }

    private func publishUnsaved() {
        if boardsUnsaved != boardsToWrite { boardsUnsaved = boardsToWrite }
        let changes = !unsavedSettings.isEmpty || !unsavedRockets.isEmpty
        if changesUnsaved != changes { changesUnsaved = changes }
    }

    /// Try once more what could not be written: there may be room again.
    func saveAgain() { saveChanges() }

    private func sortRockets() {
        rockets.sort { $0.name.localizedCaseInsensitiveCompare($1.name) == .orderedAscending }
    }

    private func sortProfiles() { profiles = Self.sorted(profiles) }

    private static func sorted(_ profiles: [RocketProfile]) -> [RocketProfile] {
        profiles.sorted { $0.name.localizedCaseInsensitiveCompare($1.name) == .orderedAscending }
    }

    /// Make `name` unique among the rockets by appending " 2", " 3", …: it is
    /// all that tells them apart where one is picked. `besides`: the one that is
    /// renamed, whose own name does not count.
    private func dedupedRocketName(_ name: String, besides id: UUID? = nil) -> String {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let base = trimmed.isEmpty ? "Rocket" : trimmed
        let existing = Set(rockets.filter { $0.id != id }.map(\.name))
        guard existing.contains(base) else { return base }
        var n = 2
        while existing.contains("\(base) \(n)") { n += 1 }
        return "\(base) \(n)"
    }

    /// Every record in `dir`, the unreadable and foreign files skipped.
    private static func records<T: Decodable>(_ type: T.Type, in dir: URL) -> [(url: URL, record: T)] {
        let urls = (try? FileManager.default.contentsOfDirectory(
            at: dir, includingPropertiesForKeys: nil)) ?? []
        let decoder = JSONDecoder()
        return urls.filter { $0.pathExtension == "json" }.compactMap { url in
            guard let data = try? Data(contentsOf: url),
                  let record = try? decoder.decode(type, from: data) else { return nil }
            return (url, record)
        }
    }

    /// A value that reads as nil when it is not one, so that one bad entry
    /// costs one board and not the file.
    private struct Lossy<T: Decodable>: Decodable {
        let value: T?
        init(from decoder: Decoder) throws { value = try? T(from: decoder) }
    }

    private func load(boardFamily: (String) -> BoardFamily?) {
        rockets = Self.records(Rocket.self, in: rocketsDir).map(\.record)
        sortRockets()
        var settings = Self.records(RocketProfile.self, in: settingsDir).map(\.record)
        if let data = try? Data(contentsOf: boardsURL),
           let records = try? JSONDecoder().decode([String: Lossy<BoardRecord>].self, from: data) {
            boards = records.compactMapValues(\.value)
        }

        // Forget in My Devices left a board in its rocket until 2026-12-22, and
        // still does in an older build that is run in between.
        let recorded = KnownDeviceStore.storedUnitIDs(defaults: defaults)
        let isForgotten = { (unitID: String) in recorded?.contains(unitID) == false }

        convertOlderBuild(&settings, boardFamily: boardFamily, isForgotten: isForgotten)

        // The rocket's file has the say about its name and recovery. Settings
        // whose rocket is not there are left where they are.
        for i in rockets.indices {
            // Kept before the two heights were one, or by an older build since.
            let before = rockets[i]
            Self.follow(settings.first { $0.id == before.id }?.pyroMain, &rockets[i])
            if rockets[i] != before { unsavedRockets.insert(before.id) }
        }
        profiles = Self.sorted(rockets.map { rocket in
            var own = settings.first { $0.id == rocket.id } ?? .makeDefault(name: rocket.name)
            own.id = rocket.id
            Self.copyRocketFields(rocket, into: &own)
            return own
        })

        // A board naming a rocket that is not there is in none. Nor is one that
        // was forgotten: no screen could take it out, and what the rocket's
        // boards are yet to be sent would wait for it. One is owed only what its
        // rocket owns: the app may have been stopped between the two writes of
        // an edit.
        var whole = boards
        for (unitID, var record) in boards {
            if let id = record.rocketId, rocket(id) == nil || isForgotten(unitID) {
                record.rocketId = nil
                record.lastRocketId = rocket(id)?.id
            }
            record.owed.formIntersection(record.rocketId.map(owned(by:)) ?? [])
            if record.rocketId == nil {
                record.pyroOver = nil
            } else if record.owed.contains(.pyro) {
                // A change that waited when a build from before 2026-12-29 was
                // last run: sent, as that build would have sent it.
                record.pyroOver = record.pyroOver ?? .anything
            } else if record.pyroOver?.any != true {
                record.pyroOver = nil
            }
            whole[unitID] = record
        }
        if whole != boards { replaceBoards(whole) }
        saveChanges()

        restoreActive()
    }

    // MARK: - Stores from an older build

    /// Convert every rocket that has no settings file, once, from its old
    /// records, and make a record for every board they or the old board map
    /// name. The new files are written before the old ones are moved away
    /// (`saveChanges`), and until they are, the next start does it again: a board
    /// may have to be asked about then, but nothing is lost. The records of a
    /// rocket that is not there (its file cannot be read) stay for the day it
    /// is. Nothing to convert: nothing changes on disk.
    private func convertOlderBuild(_ settings: inout [RocketProfile], boardFamily: (String) -> BoardFamily?,
                                   isForgotten: (String) -> Bool) {
        var legacy = Self.records(LegacySettings.self, in: legacyDir)
        if legacy.isEmpty && settings.isEmpty, let record = legacySettingsFromDefaults() {
            legacy = [record]
        }
        migrateToRocketsIfNeeded(&legacy)

        let map = (defaults.dictionary(forKey: Self.legacyRocketOfBoardKey) as? [String: String] ?? [:])
            .compactMapValues(UUID.init(uuidString:))
        let boardsBefore = boards

        // An older build that was run since has read the board as another
        // rocket's, or put it there: its record of that is new, the ones
        // converted before are no longer here. The board may hold that rocket's
        // settings by now, so it is asked about.
        for record in legacy.map(\.record) {
            guard let unitID = record.unitID, let there = rocket(record.rocketId)?.id, map[unitID] == there,
                  let now = boards[unitID]?.rocketId, now != there else { continue }
            boards[unitID]?.rocketId = nil
            boards[unitID]?.lastRocketId = there
            boards[unitID]?.owed = []
        }

        // The boards of the old map that have no record yet: in their rocket
        // when it is converted now (below), else asked about. A forgotten one is
        // not in it any more: its settings count last, so the rocket has them
        // only where no board in use says otherwise.
        let unrecorded = map.filter { boards[$0.key] == nil }
        for (unitID, rocketId) in unrecorded {
            boards[unitID] = BoardRecord(lastRocketId: rocket(rocketId)?.id)
        }
        for rocket in rockets where !FileManager.default.fileExists(atPath: settingsURL(rocket.id).path) {
            let converted = ConvertedRocket(
                rocket: rocket,
                records: legacy.map(\.record).filter { $0.rocketId == rocket.id },
                boards: unrecorded.filter { $0.value == rocket.id && !isForgotten($0.key) }.map(\.key).sorted(),
                family: boardFamily)
            for (unitID, owed) in converted.staying {
                // What that build kept waiting is sent as it sent it: it kept
                // nothing of what the board held before.
                boards[unitID] = BoardRecord(rocketId: rocket.id, owed: owed, pyroOver: .anything)
            }
            for unitID in converted.leaving { unassignReasons[unitID] = .differed }
            settings.append(converted.settings)
            unsavedSettings.insert(rocket.id)
        }

        // Each calibration goes to the board it was made on, the magnetometer's
        // with the rocket it was kept for; the newest stays.
        for record in legacy.map(\.record) {
            if let unitID = record.unitID, boards[unitID] == nil { boards[unitID] = BoardRecord() }
            if var cal = record.magCal, !cal.calibratedOnUnitID.isEmpty {
                cal.rocketId = record.rocketId
                let kept = boards[cal.calibratedOnUnitID, default: BoardRecord()].magCal
                if kept.map({ $0.calibratedAt < cal.calibratedAt }) ?? true {
                    boards[cal.calibratedOnUnitID, default: BoardRecord()].magCal = cal
                }
            }
            if let cal = record.sensorCal, !cal.calibratedOnUnitID.isEmpty {
                let kept = boards[cal.calibratedOnUnitID, default: BoardRecord()].sensorCal
                if kept.map({ $0.calibratedAt < cal.calibratedAt }) ?? true {
                    boards[cal.calibratedOnUnitID, default: BoardRecord()].sensorCal = cal
                }
            }
        }
        if boards != boardsBefore { boardsToWrite = true }

        // The active rocket is the old active settings' one.
        if defaults.string(forKey: Self.activeIdKey) == nil,
           let old = defaults.string(forKey: Self.legacyActiveIdKey),
           let rocketId = legacy.first(where: { $0.record.values.id.uuidString == old })?.record.rocketId {
            defaults.set(rocketId.uuidString, forKey: Self.activeIdKey)
        }
        convertedRecords = legacy.filter { rocket($0.record.rocketId) != nil }.map(\.url)
    }

    /// Move them where no build looks for them. An older build run afterwards
    /// finds its rockets and no settings, so it reads each board and sends
    /// nothing.
    private func putConvertedRecordsAway() {
        guard !convertedRecords.isEmpty else { return }
        let folder = legacyDir.appendingPathComponent(Self.convertedFolder, isDirectory: true)
        try? FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
        for file in convertedRecords {
            let target = folder.appendingPathComponent(file.lastPathComponent)
            try? FileManager.default.removeItem(at: target)
            try? FileManager.default.moveItem(at: file, to: target)
        }
        convertedRecords = []
    }

    /// Once: every record from before rockets becomes a rocket with the same id
    /// (pre-flight checklists are keyed by it), and stays its board's settings
    /// in that rocket, or its starting settings when it had no board. A board
    /// named by several uses the most recently updated.
    private func migrateToRocketsIfNeeded(_ legacy: inout [(url: URL, record: LegacySettings)]) {
        guard !defaults.bool(forKey: Self.rocketsMigratedKey) else { return }
        defer { defaults.set(true, forKey: Self.rocketsMigratedKey) }
        var newest: [String: RocketProfile] = [:]
        for idx in legacy.indices where legacy[idx].record.rocketId == nil {
            let p = legacy[idx].record.values
            if rocket(p.id) == nil {
                let r = Rocket(migrating: p)
                rockets.append(r)
                if !save(r, to: rocketURL(r.id)) { unsavedRockets.insert(r.id) }
            }
            legacy[idx].record.rocketId = p.id
            if let unit = legacy[idx].record.unitID {
                legacy[idx].record.boardReadAt = p.updatedAt
                if newest[unit].map({ $0.updatedAt < p.updatedAt }) ?? true { newest[unit] = p }
            }
            save(legacy[idx].record, to: legacy[idx].url)
        }
        sortRockets()
        var map = defaults.dictionary(forKey: Self.legacyRocketOfBoardKey) as? [String: String] ?? [:]
        for (unit, p) in newest where map[unit] == nil { map[unit] = p.id.uuidString }
        defaults.set(map, forKey: Self.legacyRocketOfBoardKey)
    }

    /// The global `@AppStorage` settings of the builds before #132, as one
    /// record named "Default", so that tuning is not lost.  Once (guarded by
    /// `migratedKey`); nil on a fresh install, which has none.
    private func legacySettingsFromDefaults() -> (url: URL, record: LegacySettings)? {
        guard !defaults.bool(forKey: Self.migratedKey) else { return nil }
        defer { defaults.set(true, forKey: Self.migratedKey) }
        guard hasLegacySettings() else { return nil }

        var p = RocketProfile.makeDefault(name: "Default")

        if defaults.object(forKey: "servoControlEnabled") != nil {
            p.servoControlEnabled = defaults.bool(forKey: "servoControlEnabled")
        }
        if defaults.object(forKey: "gainScheduleEnabled") != nil {
            p.gainScheduleEnabled = defaults.bool(forKey: "gainScheduleEnabled")
        }
        if defaults.object(forKey: "useAngleControl") != nil {
            p.useAngleControl = defaults.bool(forKey: "useAngleControl")
        }
        if defaults.object(forKey: "guidanceEnabled") != nil {
            p.flightStabilizationEnabled = defaults.bool(forKey: "guidanceEnabled")
        }
        if defaults.object(forKey: "rollDelayMs") != nil {
            p.rollDelayMs = UInt16(clamping: Int(defaults.double(forKey: "rollDelayMs")))
        }
        if defaults.object(forKey: "cameraType") != nil {
            p.cameraType = UInt8(clamping: defaults.integer(forKey: "cameraType"))
        }

        if let v = legacyInt16("servoBias1") { p.servoBias1 = v }
        if let v = legacyInt16("servoBias2") { p.servoBias2 = v }
        if let v = legacyInt16("servoBias3") { p.servoBias3 = v }
        if let v = legacyInt16("servoBias4") { p.servoBias4 = v }
        if let v = legacyInt16("servoHz")    { p.servoHz    = v }
        if let v = legacyInt16("servoMinUs") { p.servoMinUs = v }
        if let v = legacyInt16("servoMaxUs") { p.servoMaxUs = v }

        if let v = legacyFloat("pidKp")     { p.pidKp     = v }
        if let v = legacyFloat("pidKi")     { p.pidKi     = v }
        if let v = legacyFloat("pidKd")     { p.pidKd     = v }
        if let v = legacyFloat("pidMinCmd") { p.pidMinCmd = v }
        if let v = legacyFloat("pidMaxCmd") { p.pidMaxCmd = v }

        p.rollWaypoints = legacyRollWaypoints()

        let record = LegacySettings(values: p)
        let url = legacyDir.appendingPathComponent("\(p.id.uuidString).json")
        try? FileManager.default.createDirectory(at: legacyDir, withIntermediateDirectories: true)
        save(record, to: url)
        defaults.set(p.id.uuidString, forKey: Self.legacyActiveIdKey)
        return (url, record)
    }

    private func hasLegacySettings() -> Bool {
        let probe = ["pidKp", "servoBias1", "rollProfileJSON", "cameraType",
                     "useAngleControl", "servoHz"]
        return probe.contains { defaults.object(forKey: $0) != nil }
    }

    private func legacyInt16(_ key: String) -> Int16? {
        guard defaults.object(forKey: key) != nil else { return nil }
        return Int16(clamping: Int(defaults.double(forKey: key).rounded()))
    }

    private func legacyFloat(_ key: String) -> Float? {
        guard defaults.object(forKey: key) != nil else { return nil }
        return Float(defaults.double(forKey: key))
    }

    /// Decode the legacy `rollProfileJSON` blob — an array of [time, angle,
    /// mode] string triples (older builds wrote [time, angle] pairs).
    private func legacyRollWaypoints() -> [RollWaypoint] {
        guard let json = defaults.string(forKey: "rollProfileJSON"),
              let data = json.data(using: .utf8),
              let decoded = try? JSONDecoder().decode([[String]].self, from: data)
        else { return [] }
        return decoded.map { entry in
            let t = entry.count > 0 ? (Float(entry[0]) ?? 0) : 0
            let a = entry.count > 1 ? (Float(entry[1]) ?? 0) : 0
            let m = entry.count > 2 ? (UInt8(entry[2]) ?? 0) : 0
            return RollWaypoint(timeSeconds: t, angleDeg: a,
                                mode: RollSegmentMode(rawValue: m) ?? .angle)
        }
    }
}

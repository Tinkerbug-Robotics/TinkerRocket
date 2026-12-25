//
//  RocketProfileStore.swift
//  TinkerRocketApp
//
//  Owns the rockets, each board's settings inside them (RocketProfile), the
//  rocket each board was last in, and the active selection (#132; rockets and
//  devices: docs/plans/rockets-and-devices.md).
//
//  Since rockets, a RocketProfile is one board's settings inside one rocket
//  (`rocketId` + `lastUsedUnitID`), or a rocket's starting settings (no
//  board). "Profile" in the older comments below means that.
//
//  Persistence is one JSON file per profile under Application Support
//  (RocketProfiles/<uuid>.json) plus the active id in UserDefaults.  One
//  file per profile keeps each write small and means a single corrupt file
//  can't take down the whole set — it's skipped on load and the rest
//  survive.  The directory + UserDefaults are injectable so the store can
//  be unit-tested against a temp dir without touching the real app state.
//

import Foundation
import Combine

final class RocketProfileStore: ObservableObject {
    // Workaround for swiftlang/swift#87316: with SWIFT_DEFAULT_ACTOR_ISOLATION
    // = MainActor, the implicit isolated deinit routes through the runtime's
    // back-deploy shim (swift_task_deinitOnExecutorMainActorBackDeploy), which
    // aborts with "pointer being freed was not allocated" when the object is
    // deallocated inside a synchronous XCTest. This class has no deinit-time
    // logic, so skipping the executor hop is free — and it un-crashes every
    // test that creates and tears down an instance.
    nonisolated deinit {}

    @Published private(set) var profiles: [RocketProfile] = []
    @Published private(set) var activeId: UUID?
    /// Every rocket, sorted by name.
    @Published private(set) var rockets: [Rocket] = []
    /// unitID → the rocket that board was last in, so the one whose settings it
    /// uses when it connects.
    @Published private(set) var rocketOfBoardMap: [String: UUID] = [:]

    private let dir: URL
    private let rocketsDir: URL
    private let defaults: UserDefaults

    private static let activeIdKey = "activeRocketProfileId"
    private static let migratedKey = "rocketProfilesMigratedV1"
    private static let rocketOfBoardKey = "rocketOfBoard.v1"
    private static let rocketsMigratedKey = "rocketsMigratedV2"

    /// The active profile, or nil if none is selected (valid empty state —
    /// the UI prompts the user to pick or create one).
    var activeProfile: RocketProfile? {
        guard let id = activeId else { return nil }
        return profiles.first { $0.id == id }
    }

    /// The settings a board flies with: its settings set in the rocket it was
    /// last in, or else the most recently updated set naming it (a store from
    /// before rockets, or a map entry lost with its rocket).
    func profile(boundToUnitID unitID: String) -> RocketProfile? {
        guard !unitID.isEmpty else { return nil }
        if let rid = rocketOfBoardMap[unitID], let s = settings(rocketId: rid, unitID: unitID) {
            return s
        }
        return Self.profile(boundToUnitID: unitID, in: profiles)
    }

    static func profile(boundToUnitID unitID: String,
                        in profiles: [RocketProfile]) -> RocketProfile? {
        guard !unitID.isEmpty else { return nil }
        return profiles.filter { $0.lastUsedUnitID == unitID }
            .max { $0.updatedAt < $1.updatedAt }
    }

    /// The profile for a rocket heard through a base station: the unit ID it
    /// relays (`relayedID`), or else (network, rocket ID) and the relayed
    /// name, names the registry record, and that record's unitID names the
    /// bound profile. nil when the rocket has never been on a direct Bluetooth
    /// link (no record, so no unitID) or that board has no profile — never the
    /// ACTIVE profile, which belongs to whichever rocket was connected last.
    func profile(networkID: UInt8, rocketID: UInt8, name: String? = nil,
                 relayedID: String? = nil,
                 knownDevices: KnownDeviceStore) -> RocketProfile? {
        guard let rec = knownDevices.rocket(networkID: networkID, rocketID: rocketID, name: name,
                                            relayedID: relayedID)
        else { return nil }
        return profile(boundToUnitID: rec.unitID)
    }

    /// `directory` (tests) also holds the rockets, in a `Rockets` subfolder.
    init(directory: URL? = nil, defaults: UserDefaults = .standard) {
        self.defaults = defaults
        if let directory {
            self.dir = directory
            self.rocketsDir = directory.appendingPathComponent("Rockets", isDirectory: true)
        } else {
            let base = FileManager.default.urls(for: .applicationSupportDirectory,
                                                in: .userDomainMask)[0]
            self.dir = base.appendingPathComponent("RocketProfiles", isDirectory: true)
            self.rocketsDir = base.appendingPathComponent("Rockets", isDirectory: true)
        }
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        try? FileManager.default.createDirectory(at: rocketsDir, withIntermediateDirectories: true)

        load()
        loadRockets()
        migrateLegacyIfNeeded()
        migrateToRocketsIfNeeded()
        reconcileActiveId()
    }

    // MARK: - CRUD

    /// Create a rocket with factory-default starting settings and return the
    /// settings. Does not change the active selection.
    @discardableResult
    func add(name: String) -> RocketProfile {
        let rocket = addRocket(name: name)
        var profile = RocketProfile.makeDefault(name: rocket.name)
        profile.rocketId = rocket.id
        profiles.append(profile)
        sortProfiles()
        save(profile)
        return profile
    }

    /// Deep-copy an existing profile under a new id + "(copy)" name.  The
    /// mag cal is intentionally NOT copied: cal is tied to a physical board,
    /// so a duplicate (likely for a different airframe) starts uncalibrated.
    /// Since rockets: duplicates the settings set's rocket (duplicateRocket)
    /// and returns the copy's starting settings.
    @discardableResult
    func duplicate(_ id: UUID) -> RocketProfile? {
        guard let src = profiles.first(where: { $0.id == id }),
              let rid = src.rocketId, let copy = duplicateRocket(rid) else { return nil }
        return startingSettings(of: copy.id)
    }

    /// Since rockets: renames the settings set's rocket, which every settings
    /// set in it follows.
    func rename(_ id: UUID, to newName: String) {
        if let rid = profiles.first(where: { $0.id == id })?.rocketId, rocket(rid) != nil {
            renameRocket(rid, to: newName)
        } else {
            update(id) { $0.name = newName }
        }
    }

    /// #1043: the id `delete(_:)` fell back to when it removed the ACTIVE
    /// profile.
    ///
    /// The fallback keeps the UI on something, but it is not a user choice —
    /// `profiles` is name-sorted, so the successor is the alphabetically first
    /// profile, not one the operator picked. `ActiveRocketSyncer` subscribes to
    /// `$activeId` and treats any change as the explicit "make this rocket fly
    /// these settings" act, so without this marker a swipe-to-delete at the pad
    /// pushed another airframe's gains, fin layout, IMU orientation and PYRO
    /// TRIGGER MODES to the connected board and rebound the board to it.
    ///
    /// Consumed by the syncer through the same seam it already uses for its own
    /// late bind (`selfSelectedProfileId`).
    private(set) var deleteFallbackActiveId: UUID?

    /// Consume the marker. Idempotent.
    func clearDeleteFallbackMarker() {
        deleteFallbackActiveId = nil
    }

    func delete(_ id: UUID) {
        profiles.removeAll { $0.id == id }
        try? FileManager.default.removeItem(at: fileURL(id))
        if activeId == id {
            let successor = profiles.first?.id
            // Set BEFORE the assignment: `activeId` is @Published, so the
            // syncer's subscriber runs synchronously off setActive and has to
            // see the marker already in place.
            deleteFallbackActiveId = successor
            setActive(successor)
        }
    }

    /// Make `id` the settings `unitID` flies with: it names the board, and the
    /// board's rocket becomes this settings set's rocket.
    ///
    /// Before rockets this released every other profile claiming the board,
    /// because a board could have only one (bench-caught on #915: the lookup
    /// then picked by name). A board now has a settings set in each rocket it
    /// flies in, so the others stay; the map says which one it uses, and a
    /// second set for the board in the SAME rocket is what gets released.
    func bind(_ id: UUID, toUnitID unitID: String) {
        guard !unitID.isEmpty, let p = profiles.first(where: { $0.id == id }) else { return }
        for other in profiles where other.lastUsedUnitID == unitID && other.id != id
            && other.rocketId == p.rocketId {
            update(other.id) { $0.lastUsedUnitID = nil }
        }
        update(id) { $0.lastUsedUnitID = unitID }
        if let rid = p.rocketId { setRocketOfBoard(unitID, rid) }
    }

    func setActive(_ id: UUID?) {
        // #1043: an explicit setActive is a user choice by definition, so any
        // pending delete-fallback marker for a DIFFERENT id is stale. delete()
        // sets the marker to the same id it is about to pass here, so this does
        // not clear its own.
        if deleteFallbackActiveId != id { deleteFallbackActiveId = nil }
        activeId = id
        persistActiveId()
    }

    /// Mutate a profile in place, bump `updatedAt`, and persist it.  All
    /// edits funnel through here so persistence + the timestamp can't be
    /// forgotten at a call site.
    func update(_ id: UUID, _ mutate: (inout RocketProfile) -> Void) {
        guard let idx = profiles.firstIndex(where: { $0.id == id }) else { return }
        mutate(&profiles[idx])
        profiles[idx].updatedAt = Date()
        sortProfiles()
        // Re-find: sort may have moved it.
        if let p = profiles.first(where: { $0.id == id }) { save(p) }
    }

    // MARK: - Rockets (docs/plans/rockets-and-devices.md)

    func rocket(_ id: UUID?) -> Rocket? {
        guard let id else { return nil }
        return rockets.first { $0.id == id }
    }

    /// The rocket of the active settings set: the connected board's rocket.
    var activeRocket: Rocket? { rocket(activeProfile?.rocketId) }

    /// The boards' settings sets in a rocket, by board id.
    func boardSettings(in rocketId: UUID) -> [RocketProfile] {
        profiles.filter { $0.rocketId == rocketId && $0.lastUsedUnitID != nil }
            .sorted { ($0.lastUsedUnitID ?? "") < ($1.lastUsedUnitID ?? "") }
    }

    /// The rocket's starting settings (no board yet), if it has any.
    func startingSettings(of rocketId: UUID) -> RocketProfile? {
        profiles.first { $0.rocketId == rocketId && $0.lastUsedUnitID == nil }
    }

    func settings(rocketId: UUID, unitID: String) -> RocketProfile? {
        profiles.first { $0.rocketId == rocketId && $0.lastUsedUnitID == unitID }
    }

    /// The rockets a board has settings in.
    func rockets(containing unitID: String) -> [Rocket] {
        let ids = Set(profiles.filter { $0.lastUsedUnitID == unitID }.compactMap(\.rocketId))
        return rockets.filter { ids.contains($0.id) }
    }

    /// The rocket a board was last in.
    func rocketOfBoard(_ unitID: String) -> UUID? { rocketOfBoardMap[unitID] }

    @discardableResult
    func addRocket(name: String) -> Rocket {
        let rocket = Rocket(name: dedupedRocketName(name))
        rockets.append(rocket)
        sortRockets()
        saveRocket(rocket)
        return rocket
    }

    func renameRocket(_ id: UUID, to newName: String) {
        let name = newName.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !name.isEmpty else { return }
        updateRocket(id) { $0.name = name }
    }

    /// Mutate a rocket, bump `updatedAt` and persist. Its settings sets carry
    /// a copy of its name and recovery (screens, flight records, the voice
    /// callouts, the landing predictor and Drift Cast read them off the active
    /// settings), so an edit reaches them too.
    func updateRocket(_ id: UUID, _ mutate: (inout Rocket) -> Void) {
        guard let idx = rockets.firstIndex(where: { $0.id == id }) else { return }
        mutate(&rockets[idx])
        rockets[idx].updatedAt = Date()
        let rocket = rockets[idx]
        sortRockets()
        saveRocket(rocket)
        for p in profiles where p.rocketId == id && !Self.carries(rocket, p) {
            update(p.id) { Self.copyRocketFields(rocket, into: &$0) }
        }
    }

    /// The rocket's name and recovery, as its settings sets carry them.
    static func copyRocketFields(_ r: Rocket, into p: inout RocketProfile) {
        p.name = r.name
        p.drogueRateFps = r.drogueRateFps
        p.mainRateFps = r.mainRateFps
        p.mainDeployAltAglFt = r.mainDeployAltAglFt
    }

    private static func carries(_ r: Rocket, _ p: RocketProfile) -> Bool {
        var probe = p
        copyRocketFields(r, into: &probe)
        return probe == p
    }

    /// Delete a rocket, its settings sets, and the map entries naming it (those
    /// boards are asked for a rocket at their next connection). The caller
    /// removes its pre-flight checklist (PreflightStore is separate).
    func deleteRocket(_ id: UUID) {
        let wasActive = activeProfile?.rocketId == id
        for p in profiles where p.rocketId == id {
            profiles.removeAll { $0.id == p.id }
            try? FileManager.default.removeItem(at: fileURL(p.id))
        }
        rockets.removeAll { $0.id == id }
        try? FileManager.default.removeItem(at: rocketFileURL(id))
        let boards = rocketOfBoardMap.filter { $0.value == id }.map(\.key)
        for unit in boards { rocketOfBoardMap[unit] = nil }
        persistRocketOfBoard()
        // No fallback to another rocket's settings: nothing is pushed off a
        // delete (#1043), and the connected board, if any, is asked again.
        if wasActive { setActive(nil) }
    }

    /// A new rocket like `id`: notes and recovery copied, "<name> copy". Its
    /// starting settings are the source's starting settings, or else its first
    /// board's settings, without the board or its calibrations. No boards.
    @discardableResult
    func duplicateRocket(_ id: UUID) -> Rocket? {
        guard let src = rocket(id) else { return nil }
        let copy = addRocket(name: "\(src.name) copy")
        updateRocket(copy.id) { r in
            r.notes = src.notes
            r.drogueRateFps = src.drogueRateFps
            r.mainRateFps = src.mainRateFps
            r.mainDeployAltAglFt = src.mainDeployAltAglFt
            r.apogeeAglFt = src.apogeeAglFt
        }
        if let template = startingSettings(of: id) ?? boardSettings(in: id).first {
            var s = template
            s.id = UUID()
            s.name = copy.name
            s.rocketId = copy.id
            s.lastUsedUnitID = nil
            s.magCal = nil
            s.sensorCal = nil
            s.pendingGroups = []
            s.boardReadAt = nil
            s.createdAt = Date()
            s.updatedAt = Date()
            profiles.append(s)
            sortProfiles()
            save(s)
        }
        return rocket(copy.id)
    }

    /// The board's settings set in a rocket, created if missing: from the
    /// rocket's starting settings when it has some (they become this board's,
    /// every group owed to it), otherwise factory defaults never read from a
    /// board. Does not move the board.
    @discardableResult
    func addBoard(_ unitID: String, to rocketId: UUID) -> RocketProfile? {
        guard !unitID.isEmpty, let r = rocket(rocketId) else { return nil }
        if let existing = settings(rocketId: rocketId, unitID: unitID) { return existing }
        if let start = startingSettings(of: rocketId) {
            update(start.id) {
                $0.lastUsedUnitID = unitID
                $0.pendingGroups = ConfigGroup.allCases.map(\.rawValue)
                // Calibrations are per board: whatever came with the starting
                // settings was taken on some other board.
                $0.magCal = nil
                $0.sensorCal = nil
            }
            return profiles.first { $0.id == start.id }
        }
        var p = RocketProfile.makeDefault(name: r.name)
        Self.copyRocketFields(r, into: &p)
        p.rocketId = rocketId
        p.lastUsedUnitID = unitID
        profiles.append(p)
        sortProfiles()
        save(p)
        return p
    }

    /// Put a board in a rocket: add it if needed and make this the rocket it
    /// uses. Its settings there were made or last read before it left, so the
    /// board still holds the old rocket's: every group becomes owed. A set
    /// never read from a board is read from it instead.
    func moveBoard(_ unitID: String, to rocketId: UUID) {
        guard let s = addBoard(unitID, to: rocketId) else { return }
        if rocketOfBoardMap[unitID] != rocketId, s.boardReadAt != nil {
            update(s.id) { $0.pendingGroups = ConfigGroup.allCases.map(\.rawValue) }
        }
        setRocketOfBoard(unitID, rocketId)
    }

    /// Take a board out of a rocket: its settings there are deleted, and if
    /// this was the rocket it uses, it has none until it is put in one.
    func removeBoard(_ unitID: String, from rocketId: UUID) {
        guard let s = settings(rocketId: rocketId, unitID: unitID) else { return }
        let wasActive = activeId == s.id
        profiles.removeAll { $0.id == s.id }
        try? FileManager.default.removeItem(at: fileURL(s.id))
        if rocketOfBoardMap[unitID] == rocketId {
            rocketOfBoardMap[unitID] = nil
            persistRocketOfBoard()
        }
        if wasActive { setActive(nil) }
    }

    /// Edit a settings set whose board is not connected in its rocket: saved,
    /// and every group the edit changed is queued for the board's next
    /// connection there.
    func updateOffline(_ id: UUID, _ mutate: (inout RocketProfile) -> Void) {
        guard let before = profiles.first(where: { $0.id == id }) else { return }
        update(id) { p in
            mutate(&p)
            let changed = ConfigGroup.changed(from: before, to: p).map(\.rawValue)
            p.pendingGroups += changed.filter { !p.pendingGroups.contains($0) }
        }
    }

    /// The board just took these settings (read or sent): nothing is owed.
    func markSyncedWithBoard(_ id: UUID) {
        update(id) {
            $0.pendingGroups = []
            $0.boardReadAt = Date()
        }
    }

    private func setRocketOfBoard(_ unitID: String, _ rocketId: UUID) {
        guard rocketOfBoardMap[unitID] != rocketId else { return }
        rocketOfBoardMap[unitID] = rocketId
        persistRocketOfBoard()
    }

    // MARK: - Persistence

    private func rocketFileURL(_ id: UUID) -> URL {
        rocketsDir.appendingPathComponent("\(id.uuidString).json")
    }

    private func loadRockets() {
        let urls = (try? FileManager.default.contentsOfDirectory(
            at: rocketsDir, includingPropertiesForKeys: nil)) ?? []
        let decoder = JSONDecoder()
        rockets = urls.filter { $0.pathExtension == "json" }.compactMap {
            guard let data = try? Data(contentsOf: $0) else { return nil }
            return try? decoder.decode(Rocket.self, from: data)
        }
        sortRockets()
        if let raw = defaults.dictionary(forKey: Self.rocketOfBoardKey) as? [String: String] {
            rocketOfBoardMap = raw.compactMapValues { UUID(uuidString: $0) }
        }
    }

    private func saveRocket(_ rocket: Rocket) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        guard let data = try? encoder.encode(rocket) else { return }
        try? data.write(to: rocketFileURL(rocket.id), options: .atomic)
    }

    private func persistRocketOfBoard() {
        defaults.set(rocketOfBoardMap.mapValues(\.uuidString), forKey: Self.rocketOfBoardKey)
    }

    private func sortRockets() {
        rockets.sort { $0.name.localizedCaseInsensitiveCompare($1.name) == .orderedAscending }
    }

    private func dedupedRocketName(_ name: String) -> String {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let base = trimmed.isEmpty ? "Rocket" : trimmed
        let existing = Set(rockets.map { $0.name })
        guard existing.contains(base) else { return base }
        var n = 2
        while existing.contains("\(base) \(n)") { n += 1 }
        return "\(base) \(n)"
    }

    /// Once: every profile from before rockets becomes a rocket with the same
    /// id (pre-flight checklists are keyed by it), holding that profile as its
    /// board's settings, or as its starting settings when it had no board. A
    /// board claimed by several profiles uses the most recently updated, the
    /// rule the connect-time lookup already applied.
    private func migrateToRocketsIfNeeded() {
        guard !defaults.bool(forKey: Self.rocketsMigratedKey) else { return }
        defer { defaults.set(true, forKey: Self.rocketsMigratedKey) }
        var newest: [String: RocketProfile] = [:]
        for idx in profiles.indices where profiles[idx].rocketId == nil {
            let p = profiles[idx]
            if rocket(p.id) == nil {
                let r = Rocket(migrating: p)
                rockets.append(r)
                saveRocket(r)
            }
            // Not through update(): the dates are the user's, not ours.
            profiles[idx].rocketId = p.id
            if let unit = p.lastUsedUnitID, !unit.isEmpty {
                profiles[idx].boardReadAt = p.updatedAt
                if newest[unit].map({ $0.updatedAt < p.updatedAt }) ?? true { newest[unit] = p }
            }
            save(profiles[idx])
        }
        for (unit, p) in newest where rocketOfBoardMap[unit] == nil {
            rocketOfBoardMap[unit] = p.id
        }
        sortRockets()
        persistRocketOfBoard()
    }

    private func fileURL(_ id: UUID) -> URL {
        dir.appendingPathComponent("\(id.uuidString).json")
    }

    private func load() {
        let urls = (try? FileManager.default.contentsOfDirectory(
            at: dir, includingPropertiesForKeys: nil)) ?? []
        let decoder = JSONDecoder()
        var loaded: [RocketProfile] = []
        for url in urls where url.pathExtension == "json" {
            guard let data = try? Data(contentsOf: url),
                  let profile = try? decoder.decode(RocketProfile.self, from: data)
            else { continue }   // skip corrupt/foreign files — don't fail the set
            loaded.append(profile)
        }
        profiles = loaded
        sortProfiles()
        if let s = defaults.string(forKey: Self.activeIdKey) {
            activeId = UUID(uuidString: s)
        }
    }

    private func save(_ profile: RocketProfile) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        guard let data = try? encoder.encode(profile) else { return }
        try? data.write(to: fileURL(profile.id), options: .atomic)
    }

    private func persistActiveId() {
        if let id = activeId {
            defaults.set(id.uuidString, forKey: Self.activeIdKey)
        } else {
            defaults.removeObject(forKey: Self.activeIdKey)
        }
    }

    private func sortProfiles() {
        profiles.sort {
            $0.name.localizedCaseInsensitiveCompare($1.name) == .orderedAscending
        }
    }

    /// Drop a dangling active id (e.g. its file was deleted out from under
    /// us) so `activeProfile` never points at a profile that isn't loaded.
    private func reconcileActiveId() {
        if let id = activeId, !profiles.contains(where: { $0.id == id }) {
            setActive(profiles.first?.id)
        }
    }

    /// Make `name` unique among existing profiles by appending " 2", " 3", …
    private func dedupedName(_ name: String) -> String {
        let trimmed = name.trimmingCharacters(in: .whitespacesAndNewlines)
        let base = trimmed.isEmpty ? "Rocket" : trimmed
        let existing = Set(profiles.map { $0.name })
        guard existing.contains(base) else { return base }
        var n = 2
        while existing.contains("\(base) \(n)") { n += 1 }
        return "\(base) \(n)"
    }

    // MARK: - Legacy migration (#132)

    /// On first launch after the profiles feature ships, fold the old global
    /// `@AppStorage` settings into a single "Default" profile so existing
    /// users don't lose their tuning.  Runs once (guarded by `migratedKey`).
    /// Legacy keys are left in place as a one-release safety net; a later
    /// change removes them.  Fresh installs (no legacy keys) migrate nothing
    /// and start with an empty set.
    private func migrateLegacyIfNeeded() {
        guard !defaults.bool(forKey: Self.migratedKey) else { return }
        defer { defaults.set(true, forKey: Self.migratedKey) }

        // Only migrate if the user actually has legacy settings AND we don't
        // already have profiles (a fresh install has neither).
        guard profiles.isEmpty, hasLegacySettings() else { return }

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
            p.guidanceEnabled = defaults.bool(forKey: "guidanceEnabled")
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

        profiles = [p]
        save(p)
        setActive(p.id)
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

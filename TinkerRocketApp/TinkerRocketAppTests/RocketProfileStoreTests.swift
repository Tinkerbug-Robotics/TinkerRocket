//
//  RocketProfileStoreTests.swift
//  TinkerRocketAppTests
//
//  The store of the rockets, their settings and their boards (issue #132;
//  docs/plans/rockets-and-devices.md): rockets and persistence, what an edit
//  and a board's report leave each board owed, moves, calibrations, the active
//  rocket, corrupt files, the settings of the builds before #132, and the
//  settings file. The stores of the builds in between: OlderStoreTests.
//

import XCTest
@testable import TinkerRocketApp

@MainActor
final class RocketProfileStoreTests: XCTestCase {

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!

    override func setUp() async throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("ProfileTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "ProfileTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    private func makeStore() -> RocketProfileStore {
        RocketProfileStore(directory: tempDir, defaults: defaults)
    }

    /// Every file of the store, by its path in it.
    private func files() throws -> [String: Data] { try filesOnDisk(in: tempDir) }

    private func settingsFile(_ id: UUID) -> URL {
        tempDir.appendingPathComponent("RocketSettings/\(id.uuidString).json")
    }

    // MARK: - Rockets

    func testAddCreatesARocketWithItsSettingsAndPersists() {
        let store = makeStore()
        XCTAssertTrue(store.profiles.isEmpty)

        let r = store.addRocket(name: "Big Bertha")
        XCTAssertEqual(store.profiles.count, 1)
        XCTAssertEqual(r.name, "Big Bertha")
        // Adding must not auto-activate.
        XCTAssertNil(store.activeId)
        // Factory defaults, with a file from the start, and nothing in them is
        // the rocket's own yet.
        XCTAssertEqual(store.settings(of: r.id)?.name, "Big Bertha")
        XCTAssertEqual(store.owned(by: r.id), [])
        XCTAssertTrue(FileManager.default.fileExists(atPath: settingsFile(r.id).path))

        // A fresh store over the same dir reloads it.
        let reloaded = makeStore()
        XCTAssertEqual(reloaded.profiles.count, 1)
        XCTAssertEqual(reloaded.profiles.first?.name, "Big Bertha")
        XCTAssertEqual(reloaded.rockets, store.rockets)
        XCTAssertEqual(reloaded.profiles, store.profiles)
    }

    func testAddDedupesNames() {
        let store = makeStore()
        store.addRocket(name: "Arcas")
        store.addRocket(name: "Arcas")
        store.addRocket(name: "Arcas")
        let names = store.profiles.map { $0.name }.sorted()
        XCTAssertEqual(names, ["Arcas", "Arcas 2", "Arcas 3"])
    }

    /// The calibrations are not in a rocket's settings any more, but the board
    /// they are kept with stays behind all the same.
    func testDuplicateDropsMagCalAndRenames() throws {
        let store = makeStore()
        let src = store.addRocket(name: "Source")
        store.edit(src.id) { $0.pidKp = 0.42 }
        store.updateRocket(src.id) { $0.notes = "54 mm"; $0.apogeeAglFt = 4000 }
        store.moveBoard("ABC123", to: src.id)
        store.saveMagCal(magCal(on: "ABC123"), for: "ABC123")
        store.saveSensorCal(sensorCal(on: "ABC123"), for: "ABC123")

        let copy = try XCTUnwrap(store.duplicateRocket(src.id))
        XCTAssertEqual(copy.name, "Source copy")
        XCTAssertEqual(copy.notes, "54 mm")
        XCTAssertEqual(copy.apogeeAglFt, 4000)
        for s in [store, makeStore()] {
            XCTAssertEqual(s.settings(of: copy.id)?.pidKp, 0.42)       // tuning copied
            XCTAssertEqual(s.settings(of: copy.id)?.name, "Source copy")
            XCTAssertEqual(s.owned(by: copy.id), [.pid])
            XCTAssertEqual(s.boards(in: copy.id), [])                  // and no board
            XCTAssertEqual(s.boards(in: src.id), ["ABC123"])
        }
        XCTAssertNotEqual(copy.id, src.id)
        XCTAssertEqual(store.profiles.count, 2)
        // Its own from now on.
        store.edit(copy.id) { $0.pidKp = 0.1 }
        XCTAssertEqual(store.settings(of: src.id)?.pidKp, 0.42)
    }

    func testRenamePersists() {
        let store = makeStore()
        let r = store.addRocket(name: "Old")
        store.renameRocket(r.id, to: "New")
        XCTAssertEqual(store.profiles.first?.name, "New")
        XCTAssertEqual(makeStore().profiles.first?.name, "New")
        store.renameRocket(r.id, to: "  ")
        XCTAssertEqual(store.rocket(r.id)?.name, "New")
    }

    /// Wherever a rocket is picked, only its name tells it from the others.
    func testNoRocketIsGivenTheNameOfAnother() {
        let store = makeStore()
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        for name in ["Atlas", " Atlas ", "Atlas 2"] {
            store.renameRocket(comet, to: name)
            XCTAssertEqual(store.rocket(comet)?.name, "Atlas 2", "as \(name)")
            XCTAssertEqual(store.settings(of: comet)?.name, "Atlas 2")
        }
        store.renameRocket(atlas, to: "Atlas")
        XCTAssertEqual(store.rocket(atlas)?.name, "Atlas")
    }

    /// A rocket's page is opened for any rocket: what is typed there is that
    /// one's, whichever is active. The landing prediction reads the active one's
    /// recovery numbers.
    func testAnEditOfOneRocketLeavesTheActiveOneAlone() {
        let store = makeStore()
        let atlas = store.addRocket(name: "Atlas"), comet = store.addRocket(name: "Comet")
        store.setActive(atlas.id)
        let before = (store.rocket(atlas.id), store.activeProfile)
        store.updateRocket(comet.id) {
            $0.name = "Comet II"; $0.notes = "54 mm"
            $0.apogeeAglFt = 1500; $0.drogueRateFps = 70; $0.mainRateFps = 20; $0.mainDeployAltAglFt = 400
            $0.hasDrogue = false
        }
        for s in [store, makeStore()] {
            XCTAssertEqual(s.rocket(atlas.id), before.0)
            XCTAssertEqual(s.settings(of: atlas.id), before.1)
            XCTAssertEqual(s.rocket(comet.id)?.name, "Comet II")
            XCTAssertEqual(s.rocket(comet.id)?.notes, "54 mm")
            XCTAssertEqual(s.rocket(comet.id)?.apogeeAglFt, 1500)
            XCTAssertEqual(s.settings(of: comet.id)?.drogueRateFps, 70)
            XCTAssertEqual(s.settings(of: comet.id)?.mainRateFps, 20)
            XCTAssertEqual(s.settings(of: comet.id)?.mainDeployAltAglFt, 400)
            XCTAssertEqual(s.rocket(comet.id)?.hasDrogue, false)
            XCTAssertEqual(s.settings(of: comet.id)?.hasDrogue, false)
        }
        XCTAssertEqual(store.activeId, atlas.id)
    }

    func testDeleteRemovesFileAndClearsActive() {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.setActive(a.id)
        XCTAssertEqual(store.activeId, a.id)

        store.deleteRocket(a.id)
        XCTAssertTrue(store.profiles.isEmpty)
        XCTAssertNil(store.activeId)
        // The on-disk files are gone too.
        XCTAssertFalse(FileManager.default.fileExists(atPath: settingsFile(a.id).path))
        XCTAssertTrue(makeStore().rockets.isEmpty)
        XCTAssertTrue(makeStore().profiles.isEmpty)
        XCTAssertNil(makeStore().activeId)
    }

    // MARK: - #1043: deleting is not choosing another

    /// Deleting the active one made another active, which a connected board
    /// was then sent: a swipe at the pad sent another airframe's PYRO TRIGGER
    /// MODES to the rocket. The successor was marked as a fallback for the
    /// syncer. There is none to mark any more: no rocket is active then, and
    /// a change of the active rocket sends nothing.
    func testDeletingTheActiveRocketMakesNoOtherActive() {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.setActive(a.id)

        store.deleteRocket(a.id)
        XCTAssertNil(store.activeId)
        XCTAssertNil(makeStore().activeId)
        XCTAssertNotNil(store.settings(of: b.id))
    }

    /// Deleting a rocket that is NOT active changes nothing about the active
    /// one.
    func testDeletingAnInactiveRocketKeepsTheActiveOne() {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.setActive(a.id)
        store.deleteRocket(b.id)
        XCTAssertEqual(store.activeId, a.id)
        XCTAssertEqual(makeStore().activeId, a.id)
    }

    // MARK: - The active rocket

    func testSetActivePersistsAcrossReload() {
        let store = makeStore()
        store.addRocket(name: "A")
        let b = store.addRocket(name: "B")
        store.setActive(b.id)

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.activeId, b.id)
        XCTAssertEqual(reloaded.activeProfile?.name, "B")
        XCTAssertEqual(reloaded.activeRocket, b)
    }

    /// Suspended while a board in no rocket is connected: the choice is only
    /// put aside, also when the app is closed meanwhile.
    func testASuspendedActiveRocketComesBack() {
        let store = makeStore()
        let r = store.addRocket(name: "A").id
        store.setActive(r)
        store.suspendActive()
        XCTAssertNil(store.activeId)
        XCTAssertNil(store.activeProfile)
        XCTAssertNil(store.activeRocket)
        XCTAssertEqual(makeStore().activeId, r)
        store.restoreActive()
        XCTAssertEqual(store.activeId, r)

        store.suspendActive()
        store.deleteRocket(r)
        store.restoreActive()
        XCTAssertNil(store.activeId, "deleted meanwhile")
        XCTAssertNil(makeStore().activeId)
    }

    func testDanglingActiveIdReconciled() {
        let store = makeStore()
        let a = store.addRocket(name: "A")
        store.setActive(a.id)
        store.deleteRocket(a.id)
        // Manually point active at a now-nonexistent id, then reload.
        defaults.set(UUID().uuidString, forKey: "activeRocketId")
        let reloaded = makeStore()
        XCTAssertNil(reloaded.activeId)
    }

    // MARK: - Edits

    /// A rocket with boards A and B in it, and another rocket with board C.
    private func storeWithBoards() -> (store: RocketProfileStore, rocket: UUID) {
        let store = makeStore()
        let id = store.addRocket(name: "R").id
        store.moveBoard("A", to: id)
        store.moveBoard("B", to: id)
        store.moveBoard("C", to: store.addRocket(name: "S").id)
        return (store, id)
    }

    func testUpdateBumpsTimestamp() {
        let store = makeStore()
        let r = store.addRocket(name: "A")
        let before = store.settings(of: r.id)!.updatedAt
        // Ensure a measurable delta.
        Thread.sleep(forTimeInterval: 0.01)
        store.edit(r.id) { $0.cameraType = 1 }
        let after = store.profiles.first!.updatedAt
        XCTAssertGreaterThan(after, before)
        XCTAssertEqual(store.profiles.first?.cameraType, 1)
    }

    func testAnEditOwnsAndOwesExactlyTheGroupsItChanges() {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5; $0.pyro2Enabled = true }
        XCTAssertEqual(store.owned(by: id), [.pid, .pyro])
        XCTAssertEqual(store.owed(to: "A"), [.pid, .pyro])
        XCTAssertEqual(store.owed(to: "B"), [.pid, .pyro])
        XCTAssertEqual(store.owed(to: "C"), [], "in another rocket")

        store.delivered([.pid, .pyro], to: "A")
        store.edit(id) { $0.pidKi = 0.1 }
        XCTAssertEqual(store.owned(by: id), [.pid, .pyro], "what is owned only grows")
        XCTAssertEqual(store.owed(to: "A"), [.pid])
        XCTAssertEqual(store.owed(to: "B"), [.pid, .pyro], "still owed what it has not confirmed")

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.profiles, store.profiles)
        XCTAssertEqual(reloaded.boards, store.boards)
    }

    func testAnEditThatChangesNothingWritesNothing() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90)] }
        store.delivered([.rollProfile], to: "A")
        let before = try files()

        store.edit(id) { $0.pidKp = 0.12 }   // as it was
        // The editor gives a waypoint a new id, and `mode` is not a setting.
        store.edit(id) { $0.rollWaypoints = [RollWaypoint(timeSeconds: 1, angleDeg: 90, mode: .nullRate)] }
        // Not the rocket's name and recovery: those are `updateRocket`'s.
        store.edit(id) { $0.name = "Other"; $0.mainRateFps = 99; $0.notes = "x"; $0.ownedGroups = [.pyro] }

        XCTAssertEqual(try files(), before)
        XCTAssertEqual(store.owned(by: id), [.rollProfile])
        XCTAssertEqual(store.owed(to: "A"), [])
        XCTAssertEqual(store.settings(of: id)?.name, "R")
        XCTAssertEqual(store.settings(of: id)?.mainRateFps, 12)
    }

    /// The pyro channels confirmed as they are shown: owned and owed though no
    /// value changed.
    func testAGroupConfirmedAsShownIsOwnedAndOwed() {
        let (store, id) = storeWithBoards()
        store.edit(id, own: [.pyro]) { _ in }
        XCTAssertEqual(store.owned(by: id), [.pyro])
        XCTAssertEqual(store.owed(to: "A"), [.pyro])
        XCTAssertEqual(store.owed(to: "B"), [.pyro])

        store.delivered([.pyro], to: "A")
        store.edit(id, own: [.pyro]) { _ in }
        XCTAssertEqual(store.owed(to: "A"), [], "it was the rocket's already")
    }

    /// NaN cannot be written to a file: after a restart the app would not know
    /// what a board was sent.
    func testANumberNoFileCanHoldIsNotTaken() throws {
        let (store, id) = storeWithBoards()
        let before = try files()
        store.edit(id) { $0.pidKp = .nan; $0.cameraType = 1 }
        XCTAssertEqual(store.settings(of: id)?.pidKp, 0.12)
        XCTAssertEqual(store.owned(by: id), [])
        XCTAssertEqual(store.owed(to: "A"), [])
        XCTAssertEqual(try files(), before)
    }

    // MARK: - What a board reported

    func testWhatABoardReportedIsOwedToTheOthersOnly() throws {
        let (store, id) = storeWithBoards()
        var read = try XCTUnwrap(store.settings(of: id))
        read.pidKp = 0.5
        read.cameraType = 1
        read.servoHz = 50
        // PID changed. The IMU rate is as it was, but now the board vouches for
        // it. The camera is not vouched for: shown, not owned. The servo group
        // is not one the caller says changed.
        store.take(read, changed: [.pid, .camera], vouched: [.pid, .imuRate], from: "A")
        XCTAssertEqual(store.settings(of: id)?.pidKp, 0.5)
        XCTAssertEqual(store.settings(of: id)?.cameraType, 1)
        XCTAssertEqual(store.settings(of: id)?.servoHz, 333)
        XCTAssertEqual(store.owned(by: id), [.pid, .imuRate])
        XCTAssertEqual(store.owed(to: "A"), [])
        XCTAssertEqual(store.owed(to: "B"), [.pid, .imuRate], "never known to hold either, whatever the values")
        XCTAssertEqual(store.owed(to: "C"), [])

        store.delivered([.pid, .imuRate], to: "B")
        let before = try files()
        store.take(read, changed: [], vouched: [.pid, .imuRate], from: "A")
        XCTAssertEqual(try files(), before, "nothing new in it")
        store.take(read, changed: [.servo], vouched: [.servo], from: "NOWHERE")
        XCTAssertEqual(try files(), before, "a board in no rocket")
    }

    /// The app may be killed between the two writes of a change. The boards'
    /// comes first: one is then owed something it has. The other way round an
    /// edit would be undone by the next report.
    func testTheBoardsAreOwedBeforeTheSettingsAreSaved() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.2 }
        let written = try ["Boards.json", "RocketSettings/\(id.uuidString).json"].map { path in
            let file = tempDir.appendingPathComponent(path).path
            return try XCTUnwrap(FileManager.default.attributesOfItem(atPath: file)[.modificationDate] as? Date)
        }
        XCTAssertLessThan(written[0], written[1])
        store.delivered([.pid], to: "A")
        store.delivered([.pid], to: "B")

        // The settings can no longer be written, as if the app were gone by then.
        let folder = tempDir.appendingPathComponent("RocketSettings").path
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: folder)
        defer { try? FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: folder) }

        store.edit(id) { $0.pidKp = 0.3; $0.imuRateHz = 960 }
        var reloaded = makeStore()
        XCTAssertEqual(reloaded.settings(of: id)?.pidKp, 0.2)
        XCTAssertEqual(reloaded.owned(by: id), [.pid])
        XCTAssertEqual(reloaded.owed(to: "A"), [.pid], "cut to what the rocket owns")
        XCTAssertEqual(reloaded.owed(to: "B"), [.pid])

        // The same for what was read from board A.
        reloaded.delivered([.pid], to: "A")
        reloaded.delivered([.pid], to: "B")
        var read = try XCTUnwrap(reloaded.settings(of: id))
        read.pidKp = 0.4
        reloaded.take(read, changed: [.pid], vouched: [.pid], from: "A")
        reloaded = makeStore()
        XCTAssertEqual(reloaded.settings(of: id)?.pidKp, 0.2, "read again at its next connect")
        XCTAssertEqual(reloaded.owed(to: "A"), [])
        XCTAssertEqual(reloaded.owed(to: "B"), [.pid])
    }

    // MARK: - A file that cannot be written

    /// A folder in its place, so that nothing can be written there.
    private func block(_ url: URL) throws {
        try? FileManager.default.removeItem(at: url)
        try FileManager.default.createDirectory(at: url, withIntermediateDirectories: false)
    }

    /// The settings without what the boards are owed: after a restart the
    /// board's next report would undo the edit. So neither is written. The
    /// change stays in memory, and both are tried again at the next one, of
    /// whatever it is.
    func testNoSettingsAreSavedWithoutWhatTheBoardsAreOwed() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.2 }
        store.delivered([.pid], to: "A")
        let saved = try Data(contentsOf: settingsFile(id))
        let boards = tempDir.appendingPathComponent("Boards.json")

        try block(boards)
        store.edit(id) { $0.pidKp = 0.3 }
        XCTAssertEqual(store.settings(of: id)?.pidKp, 0.3)
        XCTAssertEqual(store.owed(to: "A"), [.pid])
        XCTAssertEqual(try Data(contentsOf: settingsFile(id)), saved)
        store.updateRocket(id) { $0.mainRateFps = 20 }
        let other = store.addRocket(name: "T")
        XCTAssertEqual(try Data(contentsOf: settingsFile(id)), saved)
        XCTAssertNil(try files()["Rockets/\(other.id.uuidString).json"], "a rocket is never without its settings")

        try FileManager.default.removeItem(at: boards)
        store.saveMagCal(magCal(on: "C"), for: "C")
        let reloaded = makeStore()
        XCTAssertEqual(reloaded.boards, store.boards)
        XCTAssertEqual(reloaded.rockets, store.rockets)
        XCTAssertEqual(reloaded.profiles, store.profiles)
        XCTAssertEqual(reloaded.settings(of: id)?.pidKp, 0.3)
        XCTAssertEqual(reloaded.owed(to: "A"), [.pid])
    }

    /// Which rocket a board is in, and what it is owed: until that is written
    /// the store says so, and it can be tried again without a change.
    func testTheStoreSaysThatTheBoardsAreNotSaved() throws {
        let (store, id) = storeWithBoards()
        let comet = store.addRocket(name: "Comet").id
        let boards = tempDir.appendingPathComponent("Boards.json")
        try block(settingsFile(id))
        store.edit(id) { $0.pidKp = 0.3 }
        XCTAssertFalse(store.boardsUnsaved, "only the rocket's settings are not")

        try block(boards)
        store.moveBoard("A", to: comet)
        XCTAssertTrue(store.boardsUnsaved)
        store.saveAgain()
        XCTAssertTrue(store.boardsUnsaved)
        try FileManager.default.removeItem(at: boards)
        store.saveAgain()
        XCTAssertFalse(store.boardsUnsaved)
        XCTAssertEqual(makeStore().rocketOfBoard("A"), comet)
    }

    /// Nor is anything else saved without a new rocket's first settings: opened
    /// again, the app would have a board in a rocket that is not there. They go
    /// before the boards, and the rocket after both.
    func testNothingIsSavedWithoutANewRocketsFirstSettings() throws {
        let (store, id) = storeWithBoards()
        let boards = tempDir.appendingPathComponent("Boards.json")
        let saved = try Data(contentsOf: boards)
        let folder = tempDir.appendingPathComponent("RocketSettings").path
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: folder)
        defer { try? FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: folder) }

        let comet = store.addRocket(name: "Comet").id
        XCTAssertFalse(store.boardsUnsaved, "no board has changed")
        XCTAssertTrue(store.changesUnsaved)
        store.moveBoard("A", to: comet)
        XCTAssertTrue(store.boardsUnsaved)
        XCTAssertEqual(try Data(contentsOf: boards), saved)
        XCTAssertNil(try files()["Rockets/\(comet.uuidString).json"])
        XCTAssertEqual(makeStore().rocketOfBoard("A"), id)

        try FileManager.default.setAttributes([.posixPermissions: 0o700], ofItemAtPath: folder)
        store.saveAgain()
        XCTAssertFalse(store.boardsUnsaved)
        XCTAssertFalse(store.changesUnsaved)
        XCTAssertEqual(makeStore().rocketOfBoard("A"), comet)
        let written = try ["RocketSettings/\(comet.uuidString).json", "Boards.json",
                           "Rockets/\(comet.uuidString).json"].map { path in
            let file = tempDir.appendingPathComponent(path).path
            return try XCTUnwrap(FileManager.default.attributesOfItem(atPath: file)[.modificationDate] as? Date)
        }
        XCTAssertEqual(written, written.sorted())
        XCTAssertEqual(Set(written).count, 3)

        // Deleted while its settings can't be written: the boards no longer
        // wait for them.
        try FileManager.default.setAttributes([.posixPermissions: 0o500], ofItemAtPath: folder)
        let dione = store.addRocket(name: "Dione").id
        store.moveBoard("A", to: dione)
        XCTAssertTrue(store.boardsUnsaved)
        store.deleteRocket(dione)
        XCTAssertFalse(store.boardsUnsaved)
        XCTAssertFalse(store.changesUnsaved)
        XCTAssertNil(makeStore().rocketOfBoard("A"))
    }

    /// A rocket's settings or its own file: said until it is written, or the
    /// rocket is deleted. The boards are said by themselves.
    func testTheStoreSaysThatAChangeIsNotSaved() throws {
        let (store, id) = storeWithBoards()
        XCTAssertFalse(store.changesUnsaved)
        let own = tempDir.appendingPathComponent("Rockets/\(id.uuidString).json")
        let changes: [(URL, () -> Void)] = [
            (settingsFile(id), { store.edit(id) { $0.pidKp = 0.3 } }),
            (own, { store.updateRocket(id) { $0.notes = "54 mm" } }),
        ]
        for (file, change) in changes {
            try block(file)
            change()
            XCTAssertTrue(store.changesUnsaved, file.path)
            XCTAssertFalse(store.boardsUnsaved)
            store.saveAgain()
            XCTAssertTrue(store.changesUnsaved)
            try FileManager.default.removeItem(at: file)
            store.saveAgain()
            XCTAssertFalse(store.changesUnsaved)
            XCTAssertTrue(FileManager.default.fileExists(atPath: file.path))
        }

        try block(own)
        store.updateRocket(id) { $0.notes = "38 mm" }
        XCTAssertTrue(store.changesUnsaved)
        store.deleteRocket(id)
        XCTAssertFalse(store.changesUnsaved)

        try block(tempDir.appendingPathComponent("Boards.json"))
        store.unassignBoard("C")
        XCTAssertTrue(store.boardsUnsaved)
        XCTAssertFalse(store.changesUnsaved)
    }

    func testAnEditWhoseSettingsCouldNotBeSavedIsSavedWithTheNextChange() throws {
        let (store, id) = storeWithBoards()
        let written = try Data(contentsOf: settingsFile(id))
        try block(settingsFile(id))
        store.edit(id) { $0.pidKp = 0.3 }
        XCTAssertEqual(makeStore().settings(of: id)?.pidKp, 0.12)
        try FileManager.default.removeItem(at: settingsFile(id))
        try written.write(to: settingsFile(id))

        // The board's own answer is a change like any other.
        store.delivered([.pid], to: "A")
        let reloaded = makeStore()
        XCTAssertEqual(reloaded.settings(of: id)?.pidKp, 0.3)
        XCTAssertEqual(reloaded.owned(by: id), [.pid])
        XCTAssertEqual(reloaded.owed(to: "A"), [])
        XCTAssertEqual(reloaded.owed(to: "B"), [.pid])

        // Once it is saved it is not written again.
        try FileManager.default.removeItem(at: settingsFile(id))
        store.delivered([.pid], to: "B")
        XCTAssertFalse(FileManager.default.fileExists(atPath: settingsFile(id).path))
    }

    /// The app may be killed after any step of it: a board is out of the rocket
    /// before that goes, and a rocket goes before its settings.
    func testARocketIsDeletedAfterItsBoardsAndBeforeItsSettings() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5 }
        store.deleteRocket(id)
        let times = try ["Boards.json", "Rockets", "RocketSettings"].map { path in
            let file = tempDir.appendingPathComponent(path).path
            return try XCTUnwrap(FileManager.default.attributesOfItem(atPath: file)[.modificationDate] as? Date)
        }
        XCTAssertLessThan(times[0], times[1])
        XCTAssertLessThan(times[1], times[2])
    }

    /// Deleted while its changes could not be saved: it does not come back.
    func testADeletedRocketIsNotSavedAgain() throws {
        let (store, id) = storeWithBoards()
        let boards = tempDir.appendingPathComponent("Boards.json")
        try block(boards)
        store.edit(id) { $0.pidKp = 0.5 }
        store.updateRocket(id) { $0.notes = "54 mm" }
        store.deleteRocket(id)
        try FileManager.default.removeItem(at: boards)
        store.saveMagCal(magCal(on: "A"), for: "A")
        XCTAssertFalse(try files().keys.contains { $0.contains(id.uuidString) })
        XCTAssertEqual(makeStore().rockets.map(\.name), ["S"])
        XCTAssertNil(makeStore().rocketOfBoard("A"))
    }

    // MARK: - Boards

    func testAMovedBoardIsOwedEverythingTheRocketOwns() {
        let store = makeStore()
        let a = store.addRocket(name: "A").id, b = store.addRocket(name: "B").id
        store.edit(a) { $0.pidKp = 0.5; $0.cameraType = 0 }
        store.moveBoard("X", to: a)
        XCTAssertEqual(store.owed(to: "X"), [.pid, .camera])
        store.delivered([.pid, .camera], to: "X")
        store.moveBoard("X", to: a)
        XCTAssertEqual(store.owed(to: "X"), [], "it is there already")

        store.moveBoard("X", to: b)
        XCTAssertEqual(store.boards(in: a), [])
        XCTAssertEqual(store.boards(in: b), ["X"])
        XCTAssertEqual(store.owed(to: "X"), [], "B owns nothing")
        store.moveBoard("X", to: a)
        XCTAssertEqual(store.owed(to: "X"), [.pid, .camera], "here before, but it holds B's settings now")

        store.unassignBoard("X")
        store.moveBoard("X", to: a)
        XCTAssertEqual(store.owed(to: "X"), [.pid, .camera], "nor is it known what it holds after that")
        XCTAssertNil(store.lastRocket(of: "X"))
        store.moveBoard("X", to: UUID())
        XCTAssertEqual(store.rocketOfBoard("X"), a, "no such rocket")
    }

    /// What a board was sent and its firmware does not have: kept with the
    /// board until it is sent again, or is in another rocket.
    func testWhatABoardsFirmwareIsTooOldForIsKeptWithIt() {
        let store = makeStore()
        let a = store.addRocket(name: "A").id, b = store.addRocket(name: "B").id
        store.edit(a) { $0.pidKp = 0.5; $0.cameraType = 0; $0.gnssLogSetting = 1 }
        store.moveBoard("X", to: a)
        func sent() {
            store.owe([.pid, .gnssLog], to: "X")
            store.delivered([.pid, .gnssLog], to: "X", tooOldFor: [.gnssLog])
        }
        sent()
        for s in [store, makeStore()] {
            XCTAssertEqual(s.tooOldFor("X"), [.gnssLog])
            XCTAssertEqual(s.owed(to: "X"), [.camera])
        }
        store.owe([.gnssLog], to: "X")
        XCTAssertEqual(store.tooOldFor("X"), [.gnssLog], "until it is sent again")
        store.delivered([.camera], to: "X")
        XCTAssertEqual(store.tooOldFor("X"), [.gnssLog], "another group says nothing of it")
        store.delivered([.gnssLog], to: "X")
        XCTAssertEqual(store.tooOldFor("X"), [])

        sent()
        store.moveBoard("X", to: b)
        XCTAssertEqual(store.tooOldFor("X"), [], "they were the other rocket's")
        store.moveBoard("X", to: a)
        sent()
        store.unassignBoard("X")
        for s in [store, makeStore()] { XCTAssertEqual(s.tooOldFor("X"), []) }
    }

    func testAnUnassignedBoardStaysSoAcrossAReload() {
        let store = makeStore()
        let a = store.addRocket(name: "A").id
        store.edit(a) { $0.pidKp = 0.5 }
        store.moveBoard("X", to: a)
        store.unassignBoard("X", reason: .erased)
        store.unassignBoard("UNKNOWN")
        for s in [store, makeStore()] {
            XCTAssertNil(s.rocketOfBoard("X"))
            XCTAssertEqual(s.lastRocket(of: "X"), a)
            XCTAssertEqual(s.owed(to: "X"), [])
            XCTAssertNil(s.profile(boundToUnitID: "X"))
            XCTAssertEqual(s.rocketName(ofBoard: "X"), "A", "where a flight downloaded from it is filed")
            XCTAssertEqual(s.owned(by: a), [.pid], "the rocket keeps its settings")
            XCTAssertNil(s.boards["UNKNOWN"])
        }
        XCTAssertEqual(store.unassignReason(of: "X"), .erased)
        XCTAssertNil(makeStore().unassignReason(of: "X"), "only until the app is closed")
        store.moveBoard("X", to: a)
        XCTAssertNil(store.unassignReason(of: "X"))
    }

    func testTheBoardsOfADeletedRocketStayUnassignedAcrossAReload() {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5 }
        store.saveMagCal(magCal(on: "A"), for: "A")
        store.deleteRocket(id)
        for s in [store, makeStore()] {
            for board in ["A", "B"] {
                XCTAssertNil(s.rocketOfBoard(board))
                XCTAssertNil(s.lastRocket(of: board), "there is no such rocket")
                XCTAssertEqual(s.owed(to: board), [])
                XCTAssertNil(s.rocketName(ofBoard: board))
            }
            XCTAssertNotNil(s.rocketOfBoard("C"))
            XCTAssertNotNil(s.calibrations(of: "A").mag)
        }
    }

    /// Unassigned from it first, then the rocket deleted: the name would be of
    /// a rocket that is not there.
    func testALastRocketThatIsDeletedIsForgotten() {
        let store = makeStore()
        let a = store.addRocket(name: "A").id
        store.moveBoard("X", to: a)
        store.unassignBoard("X")
        store.deleteRocket(a)
        for s in [store, makeStore()] {
            XCTAssertNil(s.lastRocket(of: "X"))
            XCTAssertNil(s.rocketName(ofBoard: "X"))
        }
    }

    // MARK: - Send All

    func testSendAllOwnsAndOwesWhatAppliesButNotPyroNobodySet() {
        let (store, id) = storeWithBoards()
        let all = Set(ConfigGroup.allCases), noPyro = all.subtracting([.pyro])
        XCTAssertEqual(store.sendAll(to: "A", family: .mantis), noPyro)
        XCTAssertEqual(store.owned(by: id), noPyro)
        XCTAssertEqual(store.owed(to: "A"), noPyro)
        XCTAssertEqual(store.owed(to: "B"), noPyro, "the rocket's own from now on, so it is B's, too")

        store.delivered(all, to: "A")
        store.delivered(all, to: "B")
        XCTAssertEqual(store.sendAll(to: "A", family: nil), noPyro)
        XCTAssertEqual(store.owed(to: "A"), noPyro, "again, though it was confirmed")
        XCTAssertEqual(store.owed(to: "B"), [], "nothing changed for the other board")

        store.edit(id, own: [.pyro]) { _ in }
        XCTAssertEqual(store.sendAll(to: "A", family: .mantis), all, "four channels off, but chosen")
        XCTAssertEqual(store.sendAll(to: "NOWHERE", family: nil), [])
    }

    func testSendAllToABeetleOwesOnlyWhatItHas() {
        let (store, id) = storeWithBoards()
        XCTAssertEqual(store.sendAll(to: "A", family: .beetle), [.imuOrient, .imuRate, .gnssLog, .battery])
        XCTAssertEqual(store.owned(by: id), [.imuOrient, .imuRate, .gnssLog, .battery])

        // A channel that is on, though the rocket does not own the group: a
        // board reported it without saying whose copy it is.
        var read = store.settings(of: id)!
        read.pyro1Enabled = true
        store.take(read, changed: [.pyro], vouched: [], from: "A")
        XCTAssertEqual(store.sendAll(to: "A", family: .beetle), [.imuOrient, .imuRate, .gnssLog, .battery, .pyro])
        XCTAssertEqual(store.owned(by: id), [.imuOrient, .imuRate, .gnssLog, .battery, .pyro])
    }

    // MARK: - Calibrations

    private func magCal(on board: String, x: Int16 = 1) -> MagCalData {
        MagCalData(offsetX: x, offsetY: 2, offsetZ: 3, fieldR_uT: 48, residualUT: 2, calibratedOnUnitID: board,
                   calibratedAt: Date(timeIntervalSince1970: 1_700_000_000))
    }

    private func sensorCal(on board: String, x: Int16 = 4) -> SensorCalData {
        SensorCalData(gyroX: x, gyroY: 5, gyroZ: 6, hgX: 0.1, hgY: 0.2, hgZ: 0.3, calibratedOnUnitID: board,
                      calibratedAt: Date(timeIntervalSince1970: 1_700_000_000))
    }

    /// They are the board's, whatever rocket it is in, and with none at all.
    func testCalibrationsFollowTheBoard() {
        let store = makeStore()
        store.saveMagCal(magCal(on: "X"), for: "X")
        store.saveSensorCal(sensorCal(on: "X"), for: "X")
        XCTAssertNil(store.rocketOfBoard("X"), "saved for a board in no rocket")

        let a = store.addRocket(name: "A").id, b = store.addRocket(name: "B").id
        store.moveBoard("X", to: a)
        store.moveBoard("X", to: b)
        store.unassignBoard("X")
        for s in [store, makeStore()] {
            XCTAssertEqual(s.calibrations(of: "X").mag, magCal(on: "X"))
            XCTAssertEqual(s.calibrations(of: "X").sensor, sensorCal(on: "X"))
        }
        store.saveMagCal(magCal(on: "X", x: 9), for: "X")
        store.saveSensorCal(sensorCal(on: "X", x: 9), for: "X")
        for s in [store, makeStore()] {
            XCTAssertEqual(s.calibrations(of: "X").mag?.offsetX, 9, "the last one saved")
            XCTAssertEqual(s.calibrations(of: "X").sensor?.gyroX, 9)
        }
        XCTAssertNil(store.calibrations(of: "OTHER").mag)
    }

    /// The rocket a magnetometer calibration was made in goes with it through
    /// every move. It decides what the question before a move and the card say.
    func testTheRocketACalibrationWasMadeInIsKept() throws {
        let store = makeStore()
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        store.moveBoard("A", to: atlas)
        var cal = magCal(on: "A")
        func question(_ rocket: UUID?) -> [String?] {
            let cal = store.magCalElsewhere("A", than: rocket)
            return [cal.isElsewhere ? "again" : nil, cal.rocket]
        }
        XCTAssertEqual(question(comet), [nil, nil], "there is none")
        let day = cal.calibratedAt.formatted(date: .abbreviated, time: .omitted)
        func note(_ value: Bool? = true, heard: MagCalStatus? = nil) -> [String?] {
            let note = store.magCalNote("A", value, heard: heard)
            return [note?.text, note?.isElsewhere == true ? "elsewhere" : nil]
        }
        XCTAssertEqual(note(), [nil, nil], "there is no record of it")

        // One that nobody knows the rocket of, as from an older version.
        store.saveMagCal(magCal(on: "A"), for: "A")
        for rocket in [atlas, comet, nil] { XCTAssertEqual(question(rocket), ["again", nil]) }
        XCTAssertEqual(note(), [nil, nil], "nor when it was made")

        cal.rocketId = atlas
        store.saveMagCal(cal, for: "A")
        XCTAssertEqual(question(atlas), [nil, nil])
        for rocket in [comet, nil] { XCTAssertEqual(question(rocket), ["again", "Atlas"]) }
        XCTAssertEqual(note(), ["Made \(day), in Atlas.", nil])
        // The board's own word goes first: with none on it, or another one, this record says nothing.
        for value in [false, nil] as [Bool?] { XCTAssertEqual(note(value), [nil, nil]) }
        XCTAssertEqual(note(heard: applied(x: cal.offsetX)), ["Made \(day), in Atlas.", nil])
        XCTAssertEqual(note(heard: applied(x: cal.offsetX + 1)), [nil, nil], "made with another phone since")
        store.moveBoard("A", to: comet)
        XCTAssertEqual(note(), ["Made \(day), in Atlas. Calibrate it again in Comet.", "elsewhere"])
        XCTAssertEqual(makeStore().calibrations(of: "A").mag, cal, "as it was, on disk too")
        store.renameRocket(atlas, to: "Atlas II")
        XCTAssertEqual(question(nil), ["again", "Atlas II"])

        store.deleteRocket(atlas)
        for rocket in [comet, nil] { XCTAssertEqual(question(rocket), ["again", nil]) }
        XCTAssertEqual(note(), ["Made \(day), in another rocket. Calibrate it again in Comet.", "elsewhere"])
        store.unassignBoard("A")
        XCTAssertEqual(note(), ["Made \(day), in another rocket.", nil], "in no rocket now, so there is none to do it in")
    }

    private func applied(x: Int16) -> MagCalStatus {
        let cal = magCal(on: "A")
        return MagCalStatus(
            subType: .applied, coverageBins: 26, sampleCount: 1000, instantaneousFieldUT: 48, offsetX: x,
            offsetY: cal.offsetY, offsetZ: cal.offsetZ, fieldR_uT: 49.5, residualUT: 1.2, rejectCode: .ok, coverageMask: 0,
            liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0)
    }

    /// What the calibration screen saves. A board says that its calibration is
    /// applied whenever it is asked, too: that is not one made in this rocket.
    func testOnlyARunOnTheCalibrationScreenIsOfTheRocketTheBoardIsIn() {
        let store = makeStore()
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        func applied(x: Int16, after before: MagCalSubType?) -> MagCalData? {
            store.saveMagCal(applied: MagCalStatus(
                subType: .applied, coverageBins: 26, sampleCount: 1000, instantaneousFieldUT: 48, offsetX: x,
                offsetY: 5, offsetZ: -6, fieldR_uT: 49.5, residualUT: 1.2, rejectCode: .ok, coverageMask: 0,
                liveX_uT: 0, liveY_uT: 0, liveZ_uT: 0, partialMask: 0), after: before, for: "A")
            return store.calibrations(of: "A").mag
        }
        store.moveBoard("A", to: atlas)
        XCTAssertEqual(applied(x: 1, after: nil)?.offsetX, 1)
        XCTAssertNil(store.calibrations(of: "A").mag?.rocketId, "the board had it")
        for (x, before) in [(2, .review), (3, .verifying)] as [(Int16, MagCalSubType)] {
            XCTAssertEqual(applied(x: x, after: before)?.offsetX, x)
            XCTAssertEqual(store.calibrations(of: "A").mag?.rocketId, atlas, "\(before)")
        }

        // The offset that is saved already is that one, whatever came before.
        let made = store.calibrations(of: "A").mag
        XCTAssertEqual(made?.rocketId, atlas)
        store.moveBoard("A", to: comet)
        for before in [nil, .idle, .applied, .aborted, .sampling, .review, .verifying] as [MagCalSubType?] {
            XCTAssertEqual(applied(x: 3, after: before), made, "still the one made there and then")
        }
        for (x, before) in [(4, nil), (5, .applied), (6, .sampling)] as [(Int16, MagCalSubType?)] {
            XCTAssertNil(applied(x: x, after: before)?.rocketId, "made with another phone")
        }
        XCTAssertEqual(applied(x: 8, after: .verifying)?.rocketId, comet)
        XCTAssertEqual(applied(x: 8, after: .applied)?.rocketId, comet)
        store.unassignBoard("A")
        XCTAssertNil(applied(x: 7, after: .verifying)?.rocketId)
        XCTAssertEqual(store.calibrations(of: "A").mag?.offsetX, 7)
    }

    /// A number no file can hold: with it in one board's record, no board could
    /// be saved any more.
    func testACalibrationThatIsNotFiniteIsNotSaved() throws {
        let store = makeStore()
        store.saveMagCal(magCal(on: "X"), for: "X")
        let before = try files()
        var mag = magCal(on: "X", x: 9), sensor = sensorCal(on: "X")
        mag.residualUT = .nan
        sensor.hgZ = -.infinity
        XCTAssertFalse(store.saveMagCal(mag, for: "X"))
        XCTAssertFalse(store.saveSensorCal(sensor, for: "X"))
        XCTAssertEqual(try files(), before)
        XCTAssertEqual(store.calibrations(of: "X").mag?.offsetX, 1)
        XCTAssertNil(store.calibrations(of: "X").sensor)

        XCTAssertTrue(store.saveSensorCal(sensorCal(on: "X"), for: "X"))
        XCTAssertEqual(makeStore().boards, store.boards)
    }

    /// Applied to a board it was not made on, one makes the heading drift
    /// (#1074: and a board has no hardware ID yet just after connecting).
    func testAnotherBoardsCalibrationIsNotSaved() {
        let store = makeStore()
        store.saveMagCal(magCal(on: "X"), for: "Y")
        store.saveSensorCal(sensorCal(on: "X"), for: "Y")
        store.saveMagCal(magCal(on: ""), for: "")
        store.saveSensorCal(sensorCal(on: ""), for: "")
        XCTAssertEqual(store.boards, [:])
    }

    // MARK: - Resilience

    func testCorruptFileSkippedOnLoad() throws {
        let store = makeStore()
        store.addRocket(name: "Good")
        // Drop a garbage .json next to each real one, and one where the older
        // builds kept theirs.
        for folder in ["Rockets", "RocketSettings", ""] {
            let junk = tempDir.appendingPathComponent(folder).appendingPathComponent("\(UUID().uuidString).json")
            try Data("not json".utf8).write(to: junk)
        }

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.profiles.count, 1)
        XCTAssertEqual(reloaded.profiles.first?.name, "Good")
    }

    /// The boards of a rocket whose file cannot be read are in no rocket: the
    /// next connect asks, and sends nothing.
    func testACorruptRocketFileLeavesItsBoardsUnassigned() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5 }
        try Data("not json".utf8).write(to: tempDir.appendingPathComponent("Rockets/\(id.uuidString).json"))

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.rockets.map(\.name), ["S"])
        XCTAssertNil(reloaded.rocketOfBoard("A"))
        XCTAssertNil(reloaded.lastRocket(of: "A"))
        XCTAssertEqual(reloaded.owed(to: "A"), [])
        XCTAssertNotNil(reloaded.rocketOfBoard("C"))
        XCTAssertTrue(FileManager.default.fileExists(atPath: settingsFile(id).path), "nothing is thrown away")
    }

    /// Settings that cannot be read are nobody's choice: the rocket owns
    /// nothing, so its board is read at the next connect and sent nothing.
    func testCorruptSettingsAreFactoryDefaultsNobodyChose() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pyro1Enabled = true }
        try Data("not json".utf8).write(to: settingsFile(id))

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.rocket(id)?.name, "R")
        XCTAssertEqual(reloaded.settings(of: id)?.name, "R")
        XCTAssertEqual(reloaded.settings(of: id)?.pyro1Enabled, false)
        XCTAssertEqual(reloaded.owned(by: id), [])
        XCTAssertEqual(reloaded.rocketOfBoard("A"), id)
        XCTAssertEqual(reloaded.owed(to: "A"), [])
    }

    func testACorruptBoardsFileLeavesEveryBoardUnassigned() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5 }
        try Data("not json".utf8).write(to: tempDir.appendingPathComponent("Boards.json"))

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.boards, [:])
        XCTAssertEqual(reloaded.settings(of: id)?.pidKp, 0.5)
        reloaded.moveBoard("A", to: id)
        XCTAssertEqual(makeStore().owed(to: "A"), [.pid])
    }

    func testOneBadBoardRecordCostsOneBoard() throws {
        let (_, id) = storeWithBoards()
        let url = tempDir.appendingPathComponent("Boards.json")
        var json = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: Any])
        json["A"] = ["rocketId": 7]
        json["B"] = ["rocketId": id.uuidString, "owed": ["PID", "NO SUCH GROUP"], "later": true]
        try JSONSerialization.data(withJSONObject: json).write(to: url)

        let reloaded = makeStore()
        XCTAssertNil(reloaded.rocketOfBoard("A"))
        XCTAssertEqual(reloaded.rocketOfBoard("B"), id)
        XCTAssertEqual(reloaded.owed(to: "B"), [], "PID is not the rocket's")
        XCTAssertNotNil(reloaded.rocketOfBoard("C"))
    }

    // MARK: - Pyro settings the phone has not seen

    private func held(_ settings: RocketProfile?...) -> [[StoredPyroChannel]] {
        settings.compactMap { $0 }.map { ActiveRocketSyncer.pyroChannels($0).map(StoredPyroChannel.init) }
    }

    /// A pyro change notes what the rocket's boards held until then: that is
    /// what one of them may be sent the change over without a question.
    func testAPyroChangeNotesWhatTheRocketsBoardsHeld() throws {
        let (store, id) = storeWithBoards()
        XCTAssertEqual(store.pyroOver(of: "A"), .anything, "put in the rocket and never read")
        store.pyroAgreed("A")
        XCTAssertNil(store.pyroOver(of: "A"), "read since, and owed none")
        let before = try XCTUnwrap(store.settings(of: id))
        store.edit(id) { $0.pyro1Enabled = true; $0.pyro1TriggerValue = 2 }
        let first = try XCTUnwrap(store.settings(of: id))
        store.edit(id) { $0.pyro1TriggerValue = 3 }
        for s in [store, makeStore()] {
            XCTAssertEqual(s.pyroOver(of: "A"), PyroOver(held: held(before)), "not the change it was never sent")
            XCTAssertEqual(s.pyroOver(of: "B"), .anything, "the move still says to send")
            XCTAssertEqual(s.pyroOver(of: "C"), .anything, "another rocket's board")
        }
        // What it reported as a write went out, and what was written.
        store.pyroHeld([before, first].map(ActiveRocketSyncer.pyroChannels), on: "A")
        store.pyroHeld([ActiveRocketSyncer.pyroChannels(first)], on: "B")
        XCTAssertEqual(store.pyroOver(of: "A"), PyroOver(held: held(before, first)))
        XCTAssertEqual(store.pyroOver(of: "B"), .anything)
        store.delivered([.pyro], to: "A")
        store.pyroHeld([ActiveRocketSyncer.pyroChannels(first)], on: "A")
        for s in [store, makeStore()] {
            XCTAssertNil(s.pyroOver(of: "A"), "it has the rocket's, and only a board that is owed them holds others")
            XCTAssertEqual(s.pyroOver(of: "B"), .anything)
        }
    }

    /// The oldest go when there are too many, and one that is there already is
    /// not there twice.
    func testWhatABoardMayHoldIsKeptToTheLatest() {
        let settings: [[PyroChannelConfig]] = (1...10).map { n in
            var p = RocketProfile.makeDefault(name: "R")
            p.pyro1Enabled = true
            p.pyro1TriggerValue = Float(n)
            return ActiveRocketSyncer.pyroChannels(p)
        }
        let latest = settings.suffix(PyroOver.mostHeld).map { $0.map(StoredPyroChannel.init) }
        XCTAssertEqual(PyroOver().with(settings).held, latest)
        XCTAssertEqual(PyroOver().with(settings).with(Array(settings.suffix(2))).held, latest)
        XCTAssertEqual(PyroOver.anything.with(settings), .anything)
    }

    /// The board's pyro settings stay: it is owed none, and the rocket's other
    /// boards still are.
    func testKeepingTheBoardsPyroSettingsDropsTheChangeThatWaitedForIt() {
        let (store, id) = storeWithBoards()
        store.pyroAgreed("A")
        store.edit(id) { $0.pyro1Enabled = true; $0.pidKp = 0.5 }
        store.keepPyro(ofBoard: "A")
        store.keepPyro(ofBoard: "nobody")
        for s in [store, makeStore()] {
            XCTAssertEqual(s.owed(to: "A"), [.pid])
            XCTAssertNil(s.pyroOver(of: "A"))
            XCTAssertEqual(s.owed(to: "B"), [.pid, .pyro])
        }
    }

    func testSendAllSendsThePyroSettingsWhateverTheBoardHolds() {
        let (store, id) = storeWithBoards()
        store.pyroAgreed("A")
        store.edit(id) { $0.pyro1Enabled = true }
        XCTAssertEqual(store.pyroOver(of: "A")?.any, false)
        _ = store.sendAll(to: "A", family: .mantis)
        for s in [store, makeStore()] { XCTAssertEqual(s.pyroOver(of: "A"), .anything) }
        // And taken out of the rocket, there is nothing to send it.
        store.unassignBoard("A")
        for s in [store, makeStore()] { XCTAssertNil(s.pyroOver(of: "A")) }
    }

    /// A pyro change that waited when a build from before 2026-12-29 was last
    /// run has no word on what the board held: it is sent once more as that
    /// build would have sent it. And what a board held means nothing once it is
    /// owed no pyro settings.
    func testAPyroChangeThatWaitedUnderAnOlderBuildIsSentWithoutAQuestion() throws {
        let (store, id) = storeWithBoards()
        store.pyroAgreed("A")
        store.pyroAgreed("B")
        store.edit(id) { $0.pyro1Enabled = true }
        let url = tempDir.appendingPathComponent("Boards.json")
        let written = try XCTUnwrap(JSONSerialization.jsonObject(with: Data(contentsOf: url)) as? [String: [String: Any]])
        XCTAssertNotNil((written["A"]?["pyroOver"] as? [String: Any])?["held"])

        try JSONSerialization.data(withJSONObject: written.mapValues { $0.filter { $0.key != "pyroOver" } }).write(to: url)
        var reloaded = makeStore()
        XCTAssertEqual(reloaded.pyroOver(of: "A"), .anything)
        XCTAssertEqual(reloaded.pyroOver(of: "B"), .anything)
        XCTAssertNil(reloaded.pyroOver(of: "C"), "owed none")

        var notOwed = written
        notOwed["A"]?["owed"] = nil
        try JSONSerialization.data(withJSONObject: notOwed).write(to: url)
        reloaded = makeStore()
        XCTAssertNil(reloaded.pyroOver(of: "A"))
        XCTAssertEqual(reloaded.owed(to: "A"), [])
        XCTAssertEqual(reloaded.pyroOver(of: "B")?.any, false)
    }

    /// Loading a store that is whole writes nothing.
    func testLoadingChangesNothingOnDisk() throws {
        let (store, id) = storeWithBoards()
        store.edit(id) { $0.pidKp = 0.5 }
        store.unassignBoard("C")
        store.saveMagCal(magCal(on: "A"), for: "A")
        store.setActive(id)
        let before = try files()
        for _ in 0..<2 { _ = makeStore() }
        XCTAssertEqual(try files(), before)
    }

    // MARK: - Codable round-trip

    func testProfileCodableRoundTrip() throws {
        var p = RocketProfile.makeDefault(name: "RT")
        p.notes = "4in glass, J motors"
        p.pidKp = 0.123
        p.servoBias2 = -17
        p.cameraType = 1
        p.rollWaypoints = [
            RollWaypoint(timeSeconds: 0, angleDeg: 0, mode: .nullRate),
            RollWaypoint(timeSeconds: 2.5, angleDeg: 90, mode: .angle),
        ]
        p.pyro2Enabled = true
        p.pyro2TriggerValue = 213
        // Recovery fields (#156) — non-default to prove they survive round-trip.
        p.drogueRateFps = 55.0
        p.mainRateFps = 14.0
        p.mainDeployAltAglFt = 600.0
        p.hasDrogue = false
        p.owned = [.pyro, .servo, .pid]

        let data = try JSONEncoder().encode(p)
        let back = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(p, back)
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
        XCTAssertEqual(json["ownedGroups"] as? [String], ["SERVO", "PID", "PYRO"], "in the order they are sent")
    }

    /// The calibrations moved from the settings to the board's record.
    func testBoardRecordCodableRoundTrip() throws {
        var r = BoardRecord(rocketId: UUID(), owed: [.pyro, .camera])
        r.lastRocketId = UUID()
        r.magCal = MagCalData(offsetX: -5, offsetY: 6, offsetZ: 7,
                              fieldR_uT: 49.5, residualUT: 1.5,
                              calibratedOnUnitID: "DEAD::BEEF",
                              calibratedAt: Date(timeIntervalSince1970: 1_700_000_000))
        r.sensorCal = SensorCalData(gyroX: -8, gyroY: 9, gyroZ: -10,
                                    hgX: 0.05, hgY: -0.06, hgZ: 9.81,
                                    calibratedOnUnitID: "DEAD::BEEF",
                                    calibratedAt: Date(timeIntervalSince1970: 1_700_000_500))
        XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: JSONEncoder().encode(r)), r)
        XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: Data("{}".utf8)), BoardRecord())
        XCTAssertFalse(String(decoding: try JSONEncoder().encode(r), as: UTF8.self).contains("tooOldFor"))
        r.tooOldFor = [.gnssLog]
        XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: JSONEncoder().encode(r)), r)

        // The rocket the magnetometer was calibrated in: a record from before
        // it was kept has none, and one that is no ID costs only itself.
        r.magCal?.rocketId = UUID()
        let data = try JSONEncoder().encode(r)
        XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: data), r)
        r.magCal?.rocketId = nil
        for unreadable in [nil, "Atlas", 7, NSNull()] as [Any?] {
            var json = try XCTUnwrap(JSONSerialization.jsonObject(with: data) as? [String: Any])
            var cal = try XCTUnwrap(json["magCal"] as? [String: Any])
            XCTAssertNotNil(cal["rocketId"])
            cal["rocketId"] = unreadable
            json["magCal"] = cal
            XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: JSONSerialization.data(withJSONObject: json)),
                           r, "\(String(describing: unreadable))")
        }
    }

    /// What a board may be sent pyro settings over, under the names Android
    /// stores a channel's fields by.
    func testBoardRecordRoundTripsWhatPyroMayBeSentOver() throws {
        let off: PyroChannelConfig = (false, PyroTriggerRule.modeTimeAfterApogee, 1, 20, 30, 15, 15, false, 10, 15)
        let stage: PyroChannelConfig = (true, PyroTriggerRule.modeTimeAfterBurnout, 1.25, 25, 45, 15, 12.5, true, 12, 15.5)
        let held = [[off, off, off, off], [off, off, stage, off]].map { $0.map(StoredPyroChannel.init) }
        for over in [PyroOver.anything, PyroOver(held: held), PyroOver()] {
            let record = BoardRecord(rocketId: UUID(), owed: [.pyro], pyroOver: over)
            XCTAssertEqual(try JSONDecoder().decode(BoardRecord.self, from: JSONEncoder().encode(record)), record)
        }
        XCTAssertFalse(String(decoding: try JSONEncoder().encode(BoardRecord(rocketId: UUID())), as: UTF8.self)
            .contains("pyroOver"))
        let json = try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(PyroOver(held: held))) as? [String: Any])
        let channel = try XCTUnwrap(((json["held"] as? [[Any]])?[1][2]) as? [String: Any])
        XCTAssertEqual(Set(channel.keys), ["enabled", "mode", "value", "maxTiltDeg", "maxTiltEverDeg", "minHeightM",
                                           "minClimbMps", "untilOn", "untilTiltDeg", "untilMaxDelayS"])
        XCTAssertEqual(channel["untilOn"] as? Bool, true)
        XCTAssertEqual(channel["untilMaxDelayS"] as? Double, 15.5)
        XCTAssertEqual(try XCTUnwrap(JSONSerialization.jsonObject(with: JSONEncoder().encode(PyroOver.anything)) as? [String: Bool]),
                       ["any": true])

        // Settings that cannot be read are not known to be held: three channels,
        // or one without its mode.
        func read(_ over: Any) throws -> PyroOver? {
            let record: [String: Any] = ["rocketId": UUID().uuidString, "owed": ["PYRO"], "pyroOver": over]
            return try JSONDecoder().decode(BoardRecord.self, from: JSONSerialization.data(withJSONObject: record)).pyroOver
        }
        let one = try XCTUnwrap(((json["held"] as? [[Any]])?[0][0]) as? [String: Any])
        XCTAssertEqual(try read(["held": [[one, one, one, one]]]), PyroOver(held: [held[0]]))
        XCTAssertEqual(try read(["held": [[one, one, one]]]), PyroOver())
        XCTAssertEqual(try read(["held": [[one, one, one, one.filter { $0.key != "mode" }], 7]]), PyroOver())
        XCTAssertEqual(try read(["any": "yes", "held": 3]), PyroOver())
        XCTAssertNil(try read(true), "not a record of it: read as none")
    }

    /// Pre-#156 profile JSON (no recovery fields) must still load — the
    /// store does `try? decode(...)` and silently drops failures, so a
    /// regression here would erase saved settings on app upgrade.  Also
    /// carries the retired "soundsEnabled" key, which must be ignored.
    func testLegacyProfileMissingRecoveryFieldsLoads() throws {
        let legacyJSON = """
        {
          "id": "11111111-2222-3333-4444-555555555555",
          "name": "Legacy",
          "createdAt": 1700000000.0,
          "updatedAt": 1700000000.0,
          "notes": "from before recovery fields",
          "soundsEnabled": false,
          "servoControlEnabled": true,
          "gainScheduleEnabled": true,
          "useAngleControl": false,
          "rollDelayMs": 0,
          "guidanceEnabled": false,
          "cameraType": 2,
          "servoBias1": 85, "servoBias2": 0, "servoBias3": 0, "servoBias4": 0,
          "servoHz": 333, "servoMinUs": 1250, "servoMaxUs": 1750,
          "pidKp": 0.08, "pidKi": 0.005, "pidKd": 0.003,
          "pidMinCmd": -10.0, "pidMaxCmd": 10.0,
          "rollWaypoints": [],
          "pyro1Enabled": false, "pyro1TriggerMode": 0, "pyro1TriggerValue": 1.0,
          "pyro2Enabled": false, "pyro2TriggerMode": 0, "pyro2TriggerValue": 100.0
        }
        """
        let data = legacyJSON.data(using: .utf8)!
        let p = try JSONDecoder().decode(RocketProfile.self, from: data)
        XCTAssertEqual(p.name, "Legacy")
        // Missing keys must fall back to RocketProfile's defaults.
        XCTAssertEqual(p.drogueRateFps, 60.0)
        XCTAssertEqual(p.mainRateFps, 12.0)
        XCTAssertEqual(p.mainDeployAltAglFt, 700.0)
        XCTAssertTrue(p.hasDrogue, "a rocket from before the Drogue switch has one")
        XCTAssertEqual(p.owned, [], "a file from before the rocket owned groups")
    }

    // MARK: - Migration

    private func seedLegacyDefaults() {
        defaults.set(false, forKey: "servoControlEnabled")
        defaults.set(1, forKey: "cameraType")
        defaults.set(true, forKey: "useAngleControl")
        defaults.set(150.0, forKey: "rollDelayMs")
        defaults.set(90.0, forKey: "servoBias1")
        defaults.set(0.111, forKey: "pidKp")
        defaults.set(0.222, forKey: "pidKi")
        let roll = "[[\"0.0\",\"0\",\"1\"],[\"2.0\",\"45\",\"0\"]]"
        defaults.set(roll, forKey: "rollProfileJSON")
    }

    func testMigrationCreatesDefaultFromLegacyKeys() {
        seedLegacyDefaults()
        let store = makeStore()

        XCTAssertEqual(store.profiles.count, 1)
        let p = try! XCTUnwrap(store.activeProfile)
        XCTAssertEqual(p.name, "Default")
        XCTAssertFalse(p.servoControlEnabled)
        XCTAssertEqual(p.cameraType, 1)
        XCTAssertTrue(p.useAngleControl)
        XCTAssertEqual(p.rollDelayMs, 150)
        XCTAssertEqual(p.servoBias1, 90)
        XCTAssertEqual(p.pidKp, 0.111, accuracy: 1e-5)
        XCTAssertEqual(p.pidKi, 0.222, accuracy: 1e-5)
        XCTAssertEqual(p.rollWaypoints.count, 2)
        XCTAssertEqual(p.rollWaypoints[0].mode, .nullRate)
        XCTAssertEqual(p.rollWaypoints[1].angleDeg, 45)
        XCTAssertEqual(p.owned, [.servo, .pid, .servoEnable, .rollControl, .rollProfile, .camera],
                       "what the user had set, and no more")
    }

    func testMigrationRunsOnlyOnce() {
        seedLegacyDefaults()
        _ = makeStore()                 // first init migrates
        // Tamper: add another legacy key + re-init. Should NOT re-migrate.
        defaults.set(99.0, forKey: "servoBias2")
        let second = makeStore()
        XCTAssertEqual(second.profiles.count, 1)
    }

    // MARK: - Stored key names

    /// RocketProfile.CodingKeys is written out by hand, and a stored property
    /// without a case there is never saved.
    func testEveryStoredProfilePropertyHasAStoredKey() {
        let storedAs = ["flightStabilizationEnabled": "guidanceEnabled",
                        "pnFlightStabilizationLaw": "pnGuidanceLaw"]
        let properties = Mirror(reflecting: RocketProfile.makeDefault(name: "x"))
            .children.compactMap(\.label)
        XCTAssertEqual(Set(properties.map { storedAs[$0] ?? $0 }),
                       Set(RocketProfile.CodingKeys.allCases.map(\.stringValue)))
        XCTAssertEqual(properties.count, RocketProfile.CodingKeys.allCases.count)
    }

    /// The two fields renamed from guidance to flight stabilization keep the
    /// keys they were first saved under: a profile from a build before the
    /// rename reads as it was saved, and one from this build reads there.
    func testTheFlightStabilizationFieldsKeepTheirStoredKeys() throws {
        var p = RocketProfile.makeDefault(name: "x")
        p.flightStabilizationEnabled = true
        p.pnFlightStabilizationLaw = 1
        let json = try XCTUnwrap(
            JSONSerialization.jsonObject(with: JSONEncoder().encode(p)) as? [String: Any])
        XCTAssertEqual(json["guidanceEnabled"] as? Bool, true)
        XCTAssertEqual(json["pnGuidanceLaw"] as? Int, 1)
        XCTAssertNil(json["flightStabilizationEnabled"])
        XCTAssertNil(json["pnFlightStabilizationLaw"])

        let saved = #"{"name":"Old","guidanceEnabled":true,"pnGuidanceLaw":1}"#.data(using: .utf8)!
        let back = try JSONDecoder().decode(RocketProfile.self, from: saved)
        XCTAssertTrue(back.flightStabilizationEnabled)
        XCTAssertEqual(back.pnFlightStabilizationLaw, 1)
    }

    /// What a rocket owns and a board is owed holds the group under "GUIDANCE".
    func testTheFlightStabilizationGroupKeepsItsStoredName() {
        XCTAssertEqual(ConfigGroup.flightStabilization.rawValue, "GUIDANCE")
        XCTAssertEqual(ConfigGroup.parse(["GUIDANCE"]), [.flightStabilization])
    }

    func testNoMigrationOnFreshInstall() {
        // No legacy keys seeded.
        let store = makeStore()
        XCTAssertTrue(store.profiles.isEmpty)
        XCTAssertNil(store.activeId)
        XCTAssertTrue(defaults.bool(forKey: "rocketProfilesMigratedV1"))
    }
}

//
//  PreflightStoreTests.swift
//  TinkerRocketAppTests
//
//  Persistence + CRUD for the pre-flight checklist store: the Step Menu
//  (`master`), each rocket's assigned steps, run state, the migration from the
//  old per-rocket diff, and the skip-corrupt reload rule.
//

import XCTest
@testable import TinkerRocketApp

final class PreflightStoreTests: XCTestCase {

    private var tempDir: URL!

    override func setUpWithError() throws {
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("PreflightTests-\(UUID().uuidString)", isDirectory: true)
    }

    override func tearDownWithError() throws {
        try? FileManager.default.removeItem(at: tempDir)
    }

    private func makeStore() -> PreflightStore {
        PreflightStore(directory: tempDir)
    }

    /// A store past the one-time Step Menu migration, as the app runs: a
    /// rocket with nothing assigned has no steps.
    private func makeMigratedStore() -> PreflightStore {
        let store = makeStore()
        store.migrateToStepMenu(rocketIds: [])
        return store
    }

    // MARK: - Master

    func testMasterAddEditDeletePersists() {
        let store = makeStore()
        let item = store.addMasterItem(PreflightItem(title: "Wadding"))
        store.updateMasterItem(item.id) { $0.title = "Recovery wadding" }

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.master.items.map(\.title), ["Recovery wadding"])

        reloaded.deleteMasterItem(item.id)
        XCTAssertTrue(makeStore().master.items.isEmpty)
    }

    func testMasterMovePersistsOrder() {
        let store = makeStore()
        _ = store.addMasterItem(PreflightItem(title: "A"))
        _ = store.addMasterItem(PreflightItem(title: "B"))
        _ = store.addMasterItem(PreflightItem(title: "C"))
        store.moveMasterItems(fromOffsets: IndexSet(integer: 0), toOffset: 3)
        XCTAssertEqual(makeStore().master.items.map(\.title), ["B", "C", "A"])
    }

    func testMoveMasterItemUpAndDownStopsAtTheEnds() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let c = store.addMasterItem(PreflightItem(title: "B"))
        _ = c
        store.moveMasterItem(a.id, by: 1)
        XCTAssertEqual(store.master.items.map(\.title), ["B", "A"])
        store.moveMasterItem(a.id, by: 1)          // already last
        XCTAssertEqual(makeStore().master.items.map(\.title), ["B", "A"])
        store.moveMasterItem(a.id, by: -1)
        XCTAssertEqual(store.master.items.map(\.title), ["A", "B"])
    }

    func testDeleteMasterItemLeavesEveryRocket() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let b = store.addMasterItem(PreflightItem(title: "B"))
        let rocket = UUID()
        store.moveAssigned(b.id, by: -1, for: rocket)       // customized: [B, A]
        store.setChecked(a.id, checked: true, for: rocket)

        store.deleteMasterItem(a.id)
        let config = makeStore().config(for: rocket)
        XCTAssertEqual(config?.assignedIds, [b.id])
        XCTAssertEqual(config?.checked, [:])
    }

    // MARK: - A rocket's checklist (assigned from the Step Menu)

    func testANewRocketStartsWithNoSteps() {
        let store = makeStore()
        _ = store.addMasterItem(PreflightItem(title: "A"))
        store.migrateToStepMenu(rocketIds: [])
        let rocket = UUID()
        XCTAssertTrue(store.effectiveItems(for: rocket).isEmpty)
        XCTAssertEqual(store.unassignedItems(for: rocket).map(\.title), ["A"])
        store.assign(store.master.items[0].id, to: rocket)
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["A"])
    }

    /// The marker makes the move once: a rocket made after it has no list
    /// and must stay empty on every later launch.
    func testARocketMadeAfterTheMoveStaysEmptyAcrossLaunches() {
        let store = makeStore()
        _ = store.addMasterItem(PreflightItem(title: "A"))
        store.migrateToStepMenu(rocketIds: [])
        let later = UUID()
        let relaunched = makeStore()
        XCTAssertTrue(relaunched.master.stepMenuMigrated)
        relaunched.migrateToStepMenu(rocketIds: [later])
        XCTAssertTrue(relaunched.effectiveItems(for: later).isEmpty)
    }

    func testDragReorderOnARocket() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let b = store.addMasterItem(PreflightItem(title: "B"))
        let c = store.addMasterItem(PreflightItem(title: "C"))
        store.migrateToStepMenu(rocketIds: [])
        let rocket = UUID()
        for step in [a, b, c] { store.assign(step.id, to: rocket) }
        // Drag A to the end: List.onMove(from: [0], to: 3).
        store.moveAssigned(fromOffsets: IndexSet(integer: 0), toOffset: 3, for: rocket)
        XCTAssertEqual(makeStore().effectiveItems(for: rocket).map(\.title), ["B", "C", "A"])
        // And C to the top.
        store.moveAssigned(fromOffsets: IndexSet(integer: 1), toOffset: 0, for: rocket)
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["C", "B", "A"])
    }

    func testTheFirstEditFixesTheListAndLaterMenuStepsAreNotAdded() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        _ = store.addMasterItem(PreflightItem(title: "B"))
        let rocket = UUID()
        store.unassign(a.id, from: rocket)
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["B"])
        XCTAssertEqual(store.unassignedItems(for: rocket).map(\.title), ["A"])

        _ = store.addMasterItem(PreflightItem(title: "C"))
        XCTAssertEqual(makeStore().effectiveItems(for: rocket).map(\.title), ["B"],
                       "a customized rocket only shows what was assigned to it")
        XCTAssertEqual(store.effectiveItems(for: UUID()).map(\.title), ["A", "B", "C"])
    }

    func testAssignAppendsAndMovesStayInBounds() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let b = store.addMasterItem(PreflightItem(title: "B"))
        let rocket = UUID()
        store.unassign(a.id, from: rocket)
        store.unassign(b.id, from: rocket)
        XCTAssertTrue(store.effectiveItems(for: rocket).isEmpty)

        store.assign(b.id, to: rocket)
        store.assign(a.id, to: rocket)
        store.assign(a.id, to: rocket)                     // no duplicate
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["B", "A"])

        store.moveAssigned(a.id, by: -1, for: rocket)
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["A", "B"])
        store.moveAssigned(a.id, by: -1, for: rocket)      // already first
        XCTAssertEqual(makeStore().effectiveItems(for: rocket).map(\.title), ["A", "B"])
    }

    func testTakingAStepOffARocketDropsItsCheck() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let rocket = UUID()
        store.setChecked(a.id, checked: true, for: rocket)
        store.unassign(a.id, from: rocket)
        store.assign(a.id, to: rocket)
        XCTAssertFalse(store.isChecked(a.id, for: rocket),
                       "a step put back comes back unchecked: the old tick is stale")
    }

    func testDeleteConfigRemovesFile() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let rocket = UUID()
        store.unassign(a.id, from: rocket)
        XCTAssertNotNil(makeStore().config(for: rocket))

        store.deleteConfig(for: rocket)
        XCTAssertNil(store.config(for: rocket))
        XCTAssertNil(makeStore().config(for: rocket))
    }

    // MARK: - A list per board

    private func inRocket(_ rocketId: UUID?) -> BoardRecord {
        var record = BoardRecord()
        record.rocketId = rocketId
        return record
    }

    /// Two boards in one rocket: each has its own steps, order and ticks, and
    /// each list is still its board's after a restart.
    func testEachBoardInARocketHasItsOwnList() {
        let store = makeMigratedStore()
        let rid = UUID()
        let a = ChecklistID(rocketId: rid, unitID: "a1b2"), b = ChecklistID(rocketId: rid, unitID: "c3d4")
        let igniter = store.addStep(PreflightItem(title: "Igniter in"), to: a)
        let battery = store.addStep(PreflightItem(title: "Battery taped"), to: a)
        store.assign(battery.id, to: b)
        store.moveAssigned(battery.id, by: -1, for: a)
        store.setChecked(battery.id, checked: true, for: a)

        for s in [store, makeStore()] {
            XCTAssertEqual(s.effectiveItems(for: a).map(\.title), ["Battery taped", "Igniter in"])
            XCTAssertEqual(s.effectiveItems(for: b).map(\.title), ["Battery taped"])
            XCTAssertEqual(s.unassignedItems(for: b), [igniter])
            XCTAssertTrue(s.isChecked(battery.id, for: a))
            XCTAssertFalse(s.isChecked(battery.id, for: b))
            XCTAssertTrue(s.effectiveItems(for: ChecklistID(rocketId: rid)).isEmpty)
        }
        store.setChecked(battery.id, checked: true, for: b)
        store.resetRun(for: a)
        XCTAssertFalse(makeStore().hasRunState(for: a))
        XCTAssertTrue(makeStore().hasRunState(for: b))
        // A step taken out of the menu leaves both.
        store.deleteMasterItem(battery.id)
        XCTAssertEqual(makeStore().effectiveItems(for: a), [igniter])
        XCTAssertTrue(makeStore().effectiveItems(for: b).isEmpty)
        XCTAssertFalse(makeStore().hasRunState(for: b))
        // And the rocket takes every list with it.
        store.deleteChecklists(of: rid)
        XCTAssertTrue(makeStore().configs.isEmpty)
    }

    /// A rocket's own list with a hand tick, a step seen good, one that lapsed
    /// and one that does not apply.
    private func listWithARun(in store: PreflightStore, _ own: ChecklistID)
        -> (hand: PreflightItem, seen: PreflightItem) {
        let hand = store.addStep(PreflightItem(title: "Igniter in"), to: own)
        let seen = store.addStep(.auto(.connected), to: own)
        let fix = store.addStep(.auto(.gnssFix), to: own)
        let camera = store.addStep(.auto(.cameraRecording), to: own)
        store.setChecked(hand.id, checked: true, for: own)
        store.record(PreflightObservation(verified: [seen.id, fix.id]), for: own)
        store.record(PreflightObservation(lapsed: [fix.id], notApplicable: [camera.id: "No camera"]), for: own)
        return (hand, seen)
    }

    /// The lists of an app from before each board had one, and that of a
    /// rocket with no board yet: the one board takes it as it stands.
    func testTheOnlyBoardInARocketTakesItsListAndRun() throws {
        let store = makeMigratedStore()
        let own = ChecklistID(rocketId: UUID()), board = ChecklistID(rocketId: own.rocketId, unitID: "a1b2")
        _ = listWithARun(in: store, own)
        let elsewhere = store.addStep(PreflightItem(title: "Other"), to: ChecklistID(rocketId: UUID()))
        let before = try XCTUnwrap(store.config(for: own))

        // A board in no rocket takes nothing, and neither does another rocket's.
        store.giveListsToBoards(["a1b2": inRocket(nil), "ffff": inRocket(UUID())])
        XCTAssertEqual(store.config(for: own), before)

        store.giveListsToBoards(["a1b2": inRocket(own.rocketId)])
        var expected = before
        expected.unitID = "a1b2"
        for s in [store, makeStore()] {
            XCTAssertEqual(s.config(for: board)?.assignedIds, expected.assignedIds)
            XCTAssertEqual(s.config(for: board)?.checked.keys, expected.checked.keys)
            XCTAssertEqual(s.config(for: board)?.verified.keys, expected.verified.keys)
            XCTAssertEqual(s.config(for: board)?.lapsed.keys, expected.lapsed.keys)
            XCTAssertEqual(s.config(for: board)?.notApplicable, expected.notApplicable)
            XCTAssertNil(s.config(for: own))
            XCTAssertEqual(s.configs.count, 2)      // and the other rocket's, untouched
            XCTAssertTrue(s.master.items.contains(elsewhere))
        }
    }

    /// An older app ticked continuity on USB power too, where every channel
    /// shows it. That tick is not the board's; one it earns itself stays, and
    /// so does what a list that has flown says.
    func testAContinuityTickOfAnOlderAppDoesNotGoToTheBoard() {
        for flown in [false, true] {
            let store = makeMigratedStore()
            let own = ChecklistID(rocketId: UUID()), board = ChecklistID(rocketId: own.rocketId, unitID: "a1b2")
            let continuity = store.addStep(.auto(.pyroContinuity), to: own)
            let fix = store.addStep(.auto(.gnssFix), to: own)
            store.record(PreflightObservation(verified: [continuity.id, fix.id], launched: flown), for: own)
            store.giveListsToBoards(["a1b2": inRocket(own.rocketId)])
            XCTAssertEqual(store.config(for: board)?.verified[continuity.id.uuidString] != nil, flown)
            XCTAssertNotNil(store.config(for: board)?.verified[fix.id.uuidString])

            store.record(PreflightObservation(verified: [continuity.id]), for: board)
            store.giveListsToBoards(["a1b2": inRocket(own.rocketId)])
            XCTAssertNotNil(store.config(for: board)?.verified[continuity.id.uuidString])
        }
    }

    /// With two boards in the rocket nobody knows which one the app saw good:
    /// a tick for the wrong board would say it was checked.  Hand ticks stay.
    func testTwoBoardsEachTakeTheListWithoutWhatTheAppSaw() {
        let store = makeMigratedStore()
        let own = ChecklistID(rocketId: UUID())
        let steps = listWithARun(in: store, own)
        let shown = store.effectiveItems(for: own)
        store.giveListsToBoards(["a1b2": inRocket(own.rocketId), "c3d4": inRocket(own.rocketId)])
        for s in [store, makeStore()] {
            for unitID in ["a1b2", "c3d4"] {
                let list = ChecklistID(rocketId: own.rocketId, unitID: unitID)
                XCTAssertEqual(s.effectiveItems(for: list), shown)
                XCTAssertTrue(s.isChecked(steps.hand.id, for: list))
                XCTAssertEqual(s.config(for: list)?.verified, [:])
                XCTAssertEqual(s.config(for: list)?.lapsed, [:])
                XCTAssertEqual(s.config(for: list)?.notApplicable, [:])
            }
            XCTAssertNil(s.config(for: own))
        }
    }

    /// A flown list is a record, and frozen: without its ticks every auto step
    /// would read as not seen before liftoff.
    func testAFlownListGoesWholeToEachBoard() {
        let store = makeMigratedStore()
        let own = ChecklistID(rocketId: UUID())
        let steps = listWithARun(in: store, own)
        store.record(PreflightObservation(launched: true), for: own)
        store.giveListsToBoards(["a1b2": inRocket(own.rocketId), "c3d4": inRocket(own.rocketId)])
        for unitID in ["a1b2", "c3d4"] {
            let config = makeStore().config(for: ChecklistID(rocketId: own.rocketId, unitID: unitID))
            XCTAssertNotNil(config?.launchedAt)
            XCTAssertNotNil(config?.verified[steps.seen.id.uuidString])
        }
    }

    /// A board that leaves finds its list as it was when it comes back.  What
    /// the rocket was given while it was empty waits for a board with none.
    func testABoardsListWaitsForItInTheRocket() {
        let store = makeMigratedStore()
        let rid = UUID()
        let own = ChecklistID(rocketId: rid)
        let a = ChecklistID(rocketId: rid, unitID: "a1b2"), b = ChecklistID(rocketId: rid, unitID: "c3d4")
        let mine = store.addStep(PreflightItem(title: "A's step"), to: a)
        store.setChecked(mine.id, checked: true, for: a)
        store.giveListsToBoards(["a1b2": inRocket(nil)])
        XCTAssertEqual(store.effectiveItems(for: a), [mine])
        let loose = store.addStep(PreflightItem(title: "Rocket's step"), to: own)

        store.giveListsToBoards(["a1b2": inRocket(rid)])
        XCTAssertEqual(store.effectiveItems(for: a), [mine])
        XCTAssertTrue(store.isChecked(mine.id, for: a))
        XCTAssertEqual(store.effectiveItems(for: own), [loose])

        store.giveListsToBoards(["a1b2": inRocket(rid), "c3d4": inRocket(rid)])
        XCTAssertEqual(store.effectiveItems(for: a), [mine])
        XCTAssertEqual(store.effectiveItems(for: b), [loose])
        XCTAssertNil(store.config(for: own))
    }

    /// Before the move to the Step Menu a list without steps shows the whole
    /// menu: nothing is handed over until every rocket's list is explicit.
    func testNoListIsGivenBeforeTheStepMenuMove() {
        let store = makeStore()
        let step = store.addMasterItem(PreflightItem(title: "Wadding"))
        let own = ChecklistID(rocketId: UUID())
        store.setChecked(step.id, checked: true, for: own)
        let boards = ["a1b2": inRocket(own.rocketId)]
        store.giveListsToBoards(boards)
        XCTAssertNotNil(store.config(for: own))

        store.migrateToStepMenu(rocketIds: [own.rocketId])
        store.giveListsToBoards(boards)
        let list = ChecklistID(rocketId: own.rocketId, unitID: "a1b2")
        XCTAssertEqual(makeStore().effectiveItems(for: list), [step])
        XCTAssertTrue(makeStore().isChecked(step.id, for: list))
        XCTAssertNil(makeStore().config(for: own))
    }

    /// The disk will not take the second board's file: the rocket's own stays,
    /// and the next start gives the list to the board that went without.
    func testAListThatCouldNotBeWrittenIsNotLost() throws {
        let store = makeMigratedStore()
        let own = ChecklistID(rocketId: UUID())
        let step = store.addStep(PreflightItem(title: "Igniter in"), to: own)
        let boards = ["a1b2": inRocket(own.rocketId), "c3d4": inRocket(own.rocketId)]
        // A folder with something in it, where the file would go.
        let inTheWay = tempDir.appendingPathComponent("\(own.rocketId.uuidString)_c3d4.json")
        try FileManager.default.createDirectory(at: inTheWay.appendingPathComponent("x"),
                                                withIntermediateDirectories: true)
        store.giveListsToBoards(boards)
        XCTAssertEqual(store.effectiveItems(for: ChecklistID(rocketId: own.rocketId, unitID: "c3d4")), [step])

        try FileManager.default.removeItem(at: inTheWay)
        let next = makeStore()
        XCTAssertEqual(next.effectiveItems(for: own), [step])
        next.giveListsToBoards(boards)
        for unitID in ["a1b2", "c3d4"] {
            let list = ChecklistID(rocketId: own.rocketId, unitID: unitID)
            XCTAssertEqual(makeStore().effectiveItems(for: list), [step])
        }
        XCTAssertNil(makeStore().config(for: own))
    }

    /// Which list a copy of a rocket starts from: it has no board, so it gets
    /// one.
    func testTheListACopyOfARocketStartsFrom() {
        let store = makeMigratedStore()
        let rid = UUID()
        func list(_ unitID: String?) -> ChecklistID { ChecklistID(rocketId: rid, unitID: unitID) }
        XCTAssertNil(store.listToDuplicate(of: rid, boards: ["a1b2"]))
        store.addStep(PreflightItem(title: "Gone board's"), to: list("0000"))
        XCTAssertEqual(store.listToDuplicate(of: rid, boards: ["a1b2", "c3d4"]), list("0000"))
        store.addStep(PreflightItem(title: "Second's"), to: list("c3d4"))
        XCTAssertEqual(store.listToDuplicate(of: rid, boards: ["a1b2", "c3d4"]), list("c3d4"))
        store.addStep(PreflightItem(title: "First's"), to: list("a1b2"))
        XCTAssertEqual(store.listToDuplicate(of: rid, boards: ["a1b2", "c3d4"]), list("a1b2"))
        store.addStep(PreflightItem(title: "Rocket's"), to: list(nil))
        XCTAssertEqual(store.listToDuplicate(of: rid, boards: ["a1b2", "c3d4"]), list(nil))
    }

    // MARK: - Migration from the old per-rocket diff

    /// Excluded steps, a rocket-only extra and a custom order become an
    /// explicit list in the same run order; the extra joins the Step Menu
    /// with its id, so its tick still matches.
    func testAnOldCustomizedChecklistKeepsItsRunOrderAndTicks() throws {
        let a = PreflightItem(title: "A"), b = PreflightItem(title: "B")
        let c = PreflightItem(title: "C")
        let extra = PreflightItem(title: "Rail buttons")
        let rocket = UUID()
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        let enc = JSONEncoder()
        try enc.encode(PreflightMaster(items: [a, b, c]))
            .write(to: tempDir.appendingPathComponent("master.json"))
        let legacy = PreflightRocketConfig(
            profileId: rocket, disabledMasterIds: [b.id], extraItems: [extra],
            orderedIds: [c.id, extra.id, a.id], checked: [extra.id.uuidString: Date()])
        try enc.encode(legacy).write(to: tempDir.appendingPathComponent("\(rocket.uuidString).json"))

        let store = makeStore()
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["C", "Rail buttons", "A"],
                       "before the conversion it reads the old way, same order")
        store.migrateToStepMenu(rocketIds: [rocket])
        XCTAssertEqual(store.effectiveItems(for: rocket).map(\.title), ["C", "Rail buttons", "A"])
        XCTAssertEqual(store.master.items.map(\.title), ["A", "B", "C", "Rail buttons"])
        XCTAssertTrue(store.isChecked(extra.id, for: rocket))
        let config = try XCTUnwrap(store.config(for: rocket))
        XCTAssertEqual(config.assignedIds, [c.id, extra.id, a.id])
        XCTAssertTrue(config.disabledMasterIds.isEmpty && config.extraItems.isEmpty
                      && config.orderedIds.isEmpty)
        XCTAssertEqual(makeStore().effectiveItems(for: rocket).map(\.title),
                       ["C", "Rail buttons", "A"], "migrated once, on disk")
    }

    /// Another rocket's own steps join the menu: a rocket converted after it
    /// must not pick them up, and rockets never customized (no config, or
    /// ticks only) keep exactly the menu they had.
    func testOtherRocketsDoNotGainARocketsOwnSteps() throws {
        let a = PreflightItem(title: "A"), b = PreflightItem(title: "B")
        let extra = PreflightItem(title: "Rail buttons")
        let first = UUID(uuidString: "00000000-0000-0000-0000-000000000001")!
        let later = UUID(uuidString: "00000000-0000-0000-0000-000000000002")!
        let ticksOnly = UUID(), noConfig = UUID()
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        let enc = JSONEncoder()
        try enc.encode(PreflightMaster(items: [a, b]))
            .write(to: tempDir.appendingPathComponent("master.json"))
        try enc.encode(PreflightRocketConfig(profileId: first, extraItems: [extra]))
            .write(to: tempDir.appendingPathComponent("\(first.uuidString).json"))
        try enc.encode(PreflightRocketConfig(profileId: later, disabledMasterIds: [a.id]))
            .write(to: tempDir.appendingPathComponent("\(later.uuidString).json"))
        try enc.encode(PreflightRocketConfig(profileId: ticksOnly, checked: [a.id.uuidString: Date()]))
            .write(to: tempDir.appendingPathComponent("\(ticksOnly.uuidString).json"))

        let store = makeStore()
        store.migrateToStepMenu(rocketIds: [first, later, ticksOnly, noConfig])
        XCTAssertEqual(store.effectiveItems(for: first).map(\.title), ["A", "B", "Rail buttons"])
        XCTAssertEqual(store.effectiveItems(for: later).map(\.title), ["B"],
                       "converted after the first, it does not pick up its extra")
        XCTAssertEqual(store.effectiveItems(for: ticksOnly).map(\.title), ["A", "B"])
        XCTAssertTrue(store.isChecked(a.id, for: ticksOnly))
        XCTAssertEqual(store.effectiveItems(for: noConfig).map(\.title), ["A", "B"])
        XCTAssertTrue(store.effectiveItems(for: UUID()).isEmpty,
                      "a rocket made after the change starts with no steps")

        let again = makeStore()
        again.migrateToStepMenu(rocketIds: [first, later, ticksOnly, noConfig])
        XCTAssertEqual(again.master.items.count, 3, "a second run changes nothing")
        XCTAssertEqual(again.effectiveItems(for: later).map(\.title), ["B"])
    }

    /// With no extras anywhere, every existing rocket still keeps exactly the
    /// menu it showed: from now on no list means no steps.
    func testExistingRocketsKeepTheWholeMenuTheyShowed() {
        let store = makeStore()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let ticksOnly = UUID(), noConfig = UUID()
        store.setChecked(a.id, checked: true, for: ticksOnly)
        XCTAssertNil(makeStore().config(for: ticksOnly)?.assignedIds)

        store.migrateToStepMenu(rocketIds: [noConfig])
        XCTAssertEqual(store.effectiveItems(for: ticksOnly).map(\.title), ["A"])
        XCTAssertTrue(store.isChecked(a.id, for: ticksOnly))
        XCTAssertEqual(makeStore().effectiveItems(for: noConfig).map(\.title), ["A"])
    }

    // MARK: - Run state

    // MARK: - The run: only a reset clears it

    func testWhatTheAppSawIsKeptAcrossLaunchesUntilReset() {
        let store = makeMigratedStore()
        let log = store.addMasterItem(.auto(.loggingActive))
        let cam = store.addMasterItem(.auto(.cameraRecording))
        let hand = store.addMasterItem(PreflightItem(title: "igniter"))
        let rocket = UUID()
        for step in [log, cam, hand] { store.assign(step.id, to: rocket) }
        let seenAt = Date(timeIntervalSinceReferenceDate: 700_000_000)

        store.setChecked(hand.id, checked: true, for: rocket)
        store.record(PreflightObservation(verified: [log.id, cam.id]), for: rocket, at: seenAt)
        // The rocket then reports the camera stopped: its tick becomes a
        // lapse that keeps when it had been good.
        store.record(PreflightObservation(lapsed: [cam.id]), for: rocket)
        store.record(PreflightObservation(launched: true), for: rocket, at: seenAt.addingTimeInterval(60))

        let reloaded = makeStore().config(for: rocket)
        XCTAssertEqual(reloaded?.verified, [log.id.uuidString: seenAt])
        XCTAssertEqual(reloaded?.lapsed, [cam.id.uuidString: seenAt])
        XCTAssertEqual(reloaded?.launchedAt, seenAt.addingTimeInterval(60))
        XCTAssertTrue(makeStore().hasRunState(for: rocket))

        // Liftoff is stamped once; a later sighting does not move it.
        store.record(PreflightObservation(launched: true), for: rocket, at: seenAt.addingTimeInterval(999))
        XCTAssertEqual(store.config(for: rocket)?.launchedAt, seenAt.addingTimeInterval(60))

        // Good again clears the lapse and takes the new time.
        store.record(PreflightObservation(verified: [cam.id]), for: rocket, at: seenAt.addingTimeInterval(120))
        XCTAssertEqual(store.config(for: rocket)?.lapsed, [:])
        XCTAssertEqual(store.config(for: rocket)?.verified[cam.id.uuidString],
                       seenAt.addingTimeInterval(120))

        store.resetRun(for: rocket)
        let cleared = makeStore().config(for: rocket)
        XCTAssertEqual(cleared?.checked, [:])
        XCTAssertEqual(cleared?.verified, [:])
        XCTAssertEqual(cleared?.lapsed, [:])
        XCTAssertNil(cleared?.launchedAt)
        XCTAssertFalse(makeStore().hasRunState(for: rocket))
        XCTAssertEqual(cleared?.assignedIds, [log.id, cam.id, hand.id], "a reset leaves the list alone")
    }

    /// What does not apply is part of the run: kept with its reason, never
    /// beside a tick or a lapse for the same step, and gone at a reset.
    func testWhatDoesNotApplyIsKeptUntilTheRocketSaysOtherwiseOrAReset() {
        let store = makeMigratedStore()
        let armed = store.addMasterItem(.auto(.pyroContinuity))
        let cam = store.addMasterItem(.auto(.cameraRecording))
        let log = store.addMasterItem(.auto(.loggingActive))
        let rocket = UUID()
        for step in [armed, cam, log] { store.assign(step.id, to: rocket) }
        let seenAt = Date(timeIntervalSinceReferenceDate: 700_000_000)

        store.record(PreflightObservation(notApplicable: [armed.id: "No pyro channels enabled"]),
                     for: rocket)
        XCTAssertEqual(makeStore().config(for: rocket)?.notApplicable,
                       [armed.id.uuidString: "No pyro channels enabled"])
        // It counts as done, so it is something for Reset to clear.
        XCTAssertTrue(makeStore().hasRunState(for: rocket))

        // A step that lapsed and then stops applying loses the lapse.
        store.record(PreflightObservation(verified: [cam.id]), for: rocket, at: seenAt)
        store.record(PreflightObservation(lapsed: [cam.id]), for: rocket)
        store.record(PreflightObservation(notApplicable: [cam.id: "No camera on this rocket"]), for: rocket)
        XCTAssertEqual(store.config(for: rocket)?.lapsed, [:])
        XCTAssertEqual(store.config(for: rocket)?.notApplicable[cam.id.uuidString],
                       "No camera on this rocket")

        // One the run holds as good is never also not applicable.
        store.record(PreflightObservation(verified: [log.id]), for: rocket, at: seenAt)
        store.record(PreflightObservation(notApplicable: [log.id: "stale"]), for: rocket)
        XCTAssertNil(store.config(for: rocket)?.notApplicable[log.id.uuidString])
        XCTAssertEqual(store.config(for: rocket)?.verified[log.id.uuidString], seenAt)

        // The rocket reports on it after all: by a tick, or by saying it is not met.
        store.record(PreflightObservation(verified: [cam.id]), for: rocket, at: seenAt)
        XCTAssertNil(store.config(for: rocket)?.notApplicable[cam.id.uuidString])
        store.record(PreflightObservation(applicable: [armed.id]), for: rocket)
        XCTAssertEqual(store.config(for: rocket)?.notApplicable, [:])

        store.record(PreflightObservation(notApplicable: [armed.id: "No pyro channels enabled"]),
                     for: rocket)
        store.resetRun(for: rocket)
        XCTAssertEqual(makeStore().config(for: rocket)?.notApplicable, [:])
        XCTAssertFalse(makeStore().hasRunState(for: rocket))
    }

    /// A run that holds nothing but a step that does not apply is still a
    /// run: the step counts as done until Reset clears it, and Reset can.
    func testAResetClearsARunThatHoldsOnlyWhatDoesNotApply() {
        let store = makeMigratedStore()
        let armed = store.addMasterItem(.auto(.pyroContinuity))
        let rocket = UUID()
        store.assign(armed.id, to: rocket)
        XCTAssertFalse(store.hasRunState(for: rocket), "a list alone is no run")

        store.record(PreflightObservation(notApplicable: [armed.id: "No pyro channels enabled"]),
                     for: rocket)
        XCTAssertTrue(makeStore().hasRunState(for: rocket))

        store.resetRun(for: rocket)
        let cleared = makeStore()
        XCTAssertFalse(cleared.hasRunState(for: rocket))
        XCTAssertEqual(cleared.config(for: rocket)?.notApplicable, [:])
        XCTAssertEqual(cleared.config(for: rocket)?.assignedIds, [armed.id],
                       "a reset leaves the list alone")
    }

    /// A step recorded as not applying, then a look that waits on it (a pyro
    /// channel enabled since): the record is dropped, so the step is not
    /// counted as done once the link is gone.
    func testALookThatWaitsOnAStepDropsTheRecordThatItDoesNotApply() {
        let store = makeMigratedStore()
        let cont = store.addMasterItem(.auto(.pyroContinuity))
        let rocket = UUID()
        store.assign(cont.id, to: rocket)
        func look(_ ctx: PreflightAutoContext) {
            store.record(PreflightChecklist.observe(items: store.effectiveItems(for: rocket),
                                                    config: store.config(for: rocket), ctx: ctx),
                         for: rocket)
        }
        func isComplete(_ ctx: PreflightAutoContext) -> Bool {
            PreflightChecklist.progress(items: store.effectiveItems(for: rocket),
                                        config: store.config(for: rocket), ctx: ctx).isComplete
        }
        let gone = PreflightAutoContext()

        // No channel enabled: recorded, and it counts with the link gone.
        var settings = RocketProfile.makeDefault(name: "r")
        settings.owned = [.pyro]
        var pad = PreflightAutoContext(isConnected: true, hasTelemetry: true, profile: settings)
        look(pad)
        XCTAssertEqual(makeStore().config(for: rocket)?.notApplicable,
                       [cont.id.uuidString: "No pyro channels enabled"])
        XCTAssertTrue(isComplete(gone))

        // With no link the record stays, whatever the phone's settings say.
        settings.pyro1Enabled = true
        var away = gone
        away.profile = settings
        look(away)
        XCTAssertEqual(store.config(for: rocket)?.notApplicable.count, 1)

        // Channel 1 enabled and not tested yet: the connected look drops it.
        pad.profile = settings
        look(pad)
        XCTAssertEqual(makeStore().config(for: rocket)?.notApplicable, [:])
        XCTAssertFalse(makeStore().hasRunState(for: rocket))
        XCTAssertFalse(isComplete(gone))
    }

    func testAnEmptyObservationWritesNothing() {
        let store = makeMigratedStore()
        let rocket = UUID()
        store.record(PreflightObservation(), for: rocket)
        XCTAssertNil(store.config(for: rocket), "no config made, so no file written per telemetry frame")
    }

    /// Every link, frame, sync state and pyro setting, with and without a
    /// setting yet to be sent, against every record a run can hold.  A look is
    /// written once: the same look again has nothing to write, or the file
    /// would be written with every frame, and no row reads differently for it.
    /// While a board is yet to be sent something the settings step is not done,
    /// and with no link nothing but that is written.  A flown list reads its
    /// record alone.
    func testEveryLookIsWrittenOnce() throws {
        let store = makeMigratedStore()
        let steps = PreflightItemKind.allCases.filter(\.isAuto).map { store.addMasterItem(.auto($0)) }
        let sync = try XCTUnwrap(steps.first { $0.kind == .settingsSynced })
        let ids = steps.map(\.id)
        let t0 = Date(timeIntervalSince1970: 1_700_000_000)

        // The rocket's pyro channels: not known, all off, the first on.
        var off = RocketProfile.makeDefault(name: "r")
        off.owned = [.pyro]
        var on = off
        on.pyro1Enabled = true
        // Everything good on the pad, and everything bad.
        var good = TelemetryData()
        good.state = "READY"
        good.flight_status_bits = 0x60                      // camera, logging
        good.pyro_status_bits = 0x003                       // armed, channel 1 present
        good.sensor_health = 0x0100_0001                    // channel 1 measured present
        (good.num_sats, good.latitude, good.longitude) = (9, 38, -77)
        var bad = TelemetryData()
        bad.state = "READY"
        bad.sensor_health = 0x0300_0001                     // channel 1 measured open
        var replayed = good, unpowered = good, landed = good
        replayed.data_status = .stale
        unpowered.state = "OFF"
        landed.state = "LANDED"

        var looks: [PreflightAutoContext] = []
        for settings in [RocketProfile.makeDefault(name: "new"), off, on] {
            for owed in [nil, "Waiting to send: Pyro."] {
                looks.append(PreflightAutoContext(owedSettings: owed, profile: settings))
                for frame in [nil, good, bad, replayed, unpowered, landed] {
                    let relay = PreflightAutoContext(isConnected: true, hasTelemetry: frame != nil, isRelay: true,
                                                     telemetry: frame ?? TelemetryData(), owedSettings: owed,
                                                     profile: settings)
                    looks.append(relay)
                    for state in [ActiveRocketSyncer.SyncState.synced, .reading, .sending([.pyro])] {
                        for flightStabilization in [FlightStabilizationStateCheck.agrees, .rocketOff] {
                            var direct = relay
                            direct.isRelay = false
                            (direct.syncState, direct.flightStabilization) = (state, flightStabilization)
                            (direct.rocketConfigRead, direct.loraRegion) = (true, 1)
                            looks.append(direct)
                        }
                    }
                }
            }
        }
        let doesNotApply = Dictionary(uniqueKeysWithValues: ids.map { ($0, "Not on this rocket") })
        let records: [[PreflightObservation]] = [
            [], [PreflightObservation(verified: ids)],
            [PreflightObservation(verified: ids), PreflightObservation(lapsed: ids)],
            [PreflightObservation(notApplicable: doesNotApply)],
        ]

        for record in records {
            for flown in [false, true] {
                for ctx in looks {
                    let rocket = UUID()
                    for seen in record { store.record(seen, for: rocket, at: t0) }
                    if flown { store.record(PreflightObservation(launched: true), for: rocket, at: t0) }
                    func look() -> PreflightObservation {
                        PreflightChecklist.observe(items: steps, config: store.config(for: rocket), ctx: ctx)
                    }
                    /// The time a step was seen good first is not in it.
                    func row(_ step: PreflightItem, in ctx: PreflightAutoContext) -> PreflightAutoState? {
                        let state = PreflightChecklist.autoState(step, in: ctx, config: store.config(for: rocket))
                        if case .good = state { return .good(since: nil) }
                        return state
                    }
                    let seen = look(), rows = steps.map { row($0, in: ctx) }
                    let held = store.config(for: rocket)?.verified[sync.id.uuidString] != nil
                    store.record(seen, for: rocket, at: t0)
                    XCTAssertTrue(look().isEmpty, "\(ctx) \(record)")

                    if flown {
                        XCTAssertTrue(seen.isEmpty, "\(ctx) \(record)")
                        XCTAssertEqual(rows, steps.map { row($0, in: PreflightAutoContext()) }, "\(ctx) \(record)")
                        continue
                    }
                    if !ctx.isConnected {
                        XCTAssertEqual(seen, PreflightObservation(lapsed: held && ctx.owedSettings != nil ? [sync.id] : []),
                                       "\(ctx) \(record)")
                    }
                    if PreflightChecklist.showsFlight(ctx) { continue }
                    XCTAssertEqual(rows, steps.map { row($0, in: ctx) }, "\(ctx) \(record)")
                    if ctx.owedSettings != nil {
                        XCTAssertEqual(row(sync, in: ctx)?.countsAsDone, false, "\(ctx) \(record)")
                    }
                }
            }
        }
    }

    func testTakingAStepOffARocketDropsWhatTheAppSawOfIt() {
        let store = makeMigratedStore()
        let log = store.addMasterItem(.auto(.loggingActive))
        let cam = store.addMasterItem(.auto(.cameraRecording))
        let rocket = UUID()
        store.assign(log.id, to: rocket)
        store.assign(cam.id, to: rocket)
        store.record(PreflightObservation(verified: [log.id, cam.id]), for: rocket)
        store.unassign(log.id, from: rocket)
        XCTAssertNil(store.config(for: rocket)?.verified[log.id.uuidString])
        store.deleteMasterItem(cam.id)
        XCTAssertEqual(store.config(for: rocket)?.verified, [:])

        let armed = store.addMasterItem(.auto(.pyroContinuity))
        store.assign(armed.id, to: rocket)
        store.record(PreflightObservation(notApplicable: [armed.id: "No pyro channels enabled"]),
                     for: rocket)
        store.unassign(armed.id, from: rocket)
        XCTAssertEqual(store.config(for: rocket)?.notApplicable, [:])
        // On no list but still recorded: deleting it from the menu clears that
        // too.
        let cont = store.addMasterItem(.auto(.pyroContinuity))
        store.record(PreflightObservation(notApplicable: [cont.id: "No pyro channels enabled"]),
                     for: rocket)
        store.deleteMasterItem(cont.id)
        XCTAssertEqual(store.config(for: rocket)?.notApplicable, [:])
    }

    // MARK: - Building a rocket's list

    func testAStepMadeOnARocketJoinsTheMenuAndThatRocketOnly() {
        let store = makeMigratedStore()
        let a = UUID(), b = UUID()
        let step = store.addStep(PreflightItem(title: "Retainer on"), to: a)
        XCTAssertEqual(store.master.items.map(\.id), [step.id])
        XCTAssertEqual(store.effectiveItems(for: a).map(\.id), [step.id])
        XCTAssertTrue(store.effectiveItems(for: b).isEmpty)
        XCTAssertEqual(store.unassignedItems(for: b).map(\.id), [step.id],
                       "it is there for another rocket to add")
        XCTAssertEqual(makeStore().effectiveItems(for: a).map(\.id), [step.id])
    }

    func testCopyingARocketsChecklistTakesStepsAndOrderNotTicks() {
        let store = makeMigratedStore()
        let x = store.addMasterItem(PreflightItem(title: "X"))
        let pad = store.addMasterItem(.heading("Pad"))
        let y = store.addMasterItem(PreflightItem(title: "Y"))
        let z = store.addMasterItem(PreflightItem(title: "Z"))
        let source = UUID(), target = UUID()
        for id in [y.id, pad.id, x.id] { store.assign(id, to: source) }
        store.setChecked(y.id, checked: true, for: source)

        // The target had its own list and ticks: X stays ticked (still on
        // the list), Z's tick goes with Z.
        store.assign(z.id, to: target)
        store.assign(x.id, to: target)
        store.setChecked(z.id, checked: true, for: target)
        store.setChecked(x.id, checked: true, for: target)

        store.copyChecklist(from: source, to: target)
        let reloaded = makeStore()
        XCTAssertEqual(reloaded.effectiveItems(for: target).map(\.id), [y.id, pad.id, x.id])
        XCTAssertFalse(reloaded.isChecked(y.id, for: target), "the source's ticks do not come along")
        XCTAssertTrue(reloaded.isChecked(x.id, for: target))
        XCTAssertFalse(reloaded.isChecked(z.id, for: target))
        XCTAssertTrue(reloaded.isChecked(y.id, for: source), "the source is untouched")

        // Onto itself: nothing.
        store.copyChecklist(from: source, to: source)
        XCTAssertEqual(store.effectiveItems(for: source).map(\.id), [y.id, pad.id, x.id])
    }

    func testHeadingsDoNotUseUpAnAutoCheck() {
        let store = makeMigratedStore()
        store.addMasterItem(.heading("Pad"))
        store.addMasterItem(.auto(.gnssFix))
        XCTAssertEqual(store.masterAutoKinds, [.gnssFix])
    }

    func testCheckedRoundTripAndReset() {
        let store = makeStore()
        let item = store.addMasterItem(PreflightItem(title: "A"))
        let rocket = UUID()

        store.setChecked(item.id, checked: true, for: rocket)
        XCTAssertTrue(makeStore().isChecked(item.id, for: rocket))

        store.setChecked(item.id, checked: false, for: rocket)
        XCTAssertFalse(makeStore().isChecked(item.id, for: rocket))

        store.setChecked(item.id, checked: true, for: rocket)
        store.resetRun(for: rocket)
        XCTAssertFalse(makeStore().isChecked(item.id, for: rocket))
    }

    // MARK: - Robustness

    func testCorruptConfigFileLosesOneRocketNotTheSet() throws {
        let store = makeStore()
        let rocketA = UUID(), rocketB = UUID()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        let b = store.addMasterItem(PreflightItem(title: "B"))
        store.unassign(b.id, from: rocketA)
        store.unassign(a.id, from: rocketB)

        // Corrupt rocket A's file on disk.
        let fileA = tempDir.appendingPathComponent("\(rocketA.uuidString).json")
        try "not json {".data(using: .utf8)!.write(to: fileA)

        let reloaded = makeStore()
        XCTAssertNil(reloaded.config(for: rocketA))
        XCTAssertEqual(reloaded.effectiveItems(for: rocketB).map(\.title), ["B"])
    }

    func testCorruptMasterFileYieldsEmptyMasterButKeepsConfigs() throws {
        let store = makeStore()
        let rocket = UUID()
        let a = store.addMasterItem(PreflightItem(title: "A"))
        store.unassign(a.id, from: rocket)
        store.assign(a.id, to: rocket)

        try "garbage".data(using: .utf8)!
            .write(to: tempDir.appendingPathComponent("master.json"))

        let reloaded = makeStore()
        XCTAssertTrue(reloaded.master.items.isEmpty)
        XCTAssertEqual(reloaded.config(for: rocket)?.assignedIds, [a.id])
    }

    // MARK: - Steps from an older app

    /// "Pyro channels armed" could never be met on the pad and is gone.  A
    /// saved one goes with it, from the menu and from every checklist, record
    /// and all: left in, it would come back as a step to tick by hand, and its
    /// record alone would keep Reset lit on an empty run.
    func testAStepThisAppNoLongerHasLeavesEveryChecklist() throws {
        let armed = UUID(), hand = PreflightItem(title: "Igniter in"), rid = UUID()
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        let menu = """
        {"items":[{"id":"\(armed.uuidString)","title":"Pyro channels armed","detail":"","kind":"pyroArmed"},
        {"id":"\(hand.id.uuidString)","title":"Igniter in","detail":"","kind":"manual"}],
        "updatedAt":800000000,"stepMenuMigrated":true}
        """
        let file = tempDir.appendingPathComponent("master.json")
        try Data(menu.utf8).write(to: file)
        var config = PreflightRocketConfig(profileId: rid)
        config.assignedIds = [armed, hand.id]
        config.notApplicable = [armed.uuidString: "No pyro channels enabled"]
        try JSONEncoder().encode(config).write(to: tempDir.appendingPathComponent("\(rid.uuidString).json"))

        for store in [makeStore(), makeStore()] {   // and it stays gone
            XCTAssertEqual(store.master.items, [hand])
            XCTAssertTrue(store.master.stepMenuMigrated)
            XCTAssertEqual(store.effectiveItems(for: rid), [hand])
            XCTAssertEqual(store.config(for: rid)?.assignedIds, [hand.id])
            XCTAssertFalse(store.hasRunState(for: rid))
        }
        XCTAssertFalse(try String(contentsOf: file, encoding: .utf8).contains("pyroArmed"))
        // A kind that a newer app added still comes in as a step to tick by hand.
        let newer = #"{"id":"\#(UUID().uuidString)","title":"New","kind":"somethingNew"}"#
        XCTAssertEqual(try JSONDecoder().decode(PreflightItem.self, from: Data(newer.utf8)).kind, .manual)
    }

    /// A step keeps the words it was added with. Where those are an older app's
    /// own, it gets today's: the steps about the board said "rocket". What a
    /// person typed stays, and so do the ids the ticks go by.
    func testTheStepsOfAnOlderAppGetTodaysWords() throws {
        let older: [(PreflightItemKind, String, String)] = [
            (.connected, "Rocket powered on & connected", "Verified from the live telemetry link."),
            (.loggingActive, "Flight logging active", "The flight computer is writing the flight log."),
            (.settingsSynced, "Rocket settings confirmed", "The rocket reported its settings and they match the app."),
            (.settingsSynced, "Settings applied to rocket", "The active rocket profile has been pushed and confirmed."),
            (.settingsSynced, "Rocket settings confirmed",
             "The rocket has reported its settings and the active profile matches them."),
            (.pyroContinuity, "Pyro continuity good",
             "Every channel enabled in this rocket's profile shows continuity. Requires the flight battery — "
                 + "USB power alone fakes continuity on all channels."),
            (.pyroContinuity, "Pyro continuity good",
             "Every enabled channel shows continuity. Needs the flight battery: on USB power alone, "
                 + "every channel falsely shows continuity."),
        ]
        let typed = PreflightItem(title: "Rocket on", detail: "Verified from the live telemetry link.", kind: .connected)
        let byHand = PreflightItem(title: "Rocket settings confirmed", detail: "Ask twice.")
        let items = older.map { PreflightItem(title: $0.1, detail: $0.2, kind: $0.0) } + [typed, byHand]
        let rid = UUID()
        try FileManager.default.createDirectory(at: tempDir, withIntermediateDirectories: true)
        try JSONEncoder().encode(PreflightMaster(items: items, stepMenuMigrated: true))
            .write(to: tempDir.appendingPathComponent("master.json"))
        var config = PreflightRocketConfig(profileId: rid)
        config.assignedIds = items.map(\.id)
        config.verified = [items[0].id.uuidString: Date(timeIntervalSinceReferenceDate: 800_000_000)]
        try JSONEncoder().encode(config).write(to: tempDir.appendingPathComponent("\(rid.uuidString).json"))

        let store = makeStore()
        XCTAssertEqual(store.master.items.map(\.id), items.map(\.id))
        for (item, (kind, _, _)) in zip(store.master.items, older) {
            XCTAssertEqual(item.title, kind.defaultTitle)
            XCTAssertEqual(item.detail, kind.defaultDetail)
        }
        XCTAssertEqual(store.master.items[older.count].title, "Rocket on", "typed")
        XCTAssertEqual(store.master.items[older.count].detail, PreflightItemKind.connected.defaultDetail)
        XCTAssertEqual(store.master.items[older.count + 1], byHand)
        XCTAssertEqual(store.config(for: rid)?.verified, config.verified)
    }

    // MARK: - Lenient dates (Android PreflightCodec.dateMs parity)

    /// A hand-checked step is the fact the pad cares about.  One unreadable
    /// timestamp used to throw out of [String: Date], and load()'s `continue`
    /// then reverted the whole airframe to the untouched master list.
    func testMalformedCheckedTimestampKeepsTheTick() throws {
        let store = makeStore()
        let rocket = UUID()
        let kept = store.addMasterItem(PreflightItem(title: "A"))
        let bad = store.addMasterItem(PreflightItem(title: "B"))
        store.moveAssigned(bad.id, by: -1, for: rocket)    // customized: [B, A]
        store.setChecked(kept.id, checked: true, for: rocket)
        store.setChecked(bad.id, checked: true, for: rocket)

        try rewriteConfig(rocket) { json in
            json.replacingOccurrences(
                of: "\"\(bad.id.uuidString)\" : ",
                with: "\"\(bad.id.uuidString)\" : \"not-a-date\", \"_x\" : ")
        }

        let reloaded = makeStore()
        // Both ticks survive, and so does the rest of the rocket's diff.
        XCTAssertTrue(reloaded.isChecked(kept.id, for: rocket))
        XCTAssertTrue(reloaded.isChecked(bad.id, for: rocket))
        XCTAssertEqual(reloaded.config(for: rocket)?.assignedIds, [bad.id, kept.id])
    }

    /// Wrong type for the whole key: empty checked state, but the rocket's
    /// exclusions and extras still load.
    func testWrongTypedCheckedKeyYieldsNoChecksButKeepsTheDiff() throws {
        let store = makeStore()
        let rocket = UUID()
        let item = store.addMasterItem(PreflightItem(title: "A"))
        store.unassign(item.id, from: rocket)
        store.assign(item.id, to: rocket)
        store.setChecked(item.id, checked: true, for: rocket)

        try rewriteConfig(rocket) { json in
            let open = json.range(of: "\"checked\" : {")!
            let close = json.range(of: "}", range: open.upperBound..<json.endIndex)!
            return json.replacingCharacters(
                in: open.lowerBound..<close.upperBound, with: "\"checked\" : []")
        }

        let reloaded = makeStore()
        XCTAssertFalse(reloaded.isChecked(item.id, for: rocket))
        XCTAssertEqual(reloaded.config(for: rocket)?.assignedIds, [item.id])
    }

    /// updatedAt is the other strict Date decode: unreadable on a CONFIG cost
    /// that rocket its whole diff, and on the MASTER cost every rocket its
    /// template.
    func testMalformedUpdatedAtKeepsBothFiles() throws {
        let store = makeStore()
        let rocket = UUID()
        let item = store.addMasterItem(PreflightItem(title: "A"))
        store.unassign(item.id, from: rocket)
        store.assign(item.id, to: rocket)
        store.setChecked(item.id, checked: true, for: rocket)

        try rewriteConfig(rocket) { $0.replacingOccurrences(
            of: "\"updatedAt\" : ", with: "\"updatedAt\" : \"nope\", \"_x\" : ") }
        let masterURL = tempDir.appendingPathComponent("master.json")
        try String(contentsOf: masterURL, encoding: .utf8)
            .replacingOccurrences(of: "\"updatedAt\" : ",
                                  with: "\"updatedAt\" : \"nope\", \"_x\" : ")
            .data(using: .utf8)!.write(to: masterURL)

        let reloaded = makeStore()
        XCTAssertEqual(reloaded.master.items.map(\.title), ["A"])
        XCTAssertTrue(reloaded.isChecked(item.id, for: rocket))
        XCTAssertEqual(reloaded.config(for: rocket)?.assignedIds, [item.id])
    }

    /// Rewrite a rocket's config file on disk.  Asserts the edit actually
    /// changed something — a no-op rewrite would make these tests pass for
    /// the wrong reason.
    private func rewriteConfig(_ profileId: UUID,
                               _ edit: (String) -> String) throws {
        let url = tempDir.appendingPathComponent("\(profileId.uuidString).json")
        let before = try String(contentsOf: url, encoding: .utf8)
        let after = edit(before)
        XCTAssertNotEqual(before, after, "config rewrite was a no-op")
        try after.data(using: .utf8)!.write(to: url)
    }
}

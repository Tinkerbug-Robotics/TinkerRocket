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

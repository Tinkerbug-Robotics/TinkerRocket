//
//  PreflightStore.swift
//  TinkerRocketApp
//
//  Owns the pre-flight Step Menu (`master` in code) and the checklists: each
//  board's own, for the rocket it is in (`ChecklistID`).  A checklist is the
//  steps assigned to it from the menu, in its order, plus the state of the
//  current run (docs/plans/rockets-and-devices.md).
//
//  A run's state (hand ticks, the auto steps the app has seen good, liftoff)
//  is cleared in one place only, `resetRun`, which only the operator calls.
//  Nothing here clears it on a timer, a disconnect or a landing.
//
//  Persistence mirrors RocketProfileStore: JSON files under Application
//  Support (PreflightChecklist/master.json + one file per checklist,
//  <rocket-uuid>.json or <rocket-uuid>_<hardware ID>.json), so a corrupt
//  file loses one checklist, never the master or the set.  The file says
//  whose it is; its name only keeps them apart.  The directory is injectable
//  for unit tests.
//
//  A config file whose rocket was since deleted is inert (nothing lists
//  it) — deleteChecklists(of:) is called from the rocket-delete UI, and any
//  orphan that slips through is a few hundred bytes of harmless JSON.
//

import Foundation
import Combine

final class PreflightStore: ObservableObject {
    // Same swiftlang/swift#87316 workaround as RocketProfileStore: no
    // deinit-time logic, so skip the MainActor executor hop that crashes
    // synchronous XCTest teardown.
    nonisolated deinit {}

    @Published private(set) var master = PreflightMaster()
    @Published private(set) var configs: [ChecklistID: PreflightRocketConfig] = [:]

    private let dir: URL

    init(directory: URL? = nil) {
        if let directory {
            self.dir = directory
        } else {
            let base = FileManager.default.urls(for: .applicationSupportDirectory,
                                                in: .userDomainMask)[0]
            self.dir = base.appendingPathComponent("PreflightChecklist", isDirectory: true)
        }
        try? FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        load()
    }

    // MARK: - Master CRUD

    /// Append a step to the master list.
    @discardableResult
    func addMasterItem(_ item: PreflightItem) -> PreflightItem {
        mutateMaster { $0.items.append(item) }
        return item
    }

    func updateMasterItem(_ id: UUID, _ mutate: (inout PreflightItem) -> Void) {
        mutateMaster { m in
            guard let idx = m.items.firstIndex(where: { $0.id == id }) else { return }
            mutate(&m.items[idx])
        }
    }

    /// Remove a Step Menu step everywhere: from the menu, and from every
    /// checklist and its run.
    func deleteMasterItem(_ id: UUID) {
        mutateMaster { $0.items.removeAll { $0.id == id } }
        for list in configs.keys {
            mutateConfig(list) { c in
                c.assignedIds?.removeAll { $0 == id }
                c.disabledMasterIds.removeAll { $0 == id }
                c.orderedIds.removeAll { $0 == id }
                c.dropRunState(of: id)
            }
        }
    }

    /// Move a Step Menu step one place up (-1) or down (+1).
    func moveMasterItem(_ id: UUID, by delta: Int) {
        mutateMaster { m in
            guard let i = m.items.firstIndex(where: { $0.id == id }) else { return }
            let j = i + delta
            guard m.items.indices.contains(j) else { return }
            m.items.swapAt(i, j)
        }
    }

    // MARK: - A checklist (assigned from the Step Menu)

    /// Step Menu steps not on this checklist, in menu order.
    func unassignedItems(for list: ChecklistID) -> [PreflightItem] {
        let on = Set(effectiveItems(for: list).map(\.id))
        return master.items.filter { !on.contains($0.id) }
    }

    /// Add a Step Menu step to the end of a checklist.
    func assign(_ stepId: UUID, to list: ChecklistID) {
        guard master.items.contains(where: { $0.id == stepId }) else { return }
        editAssigned(list) { ids in
            if !ids.contains(stepId) { ids.append(stepId) }
        }
    }

    /// Take a step off a checklist (it stays in the Step Menu).
    /// Its tick goes with it: put back later, it comes back unticked.
    func unassign(_ stepId: UUID, from list: ChecklistID) {
        editAssigned(list) { $0.removeAll { $0 == stepId } }
        mutateConfig(list) { $0.dropRunState(of: stepId) }
    }

    /// Make a new step on a checklist: it joins the Step Menu (where every
    /// step lives) and the end of this list in one go.
    @discardableResult
    func addStep(_ item: PreflightItem, to list: ChecklistID) -> PreflightItem {
        addMasterItem(item)
        assign(item.id, to: list)
        return item
    }

    /// Give `list` the same steps, in the same order, as `source`.  The run
    /// does not come along; a tick `list` already holds stays only where its
    /// step is still on it.
    func copyChecklist(from source: ChecklistID, to list: ChecklistID) {
        guard source != list else { return }
        let ids = effectiveItems(for: source).map(\.id)
        editAssigned(list) { $0 = ids }
        let kept = Set(ids.map(\.uuidString))
        mutateConfig(list) { c in
            c.checked = c.checked.filter { kept.contains($0.key) }
            c.verified = c.verified.filter { kept.contains($0.key) }
            c.lapsed = c.lapsed.filter { kept.contains($0.key) }
            c.notApplicable = c.notApplicable.filter { kept.contains($0.key) }
        }
    }

    /// Put the starter steps on an empty checklist. Each one the Step Menu has
    /// already is that one, as it is there; the others join the menu.
    func useStarterList(for list: ChecklistID) {
        guard effectiveItems(for: list).isEmpty else { return }
        var added: [PreflightItem] = []
        let ids = PreflightStarter.steps.map { step -> UUID in
            if let there = PreflightStarter.existing(step, in: master.items) { return there.id }
            added.append(step)
            return step.id
        }
        if !added.isEmpty { mutateMaster { $0.items += added } }
        editAssigned(list) { $0 = ids }
    }

    /// Move a step one place up (-1) or down (+1) on a checklist.
    func moveAssigned(_ stepId: UUID, by delta: Int, for list: ChecklistID) {
        editAssigned(list) { ids in
            guard let i = ids.firstIndex(of: stepId) else { return }
            let j = i + delta
            guard ids.indices.contains(j) else { return }
            ids.swapAt(i, j)
        }
    }

    /// Drag-reorder a checklist (List.onMove offsets).
    func moveAssigned(fromOffsets: IndexSet, toOffset: Int, for list: ChecklistID) {
        editAssigned(list) { ids in
            let moving = fromOffsets.sorted(by: >).map { ids.remove(at: $0) }.reversed()
            let dest = toOffset - fromOffsets.count(where: { $0 < toOffset })
            ids.insert(contentsOf: moving, at: max(0, min(dest, ids.count)))
        }
    }

    /// Edit a list's steps, materializing it first from what it shows now
    /// (the whole menu, for a rocket never customized before the Step Menu),
    /// and dropping ids no longer in the menu.
    private func editAssigned(_ list: ChecklistID, _ edit: (inout [UUID]) -> Void) {
        let current = effectiveItems(for: list).map(\.id)
        mutateConfig(list) { c in
            var ids = current
            edit(&ids)
            c.assignedIds = ids
            c.disabledMasterIds = []
            c.extraItems = []
            c.orderedIds = []
        }
    }

    func moveMasterItems(fromOffsets: IndexSet, toOffset: Int) {
        mutateMaster { Self.move(&$0.items, fromOffsets: fromOffsets, toOffset: toOffset) }
    }

    /// Auto kinds already present in the master — the add menu greys these
    /// out (two "camera recording" steps verify the same bit twice).
    var masterAutoKinds: Set<PreflightItemKind> {
        Set(master.items.map(\.kind).filter(\.isAuto))
    }

    // MARK: - The stored lists

    /// The stored config of a list, or nil if it has none: no steps, nothing
    /// ticked.
    func config(for list: ChecklistID) -> PreflightRocketConfig? {
        configs[list]
    }

    /// A list's steps in order (`PreflightChecklist.effectiveItems`).
    func effectiveItems(for list: ChecklistID) -> [PreflightItem] {
        PreflightChecklist.effectiveItems(master: master, config: configs[list])
    }

    /// Whether there is anything to do on a list: headings alone are no
    /// checklist.
    func hasSteps(_ list: ChecklistID) -> Bool {
        effectiveItems(for: list).contains { !$0.kind.isHeading }
    }

    /// The lists that have a step, of any rocket and board: those of boards
    /// that have left the rocket too, which wait for them to come back.
    func listsWithSteps() -> [ChecklistID] {
        configs.keys.filter { !effectiveItems(for: $0).isEmpty }
    }

    /// The list a copy of a rocket starts from: the rocket's own, else that of
    /// the first of `boards` (the ones in it) that has steps, else that of a
    /// board that has left it.  A copy has no board yet, so it gets one list.
    func listToDuplicate(of rocketId: UUID, boards: [String]) -> ChecklistID? {
        let withSteps = listsWithSteps().filter { $0.rocketId == rocketId }
        let first = [ChecklistID(rocketId: rocketId)]
            + boards.map { ChecklistID(rocketId: rocketId, unitID: $0) }
        return first.first(where: withSteps.contains)
            ?? withSteps.min { ($0.unitID ?? "") < ($1.unitID ?? "") }
    }

    /// Give the rockets' own lists to the boards in them.  A rocket has a list
    /// of its own while no board is in it, and every list was the rocket's
    /// before each board had one.  It goes to every board in the rocket that
    /// has no steps yet, and is then gone.  Called with every board's record
    /// at app start and whenever one changes; with nothing to give it writes
    /// nothing.
    ///
    /// A board alone in the rocket takes the run along.  With others in it
    /// nobody knows which board the app saw good, so each gets the hand ticks
    /// only.  A list that has flown goes whole: it is a record, and frozen.
    ///
    /// The tick of "Pyro continuity good" never goes along.  No link reads a
    /// rocket's own list, so that tick is from an app that gave it on USB
    /// power too, where every channel shows continuity.
    func giveListsToBoards(_ boards: [String: BoardRecord]) {
        guard master.stepMenuMigrated else { return }   // no list is explicit yet
        let inRocket = Dictionary(grouping: boards.filter { $0.value.rocketId != nil }.keys,
                                  by: { boards[$0]?.rocketId })
        for own in listsWithSteps() where own.unitID == nil {
            guard let units = inRocket[own.rocketId], var given = configs[own] else { continue }
            if units.count > 1, given.launchedAt == nil {
                given.verified = [:]
                given.lapsed = [:]
                given.notApplicable = [:]
            } else if given.launchedAt == nil {
                for step in effectiveItems(for: own) where step.kind == .pyroContinuity {
                    given.verified[step.id.uuidString] = nil
                }
            }
            var written = true, taken = false
            for unitID in units {
                let list = ChecklistID(rocketId: own.rocketId, unitID: unitID)
                guard effectiveItems(for: list).isEmpty else { continue }
                given.unitID = unitID
                configs[list] = given
                taken = true
                written = write(given, to: configURL(list)) && written
            }
            guard taken else { continue }   // it waits for the next board
            configs.removeValue(forKey: own)
            // Not before every board's is on disk: a full disk must not lose it.
            if written { try? FileManager.default.removeItem(at: configURL(own)) }
        }
    }

    /// SwiftUI's `Array.move(fromOffsets:toOffset:)` semantics without the
    /// SwiftUI import (this is a model file): remove the offsets, then
    /// insert the block at the destination adjusted for the removals above it.
    private static func move(_ items: inout [PreflightItem],
                             fromOffsets: IndexSet, toOffset: Int) {
        let moving = fromOffsets.sorted(by: >).map { items.remove(at: $0) }.reversed()
        let dest = toOffset - fromOffsets.count(where: { $0 < toOffset })
        items.insert(contentsOf: moving, at: dest)
    }

    /// Drop every checklist kept for a rocket (called when it is deleted).
    func deleteChecklists(of rocketId: UUID) {
        for list in configs.keys where list.rocketId == rocketId {
            configs.removeValue(forKey: list)
            try? FileManager.default.removeItem(at: configURL(list))
        }
    }

    // MARK: - Run state (hand ticks, and what the app has seen)

    func setChecked(_ itemId: UUID, checked: Bool, for list: ChecklistID) {
        mutateConfig(list) { c in
            if checked {
                c.checked[itemId.uuidString] = Date()
            } else {
                c.checked.removeValue(forKey: itemId.uuidString)
            }
        }
    }

    func isChecked(_ itemId: UUID, for list: ChecklistID) -> Bool {
        configs[list]?.isChecked(itemId) ?? false
    }

    /// Whether a list's run holds anything a reset would clear.
    func hasRunState(for list: ChecklistID) -> Bool {
        configs[list]?.hasRunState ?? false
    }

    /// Write what one look at the live rocket added to a list's run
    /// (`PreflightChecklist.observe`).  A step seen good is held from now; one
    /// found not met keeps the time it had been good; one that does not
    /// apply is kept with its reason; liftoff is stamped once.  A step is
    /// left in one of the three at most.  An empty observation writes nothing,
    /// so calling this on every telemetry frame costs a file write only when
    /// something changed.
    func record(_ seen: PreflightObservation, for list: ChecklistID, at now: Date = Date()) {
        guard !seen.isEmpty else { return }
        mutateConfig(list) { c in
            for id in seen.verified {
                c.verified[id.uuidString] = now
                c.lapsed.removeValue(forKey: id.uuidString)
                c.notApplicable.removeValue(forKey: id.uuidString)
            }
            for id in seen.lapsed {
                if let was = c.verified.removeValue(forKey: id.uuidString) {
                    c.lapsed[id.uuidString] = was
                    c.notApplicable.removeValue(forKey: id.uuidString)
                }
            }
            for (id, why) in seen.notApplicable where c.verified[id.uuidString] == nil {
                c.notApplicable[id.uuidString] = why
                c.lapsed.removeValue(forKey: id.uuidString)
            }
            for id in seen.applicable {
                c.notApplicable.removeValue(forKey: id.uuidString)
            }
            if seen.launched, c.launchedAt == nil { c.launchedAt = now }
        }
    }

    /// Start a new run: every tick, hand-made or auto, and the liftoff stamp.
    /// The only thing that clears a run, and only the operator calls it.
    func resetRun(for list: ChecklistID) {
        mutateConfig(list) { c in
            c.checked = [:]
            c.verified = [:]
            c.lapsed = [:]
            c.notApplicable = [:]
            c.launchedAt = nil
        }
    }

    // MARK: - Persistence

    private var masterURL: URL { dir.appendingPathComponent("master.json") }

    private func configURL(_ list: ChecklistID) -> URL {
        // A hardware ID is hex; anything else is escaped, so that a name
        // cannot leave the folder.
        let board = list.unitID.map {
            "_" + ($0.addingPercentEncoding(withAllowedCharacters: .alphanumerics) ?? "board")
        } ?? ""
        return dir.appendingPathComponent("\(list.rocketId.uuidString)\(board).json")
    }

    private func mutateMaster(_ mutate: (inout PreflightMaster) -> Void) {
        mutate(&master)
        master.updatedAt = Date()
        write(master, to: masterURL)
    }

    /// All config edits funnel through here — get-or-create, bump
    /// `updatedAt`, persist — so none of the three can be forgotten.
    private func mutateConfig(_ list: ChecklistID,
                              _ mutate: (inout PreflightRocketConfig) -> Void) {
        var config = configs[list]
            ?? PreflightRocketConfig(profileId: list.rocketId, unitID: list.unitID)
        mutate(&config)
        config.updatedAt = Date()
        configs[list] = config
        write(config, to: configURL(list))
    }

    private func load() {
        let decoder = JSONDecoder()
        var retired: [UUID] = []
        if let data = try? Data(contentsOf: masterURL),
           let m = try? decoder.decode(PreflightMaster.self, from: data) {
            master = m
            retired = PreflightMaster.retiredStepIds(in: data)
        }

        let urls = (try? FileManager.default.contentsOfDirectory(
            at: dir, includingPropertiesForKeys: nil)) ?? []
        var loaded: [ChecklistID: PreflightRocketConfig] = [:]
        for url in urls where url.pathExtension == "json" && url != masterURL {
            guard let data = try? Data(contentsOf: url),
                  let c = try? decoder.decode(PreflightRocketConfig.self, from: data)
            else { continue }   // skip corrupt/foreign files — don't fail the set
            loaded[c.list] = c
        }
        configs = loaded
        // A step this app no longer has is out of the menu already; this
        // takes its tick along, and writes the menu without it.
        retired.forEach(deleteMasterItem)
    }

    /// Once, at app start (TinkerRocketAppApp), with every rocket's id: the
    /// move to the Step Menu model (docs/plans/rockets-and-devices.md).
    ///
    /// - A checklist customized the old way (excluded steps, rocket-only
    ///   extras, a custom order) becomes an explicit list in the same run
    ///   order; its extras join the Step Menu with their ids, so ticks still
    ///   match. Orders are worked out against the menu as it was before any
    ///   extra joined it (the current menu minus the pending extras), so no
    ///   rocket picks up another's own steps and a re-run is right too.
    /// - Every other rocket gets that original menu as its list: exactly what
    ///   it showed, since from now on a rocket with no list has no steps.
    /// - The marker is written last; with it set this does nothing.
    ///
    /// Every list is still the rocket's here: `giveListsToBoards` comes after.
    func migrateToStepMenu(rocketIds: [UUID]) {
        guard !master.stepMenuMigrated else { return }
        let pending = configs.values.filter(\.needsStepMenuMigration)
            .sorted { $0.profileId.uuidString < $1.profileId.uuidString }

        let extraIds = Set(pending.flatMap { $0.extraItems.map(\.id) })
        let original = PreflightMaster(items: master.items.filter { !extraIds.contains($0.id) })
        let orders = Dictionary(uniqueKeysWithValues: pending.map {
            ($0.list, PreflightChecklist.effectiveItems(master: original, config: $0).map(\.id))
        })

        let originalIds = original.items.map(\.id)
        let untouched = Set(rocketIds.map { ChecklistID(rocketId: $0) }).union(configs.keys)
            .filter { orders[$0] == nil && configs[$0]?.assignedIds == nil }
        for list in untouched.sorted(by: { $0.rocketId.uuidString < $1.rocketId.uuidString }) {
            mutateConfig(list) { $0.assignedIds = originalIds }
        }

        var extras: [PreflightItem] = []
        for c in pending {
            for e in c.extraItems where !master.items.contains(where: { $0.id == e.id })
                && !extras.contains(where: { $0.id == e.id }) {
                extras.append(e)
            }
        }
        if !extras.isEmpty { mutateMaster { $0.items += extras } }

        for c in pending {
            var migrated = c
            migrated.assignedIds = orders[c.list] ?? []
            migrated.disabledMasterIds = []
            migrated.extraItems = []
            migrated.orderedIds = []
            configs[c.list] = migrated
            write(migrated, to: configURL(c.list))
        }
        mutateMaster { $0.stepMenuMigrated = true }
    }

    /// False when the file could not be written.
    @discardableResult
    private func write<T: Encodable>(_ value: T, to url: URL) -> Bool {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        guard let data = try? encoder.encode(value) else { return false }
        return (try? data.write(to: url, options: .atomic)) != nil
    }
}

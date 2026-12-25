//
//  PreflightStore.swift
//  TinkerRocketApp
//
//  Owns the pre-flight Step Menu (`master` in code) and each rocket's
//  checklist: the steps assigned to it from the menu, in its order, plus the
//  state of the current run (docs/plans/rockets-and-devices.md).
//
//  A run's state (hand ticks, the auto steps the app has seen good, liftoff)
//  is cleared in one place only, `resetRun`, which only the operator calls.
//  Nothing here clears it on a timer, a disconnect or a landing.
//
//  Persistence mirrors RocketProfileStore: JSON files under Application
//  Support (PreflightChecklist/master.json + one <rocket-uuid>.json per
//  configured rocket), so a corrupt file loses one rocket's diff, never
//  the master or the set.  The directory is injectable for unit tests.
//
//  A config file whose rocket was since deleted is inert (nothing lists
//  it) — deleteConfig(_:) is called from the rocket-delete UI, and any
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
    @Published private(set) var configs: [UUID: PreflightRocketConfig] = [:]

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
    /// rocket's checklist and checked state.
    func deleteMasterItem(_ id: UUID) {
        mutateMaster { $0.items.removeAll { $0.id == id } }
        for profileId in configs.keys {
            mutateConfig(profileId) { c in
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

    // MARK: - A rocket's checklist (assigned from the Step Menu)

    /// Step Menu steps not on this rocket's checklist, in menu order.
    func unassignedItems(for rocketId: UUID) -> [PreflightItem] {
        let on = Set(effectiveItems(for: rocketId).map(\.id))
        return master.items.filter { !on.contains($0.id) }
    }

    /// Add a Step Menu step to the end of a rocket's checklist.
    func assign(_ stepId: UUID, to rocketId: UUID) {
        guard master.items.contains(where: { $0.id == stepId }) else { return }
        editAssigned(rocketId) { ids in
            if !ids.contains(stepId) { ids.append(stepId) }
        }
    }

    /// Take a step off a rocket's checklist (it stays in the Step Menu).
    /// Its tick goes with it: put back later, it comes back unticked.
    func unassign(_ stepId: UUID, from rocketId: UUID) {
        editAssigned(rocketId) { $0.removeAll { $0 == stepId } }
        mutateConfig(rocketId) { $0.dropRunState(of: stepId) }
    }

    /// Make a new step on a rocket's checklist: it joins the Step Menu (where
    /// every step lives) and the end of this rocket's list in one go.
    @discardableResult
    func addStep(_ item: PreflightItem, to rocketId: UUID) -> PreflightItem {
        addMasterItem(item)
        assign(item.id, to: rocketId)
        return item
    }

    /// Give `rocketId` the same steps, in the same order, as `sourceId`.
    /// The run does not come along; a tick `rocketId` already holds stays
    /// only where its step is still on the list.
    func copyChecklist(from sourceId: UUID, to rocketId: UUID) {
        guard sourceId != rocketId else { return }
        let ids = effectiveItems(for: sourceId).map(\.id)
        editAssigned(rocketId) { $0 = ids }
        let kept = Set(ids.map(\.uuidString))
        mutateConfig(rocketId) { c in
            c.checked = c.checked.filter { kept.contains($0.key) }
            c.verified = c.verified.filter { kept.contains($0.key) }
            c.lapsed = c.lapsed.filter { kept.contains($0.key) }
            c.notApplicable = c.notApplicable.filter { kept.contains($0.key) }
        }
    }

    /// Move a step one place up (-1) or down (+1) on a rocket's checklist.
    func moveAssigned(_ stepId: UUID, by delta: Int, for rocketId: UUID) {
        editAssigned(rocketId) { ids in
            guard let i = ids.firstIndex(of: stepId) else { return }
            let j = i + delta
            guard ids.indices.contains(j) else { return }
            ids.swapAt(i, j)
        }
    }

    /// Drag-reorder a rocket's checklist (List.onMove offsets).
    func moveAssigned(fromOffsets: IndexSet, toOffset: Int, for rocketId: UUID) {
        editAssigned(rocketId) { ids in
            let moving = fromOffsets.sorted(by: >).map { ids.remove(at: $0) }.reversed()
            let dest = toOffset - fromOffsets.count(where: { $0 < toOffset })
            ids.insert(contentsOf: moving, at: max(0, min(dest, ids.count)))
        }
    }

    /// Edit a rocket's assigned list, materializing it first from what the
    /// rocket shows now (the whole menu, for a rocket never customized), and
    /// dropping ids no longer in the menu.
    private func editAssigned(_ rocketId: UUID, _ edit: (inout [UUID]) -> Void) {
        let current = effectiveItems(for: rocketId).map(\.id)
        mutateConfig(rocketId) { c in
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

    // MARK: - Per-rocket config

    /// The stored config for a rocket, or nil if it has never been
    /// customized (= full master list, nothing checked).
    func config(for profileId: UUID) -> PreflightRocketConfig? {
        configs[profileId]
    }

    /// This rocket's checklist: its assigned steps in order, or the whole
    /// Step Menu for a rocket never customized.
    func effectiveItems(for profileId: UUID) -> [PreflightItem] {
        PreflightChecklist.effectiveItems(master: master, config: configs[profileId])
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

    /// Drop a rocket's whole config (called when the rocket is deleted).
    func deleteConfig(for profileId: UUID) {
        guard configs[profileId] != nil else { return }
        configs.removeValue(forKey: profileId)
        try? FileManager.default.removeItem(at: configURL(profileId))
    }

    // MARK: - Run state (hand ticks, and what the app has seen)

    func setChecked(_ itemId: UUID, checked: Bool, for profileId: UUID) {
        mutateConfig(profileId) { c in
            if checked {
                c.checked[itemId.uuidString] = Date()
            } else {
                c.checked.removeValue(forKey: itemId.uuidString)
            }
        }
    }

    func isChecked(_ itemId: UUID, for profileId: UUID) -> Bool {
        configs[profileId]?.isChecked(itemId) ?? false
    }

    /// Whether a rocket's run holds anything a reset would clear.
    func hasRunState(for profileId: UUID) -> Bool {
        configs[profileId]?.hasRunState ?? false
    }

    /// Write what one look at the live rocket added to a rocket's run
    /// (`PreflightChecklist.observe`).  A step seen good is held from now; one
    /// found not met keeps the time it had been good; one that does not
    /// apply is kept with its reason; liftoff is stamped once.  A step is
    /// left in one of the three at most.  An empty observation writes nothing,
    /// so calling this on every telemetry frame costs a file write only when
    /// something changed.
    func record(_ seen: PreflightObservation, for profileId: UUID, at now: Date = Date()) {
        guard !seen.isEmpty else { return }
        mutateConfig(profileId) { c in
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
    func resetRun(for profileId: UUID) {
        mutateConfig(profileId) { c in
            c.checked = [:]
            c.verified = [:]
            c.lapsed = [:]
            c.notApplicable = [:]
            c.launchedAt = nil
        }
    }

    // MARK: - Persistence

    private var masterURL: URL { dir.appendingPathComponent("master.json") }

    private func configURL(_ profileId: UUID) -> URL {
        dir.appendingPathComponent("\(profileId.uuidString).json")
    }

    private func mutateMaster(_ mutate: (inout PreflightMaster) -> Void) {
        mutate(&master)
        master.updatedAt = Date()
        write(master, to: masterURL)
    }

    /// All config edits funnel through here — get-or-create, bump
    /// `updatedAt`, persist — so none of the three can be forgotten.
    private func mutateConfig(_ profileId: UUID,
                              _ mutate: (inout PreflightRocketConfig) -> Void) {
        var config = configs[profileId] ?? PreflightRocketConfig(profileId: profileId)
        mutate(&config)
        config.updatedAt = Date()
        configs[profileId] = config
        write(config, to: configURL(profileId))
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
        var loaded: [UUID: PreflightRocketConfig] = [:]
        for url in urls where url.pathExtension == "json" && url != masterURL {
            guard let data = try? Data(contentsOf: url),
                  let c = try? decoder.decode(PreflightRocketConfig.self, from: data)
            else { continue }   // skip corrupt/foreign files — don't fail the set
            loaded[c.profileId] = c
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
    func migrateToStepMenu(rocketIds: [UUID]) {
        guard !master.stepMenuMigrated else { return }
        let pending = configs.values.filter(\.needsStepMenuMigration)
            .sorted { $0.profileId.uuidString < $1.profileId.uuidString }

        let extraIds = Set(pending.flatMap { $0.extraItems.map(\.id) })
        let original = PreflightMaster(items: master.items.filter { !extraIds.contains($0.id) })
        let orders = Dictionary(uniqueKeysWithValues: pending.map {
            ($0.profileId, PreflightChecklist.effectiveItems(master: original, config: $0).map(\.id))
        })

        let originalIds = original.items.map(\.id)
        let untouched = Set(rocketIds).union(configs.keys)
            .filter { orders[$0] == nil && configs[$0]?.assignedIds == nil }
        for rid in untouched.sorted(by: { $0.uuidString < $1.uuidString }) {
            mutateConfig(rid) { $0.assignedIds = originalIds }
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
            migrated.assignedIds = orders[c.profileId] ?? []
            migrated.disabledMasterIds = []
            migrated.extraItems = []
            migrated.orderedIds = []
            configs[c.profileId] = migrated
            write(migrated, to: configURL(c.profileId))
        }
        mutateMaster { $0.stepMenuMigrated = true }
    }

    private func write<T: Encodable>(_ value: T, to url: URL) {
        let encoder = JSONEncoder()
        encoder.outputFormatting = [.prettyPrinted, .sortedKeys]
        guard let data = try? encoder.encode(value) else { return }
        try? data.write(to: url, options: .atomic)
    }
}

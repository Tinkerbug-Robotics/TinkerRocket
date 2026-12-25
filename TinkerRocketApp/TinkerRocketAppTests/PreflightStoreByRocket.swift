//
//  PreflightStoreByRocket.swift
//  TinkerRocketAppTests
//
//  The checklist store asked by rocket alone: the list that a rocket has of
//  its own.  For the tests of what one list does, whoever's it is.
//

import Foundation
@testable import TinkerRocketApp

extension PreflightStore {
    private func own(_ rocketId: UUID) -> ChecklistID { ChecklistID(rocketId: rocketId) }

    func config(for rocketId: UUID) -> PreflightRocketConfig? { config(for: own(rocketId)) }
    func effectiveItems(for rocketId: UUID) -> [PreflightItem] { effectiveItems(for: own(rocketId)) }
    func unassignedItems(for rocketId: UUID) -> [PreflightItem] { unassignedItems(for: own(rocketId)) }
    func hasRunState(for rocketId: UUID) -> Bool { hasRunState(for: own(rocketId)) }
    func isChecked(_ itemId: UUID, for rocketId: UUID) -> Bool { isChecked(itemId, for: own(rocketId)) }
    func assign(_ stepId: UUID, to rocketId: UUID) { assign(stepId, to: own(rocketId)) }
    func unassign(_ stepId: UUID, from rocketId: UUID) { unassign(stepId, from: own(rocketId)) }
    @discardableResult
    func addStep(_ item: PreflightItem, to rocketId: UUID) -> PreflightItem { addStep(item, to: own(rocketId)) }
    func copyChecklist(from source: UUID, to rocketId: UUID) {
        copyChecklist(from: own(source), to: own(rocketId))
    }
    func moveAssigned(_ stepId: UUID, by delta: Int, for rocketId: UUID) {
        moveAssigned(stepId, by: delta, for: own(rocketId))
    }
    func moveAssigned(fromOffsets: IndexSet, toOffset: Int, for rocketId: UUID) {
        moveAssigned(fromOffsets: fromOffsets, toOffset: toOffset, for: own(rocketId))
    }
    func setChecked(_ itemId: UUID, checked: Bool, for rocketId: UUID) {
        setChecked(itemId, checked: checked, for: own(rocketId))
    }
    func record(_ seen: PreflightObservation, for rocketId: UUID, at now: Date = Date()) {
        record(seen, for: own(rocketId), at: now)
    }
    func resetRun(for rocketId: UUID) { resetRun(for: own(rocketId)) }
    func deleteConfig(for rocketId: UUID) { deleteChecklists(of: rocketId) }
}

package com.tinkerbug.tinkerrocket.session

import java.util.UUID

// The checklist store asked by rocket alone: the list that a rocket has of its
// own.  For the tests of what one list does, whoever's it is.

internal fun PreflightStore.config(rocketId: UUID) = config(ChecklistId(rocketId))
internal fun PreflightStore.effectiveItems(rocketId: UUID) = effectiveItems(ChecklistId(rocketId))
internal fun PreflightStore.unassignedItems(rocketId: UUID) = unassignedItems(ChecklistId(rocketId))
internal fun PreflightStore.assign(stepId: UUID, rocketId: UUID) = assign(stepId, ChecklistId(rocketId))
internal fun PreflightStore.unassign(stepId: UUID, rocketId: UUID) = unassign(stepId, ChecklistId(rocketId))
internal fun PreflightStore.addStep(item: PreflightItem, rocketId: UUID) = addStep(item, ChecklistId(rocketId))
internal fun PreflightStore.copyChecklist(sourceId: UUID, rocketId: UUID) =
    copyChecklist(ChecklistId(sourceId), ChecklistId(rocketId))
internal fun PreflightStore.moveAssigned(stepId: UUID, delta: Int, rocketId: UUID) =
    moveAssigned(stepId, delta, ChecklistId(rocketId))
internal fun PreflightStore.setChecked(itemId: UUID, checked: Boolean, rocketId: UUID) =
    setChecked(itemId, checked, ChecklistId(rocketId))
internal fun PreflightStore.isChecked(itemId: UUID, rocketId: UUID) = isChecked(itemId, ChecklistId(rocketId))
internal fun PreflightStore.hasRunState(rocketId: UUID) = hasRunState(ChecklistId(rocketId))
internal fun PreflightStore.record(seen: PreflightObservation, rocketId: UUID) = record(seen, ChecklistId(rocketId))
internal fun PreflightStore.resetRun(rocketId: UUID) = resetRun(ChecklistId(rocketId))
internal fun PreflightStore.deleteConfig(rocketId: UUID) = deleteChecklists(rocketId)

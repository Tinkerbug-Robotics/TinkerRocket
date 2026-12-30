//
//  PreflightMasterView.swift
//  TinkerRocketApp
//
//  The pre-flight Step Menu, reached from the front page: every step a
//  checklist can use (docs/plans/rockets-and-devices.md, "the Step Menu").
//  Edits here show on every checklist using the step; hold and drag to
//  reorder. The checklist of each board in a rocket (steps assigned from this
//  menu, in its own order) is one tap away in the Rockets section below, where
//  it is both run and edited (PreflightChecklistView). (In code the menu is
//  still `master`.)
//

import SwiftUI

struct PreflightMasterView: View {
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var profileStore: RocketProfileStore

    /// Item being edited in the sheet; nil id sentinel isn't needed — a
    /// fresh item (not yet in the master) means "adding".
    @State private var editingItem: PreflightItem?
    /// The step waiting on the remove confirmation.
    @State private var removing: PreflightItem?

    var body: some View {
        List {
            Section {
                if preflight.master.items.isEmpty {
                    Text("No steps yet. Add what you must not forget at the pad: wadding, motor retention, igniter…")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(preflight.master.items) { item in
                    PreflightItemRow(item: item)
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .contentShape(Rectangle())
                        .onTapGesture { editingItem = item }
                        .swipeActions(edge: .trailing) {
                            Button(role: .destructive) { removing = item } label: {
                                Label("Remove", systemImage: "trash")
                            }
                        }
                }
                // Hold a step and drag it to reorder.
                .onMove { offsets, dest in
                    preflight.moveMasterItems(fromOffsets: offsets, toOffset: dest)
                }

                StepMenuAdd { editingItem = $0 }
            } header: {
                SectionHeaderWithNote(
                    title: "Step Menu",
                    note: "Steps available for use on any checklist. Add and reorganize steps here for inclusion on the checklists below. Steps marked \u{201C}auto\u{201D} are verified by the app. A heading groups the steps under it.")
            }

            Section {
                if profileStore.rockets.isEmpty {
                    Text("Add a rocket first, from Rockets on the front page.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(profileStore.rockets) { rocket in
                    ChecklistRows(rocketId: rocket.id, title: rocket.name) {
                        Image("RocketIcon")
                            .resizable().renderingMode(.template)
                            .aspectRatio(contentMode: .fit)
                            .frame(width: 22, height: 22)
                            .foregroundColor(.secondary)
                    }
                }
            } header: {
                SectionHeaderWithNote(title: "Rockets",
                                      note: "Each board in a rocket has its own checklist: tick it through, or tap Edit to assign and order its steps.")
            }
        }
        .navigationTitle("Preflight Checklist")
        .confirmationDialog("Remove this step from the Step Menu?",
                            isPresented: Binding(get: { removing != nil },
                                                 set: { if !$0 { removing = nil } }),
                            titleVisibility: .visible) {
            if let step = removing {
                Button("Remove \u{201C}\(step.title)\u{201D}", role: .destructive) {
                    preflight.deleteMasterItem(step.id)
                    removing = nil
                }
            }
            Button("Cancel", role: .cancel) { removing = nil }
        } message: {
            Text("It leaves every checklist too.")
        }
        .sheet(item: $editingItem) { item in
            let isNew = !preflight.master.items.contains { $0.id == item.id }
            PreflightItemEditSheet(item: item, isNew: isNew) { edited in
                if isNew {
                    preflight.addMasterItem(edited)
                } else {
                    preflight.updateMasterItem(edited.id) { $0 = edited }
                }
            }
        }
    }

}

/// The Step Menu's Add Step. A view of its own, as `ChecklistRows` is.
private struct StepMenuAdd: View {
    /// Opens a step to write.
    let edit: (PreflightItem) -> Void
    @EnvironmentObject private var preflight: PreflightStore
    @EnvironmentObject private var fleet: BLEFleet

    var body: some View {
        // The menu is for every rocket, so it goes by all the boards there are.
        let boards = fleet.knownDevices.devices.filter { $0.deviceType == .rocket }
        Menu {
            Button {
                edit(PreflightItem(title: ""))
            } label: {
                Label("Custom Step…", systemImage: "square.and.pencil")
            }
            Button {
                edit(.heading(""))
            } label: {
                Label("Heading…", systemImage: "text.alignleft")
            }
            Divider()
            ForEach(PreflightItemKind.addable(for: AppFeatures(families: boards.map(\.boardFamily))), id: \.self) { kind in
                Button {
                    preflight.addMasterItem(.auto(kind))
                } label: {
                    Label(kind.defaultTitle, systemImage: "bolt.badge.checkmark")
                }
                .disabled(preflight.masterAutoKinds.contains(kind))
            }
        } label: {
            Label("Add Step", systemImage: "plus")
                .preflightWholeRowTap()
        }
    }
}

/// The checklists of a rocket, a row each that opens it: `title`, the board's
/// name under it and how many steps there are.  A view of its own, so that what
/// a connected board sends stays out of a page where a step is being dragged.
struct ChecklistRows<Icon: View>: View {
    let rocketId: UUID
    let title: String
    @ViewBuilder let icon: () -> Icon

    @EnvironmentObject private var fleet: BLEFleet
    @EnvironmentObject private var store: RocketProfileStore
    @EnvironmentObject private var preflight: PreflightStore

    var body: some View {
        let known = fleet.knownDevices
        let lists = known.checklists(of: rocketId, rockets: store, preflight: preflight)
        ForEach(lists, id: \.self) { list in
            NavigationLink {
                PreflightChecklistView(list: list)
            } label: {
                HStack {
                    Label {
                        VStack(alignment: .leading, spacing: 2) {
                            Text(title)
                            if let board = list.unitID.map(known.boardName) ?? (lists.count > 1 ? "No board" : nil) {
                                Text(board)
                                    .font(.caption)
                                    .foregroundColor(.secondary)
                            }
                        }
                    } icon: {
                        icon()
                    }
                    Spacer()
                    Text(summary(list))
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
        }
    }

    /// Steps, not lines: a heading is not something to do.
    private func summary(_ list: ChecklistID) -> String {
        let count = preflight.effectiveItems(for: list).filter { !$0.kind.isHeading }.count
        return count == 1 ? "1 step" : "\(count) steps"
    }
}

/// A section header with a short note under it in small type.
struct SectionHeaderWithNote: View {
    let title: String
    let note: String

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            Text(title)
            Text(note)
                .font(.caption)
                .foregroundColor(.secondary)
                .textCase(nil)
                .fixedSize(horizontal: false, vertical: true)
        }
    }
}

/// One checklist step as it renders in the editors: kind badge + title +
/// detail caption.  A heading reads as one: bold, with no detail.
struct PreflightItemRow: View {
    let item: PreflightItem

    private var icon: String {
        if item.kind.isHeading { return "text.alignleft" }
        return item.kind.isAuto ? "bolt.badge.checkmark" : "square.and.pencil"
    }

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: icon)
                .foregroundColor(item.kind.isAuto ? .teal : .secondary)
                .frame(width: 24)
            VStack(alignment: .leading, spacing: 2) {
                Text(item.title.isEmpty
                     ? (item.kind.isHeading ? "Untitled heading" : "Untitled step")
                     : item.title)
                    .fontWeight(item.kind.isHeading ? .semibold : .regular)
                if item.kind.isHeading {
                    Text("Heading")
                        .font(.caption2)
                        .foregroundColor(.secondary)
                } else if !item.detail.isEmpty {
                    Text(item.detail)
                        .font(.caption)
                        .foregroundColor(.secondary)
                        .lineLimit(2)
                }
                if item.kind.isAuto {
                    Text("Auto — verified by the app")
                        .font(.caption2)
                        .foregroundColor(.teal)
                }
            }
        }
    }
}

/// Add/edit sheet for a single step or heading.  The kind is fixed at
/// creation (a manual step can't become an auto one — the id would carry
/// stale checked state); title and detail stay editable, and a heading has
/// only its title.  `isNew` comes from the caller: read off the title, the
/// sheet renamed itself "Edit Step" at the first letter typed.
struct PreflightItemEditSheet: View {
    @State var item: PreflightItem
    var isNew: Bool = false
    let onSave: (PreflightItem) -> Void
    @Environment(\.dismiss) private var dismiss

    private var noun: String { item.kind.isHeading ? "Heading" : "Step" }

    var body: some View {
        NavigationView {
            Form {
                Section {
                    TextField("Title", text: $item.title)
                    if !item.kind.isHeading {
                        TextField("Detail (optional)", text: $item.detail, axis: .vertical)
                            .lineLimit(1...4)
                    }
                } footer: {
                    VStack(alignment: .leading, spacing: 4) {
                        if item.kind.isAuto {
                            Text("Verified automatically. You can edit the label, not the check.")
                        }
                        if item.kind.isHeading {
                            Text("A heading groups the steps under it. It is not ticked.")
                        }
                        if !isNew {
                            Text("The change shows on every checklist that uses this \(noun.lowercased()).")
                        }
                    }
                }
            }
            .navigationTitle(isNew ? "New \(noun)" : "Edit \(noun)")
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .cancellationAction) {
                    Button("Cancel") { dismiss() }
                }
                ToolbarItem(placement: .confirmationAction) {
                    Button("Save") {
                        onSave(item)
                        dismiss()
                    }
                    .disabled(item.title.trimmingCharacters(in: .whitespaces).isEmpty)
                }
            }
        }
    }
}

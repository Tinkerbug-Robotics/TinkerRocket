//
//  PreflightMasterView.swift
//  TinkerRocketApp
//
//  The pre-flight Step Menu, reached from the front page: every step a
//  rocket's checklist can use (docs/plans/rockets-and-devices.md, "the Step
//  Menu"). Edits here show on every rocket using the step; hold and drag to
//  reorder. Each rocket's
//  checklist (steps assigned from this menu, in its own order) is one tap
//  away in the Rockets section below. (In code the menu is still `master`.)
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
                    Text("No steps yet. Add the things you never want to forget at the pad — wadding, motor retention, igniter…")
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

                addMenu
            } header: {
                SectionHeaderWithNote(
                    title: "Step Menu",
                    note: "Steps available for use on any checklist. Add and reorganize steps here for inclusion on rocket specific checklists. Steps marked \u{201C}auto\u{201D} are verified by the app.")
            }

            Section {
                if profileStore.rockets.isEmpty {
                    Text("Add a rocket first (Rockets on the front page) to tailor its checklist.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(profileStore.rockets) { rocket in
                    NavigationLink {
                        PreflightRocketConfigView(rocket: rocket)
                    } label: {
                        HStack {
                            Image("RocketIcon")
                                .resizable().renderingMode(.template)
                                .aspectRatio(contentMode: .fit)
                                .frame(width: 22, height: 22)
                                .foregroundColor(.secondary)
                            Text(rocket.name)
                            Spacer()
                            Text(rocketSummary(rocket))
                                .font(.caption)
                                .foregroundColor(.secondary)
                        }
                    }
                }
            } header: {
                SectionHeaderWithNote(title: "Rockets",
                                      note: "Assign and order steps for each rocket.")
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
            Text("It leaves every rocket's checklist too.")
        }
        .sheet(item: $editingItem) { item in
            PreflightItemEditSheet(item: item) { edited in
                if preflight.master.items.contains(where: { $0.id == edited.id }) {
                    preflight.updateMasterItem(edited.id) { $0 = edited }
                } else {
                    preflight.addMasterItem(edited)
                }
            }
        }
    }

    private var addMenu: some View {
        Menu {
            Button {
                editingItem = PreflightItem(title: "")
            } label: {
                Label("Custom Step…", systemImage: "square.and.pencil")
            }
            Divider()
            ForEach(PreflightItemKind.allCases.filter(\.isAuto), id: \.self) { kind in
                Button {
                    preflight.addMasterItem(.auto(kind))
                } label: {
                    Label(kind.defaultTitle, systemImage: "bolt.badge.checkmark")
                }
                .disabled(preflight.masterAutoKinds.contains(kind))
            }
        } label: {
            Label("Add Step", systemImage: "plus")
        }
    }

    private func rocketSummary(_ rocket: Rocket) -> String {
        let count = preflight.effectiveItems(for: rocket.id).count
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
/// detail caption.
struct PreflightItemRow: View {
    let item: PreflightItem

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: item.kind.isAuto ? "bolt.badge.checkmark" : "square.and.pencil")
                .foregroundColor(item.kind.isAuto ? .teal : .secondary)
                .frame(width: 24)
            VStack(alignment: .leading, spacing: 2) {
                Text(item.title.isEmpty ? "Untitled step" : item.title)
                if !item.detail.isEmpty {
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

/// Add/edit sheet for a single step.  The kind is fixed at creation (a
/// manual step can't become an auto one — the id would carry stale checked
/// state); title and detail stay editable for both.
struct PreflightItemEditSheet: View {
    @State var item: PreflightItem
    let onSave: (PreflightItem) -> Void
    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationView {
            Form {
                Section {
                    TextField("Title", text: $item.title)
                    TextField("Detail (optional)", text: $item.detail, axis: .vertical)
                        .lineLimit(1...4)
                } footer: {
                    if item.kind.isAuto {
                        Text("This step is verified automatically — the label is editable, the check is not.")
                    }
                }
            }
            .navigationTitle(item.title.isEmpty ? "New Step" : "Edit Step")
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

//
//  PreflightRocketConfigView.swift
//  TinkerRocketApp
//
//  One rocket's pre-flight checklist: steps assigned from the Step Menu, in
//  the order the rocket is prepped (docs/plans/rockets-and-devices.md, "the
//  Step Menu"). Hold and drag to reorder, swipe takes a step off, and the
//  menu's other steps are listed below to add. Reached from the Preflight
//  Checklist page's Rockets section and from the rocket's own page.
//
//  The list shown here is exactly what the run screen walks, so the order
//  edited is the order flown.
//

import SwiftUI

struct PreflightRocketConfigView: View {
    /// The rocket whose checklist this is (keyed by its id).
    let rocket: Rocket

    @EnvironmentObject var preflight: PreflightStore

    var body: some View {
        List {
            Section {
                let steps = preflight.effectiveItems(for: rocket.id)
                if steps.isEmpty {
                    Text("No steps yet. Add some from the Step Menu below.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(steps) { item in
                    PreflightItemRow(item: item)
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .swipeActions(edge: .trailing) {
                            Button(role: .destructive) {
                                preflight.unassign(item.id, from: rocket.id)
                            } label: {
                                Label("Remove", systemImage: "minus.circle")
                            }
                        }
                }
                // Hold a step and drag it to reorder.
                .onMove { offsets, dest in
                    preflight.moveAssigned(fromOffsets: offsets, toOffset: dest, for: rocket.id)
                }
            } header: {
                SectionHeaderWithNote(title: "\(rocket.name)\u{2019}s Checklist",
                                      note: "In run order. Hold and drag to reorder; swipe to remove.")
            }

            Section {
                let available = preflight.unassignedItems(for: rocket.id)
                if available.isEmpty {
                    Text("Every Step Menu step is on this rocket\u{2019}s checklist.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(available) { item in
                    HStack {
                        PreflightItemRow(item: item)
                            .frame(maxWidth: .infinity, alignment: .leading)
                        Button {
                            preflight.assign(item.id, to: rocket.id)
                        } label: {
                            Image(systemName: "plus.circle.fill").foregroundColor(.green)
                        }
                        .buttonStyle(.borderless)
                        .accessibilityLabel("Add to \(rocket.name)")
                    }
                }
            } header: {
                SectionHeaderWithNote(title: "Add from Step Menu",
                                      note: "Steps are edited in the Step Menu; changes show on every rocket.")
            }
        }
        .navigationTitle("Checklist")
    }
}

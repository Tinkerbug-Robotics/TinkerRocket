//
//  PreflightRocketConfigView.swift
//  TinkerRocketApp
//
//  One rocket's pre-flight checklist: steps assigned from the Step Menu, in
//  the order the rocket is prepped (docs/plans/rockets-and-devices.md, "the
//  Step Menu"). Arrows move a step, swipe takes it off this rocket, and the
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
                    Text("No steps yet \u{2014} add some from the Step Menu below.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(Array(steps.enumerated()), id: \.element.id) { idx, item in
                    StepRow(item: item,
                            canMoveUp: idx > 0,
                            canMoveDown: idx < steps.count - 1,
                            onUp: { preflight.moveAssigned(item.id, by: -1, for: rocket.id) },
                            onDown: { preflight.moveAssigned(item.id, by: 1, for: rocket.id) })
                        .swipeActions(edge: .trailing) {
                            Button(role: .destructive) {
                                preflight.unassign(item.id, from: rocket.id)
                            } label: {
                                Label("Remove", systemImage: "minus.circle")
                            }
                        }
                }
            } header: {
                Text("\(rocket.name)\u{2019}s Checklist")
            } footer: {
                Text("Run order at the pad. Use the arrows to move a step and swipe to take it off this rocket; it stays in the Step Menu.")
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
                Text("Add from Step Menu")
            } footer: {
                Text("Steps are written and edited in the Step Menu on the Preflight Checklist page, so a change shows on every rocket using it.")
            }
        }
        .navigationTitle("Checklist")
    }
}

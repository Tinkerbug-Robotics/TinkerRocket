//
//  PreflightChecklistView.swift
//  TinkerRocketApp
//
//  One rocket's pre-flight checklist, on one screen.  Tick it through on the
//  flight line; Edit turns the same list into its editor (add steps from the
//  Step Menu or make new ones, drag to reorder, take steps off, copy another
//  rocket's list).  Reached from the rocket's page, the Preflight Checklist
//  page and the dashboard's advisory line, with or without a board connected:
//  the prep-table steps are ticked before the rocket is ever powered.
//
//  Manual steps are ticked by hand.  Auto steps are verified by the app and
//  can't be tapped; once seen good they stay ticked, with their time, until
//  the operator resets the run, and only the rocket itself reporting one bad
//  on the pad, or a setting one of its boards is yet to be sent, takes its
//  tick off (PreflightChecklist.autoState).  Nothing but Reset clears a run.
//

import SwiftUI

// MARK: - Recording

/// Writes what the live rocket shows into the rocket's run, as it changes:
/// auto steps seen good, ones found not met on the pad, liftoff.
/// Every view that evaluates a checklist against a live link carries it, so
/// the record keeps up whichever of them is on screen.  What a link shows,
/// and for which rocket, is `PreflightReading.now` (Models/PreflightLink.swift).
private struct PreflightRunRecorder: ViewModifier {
    let rocketId: UUID
    let seen: PreflightObservation
    @EnvironmentObject var preflight: PreflightStore

    /// What to write and where, watched as one value.  Watching the reading
    /// alone, a change of rocket that left it equal wrote nothing, and one
    /// that changed it wrote the new rocket's reading into the old rocket's
    /// run: the closure still held the rocket it was built with.
    private struct Entry: Equatable {
        let rocketId: UUID
        let seen: PreflightObservation
    }

    func body(content: Content) -> some View {
        let entry = Entry(rocketId: rocketId, seen: seen)
        content
            .onAppear { preflight.record(entry.seen, for: entry.rocketId) }
            .onChange(of: entry) { preflight.record($0.seen, for: $0.rocketId) }
    }
}

extension View {
    fileprivate func recordingPreflight(_ seen: PreflightObservation,
                                        for rocketId: UUID) -> some View {
        modifier(PreflightRunRecorder(rocketId: rocketId, seen: seen))
    }
}

extension View {
    /// A menu that is a list row opens from anywhere on the row.  A bare
    /// label takes taps on its words only, and the rest of the row, which
    /// looks just as tappable, does nothing (found in the Simulator).
    func preflightWholeRowTap() -> some View {
        frame(maxWidth: .infinity, alignment: .leading)
            .contentShape(Rectangle())
    }
}

/// "10:42 AM" for today, "Dec 19, 10:42 AM" for any other day: a tick from
/// an earlier flight day must not read as this morning's.
enum PreflightClock {
    static func text(_ date: Date, now: Date = Date(),
                     calendar: Calendar = .current) -> String {
        if calendar.isDate(date, inSameDayAs: now) {
            return date.formatted(date: .omitted, time: .shortened)
        }
        return date.formatted(.dateTime.month(.abbreviated).day().hour().minute())
    }
}

// MARK: - Entry points

/// A rocket's checklist.  The auto steps read the one connected link that
/// speaks for this rocket (`BLEFleet.link(flying:in:)`), whichever screen it
/// was opened from; with none, the list shows what the run holds.
struct PreflightChecklistView: View {
    let rocketId: UUID

    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var profileStore: RocketProfileStore
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var syncer: ActiveRocketSyncer

    var body: some View {
        // One view whether or not a link is up.  As two (a live screen and a
        // not-connected one), a link coming or going swapped them, and Edit
        // mode, the step being edited and an open confirmation went with the
        // one that left.  The fleet republishes for every connected device and
        // for My Devices, so this is re-read as telemetry arrives and as a
        // board gets another name, ID or kind.
        let reading = PreflightReading.now(rocketId: rocketId, fleet: fleet,
                                           profileStore: profileStore,
                                           preflight: preflight, syncer: syncer)
        PreflightChecklistBody(rocketId: rocketId, ctx: reading.ctx,
                               profile: reading.profile, seen: reading.seen,
                               pause: reading.pause)
    }
}

/// A rocket's checklist as the dashboard's sheet.  The rocket is fixed when
/// the sheet opens: a base station that moves on to another board must not
/// turn the list under the operator's thumb into that board's rocket's.
struct PreflightChecklistSheet: View {
    let rocketId: UUID

    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationView {
            PreflightChecklistView(rocketId: rocketId)
                .toolbar {
                    ToolbarItem(placement: .cancellationAction) {
                        Button("Close") { dismiss() }
                    }
                }
        }
    }
}

// MARK: - The screen

private struct PreflightChecklistBody: View {
    let rocketId: UUID
    let ctx: PreflightAutoContext
    /// The rocket's settings, while a link speaks for it.
    let profile: RocketProfile?
    let seen: PreflightObservation
    /// Why the auto steps are not being read through a connected base station.
    let pause: String?

    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var profileStore: RocketProfileStore

    @State private var editing = false
    /// The step in the edit sheet; one not yet in the Step Menu is being made.
    @State private var editingItem: PreflightItem?
    @State private var confirmReset = false
    /// The rocket whose checklist is waiting on the replace confirmation.
    @State private var copySource: Rocket?

    private var name: String {
        profileStore.rocket(rocketId)?.name ?? profile?.name ?? "Rocket"
    }

    var body: some View {
        let items = preflight.effectiveItems(for: rocketId)
        let config = preflight.config(for: rocketId)
        List {
            if editing {
                editSections(items)
            } else {
                runSections(items, config)
            }
        }
        // Drag handles while editing; no accidental reorder while ticking.
        .environment(\.editMode, .constant(editing ? .active : .inactive))
        .navigationTitle(editing ? "Edit Checklist" : "Preflight")
        .navigationBarTitleDisplayMode(.inline)
        .toolbar {
            ToolbarItemGroup(placement: .primaryAction) {
                if !editing {
                    Button("Reset") { confirmReset = true }
                        .disabled(!preflight.hasRunState(for: rocketId))
                }
                Button(editing ? "Done" : "Edit") {
                    withAnimation { editing.toggle() }
                }
            }
        }
        .recordingPreflight(seen, for: rocketId)
        .confirmationDialog("Reset \(name)\u{2019}s checklist?", isPresented: $confirmReset,
                            titleVisibility: .visible) {
            Button("Untick Every Step", role: .destructive) {
                preflight.resetRun(for: rocketId)
            }
        } message: {
            Text("Starts a new flight: every tick comes off, the ones you made and the ones the app verified. Nothing else resets this list.")
        }
        .confirmationDialog("Replace this checklist?",
                            isPresented: Binding(get: { copySource != nil },
                                                 set: { if !$0 { copySource = nil } }),
                            titleVisibility: .visible) {
            if let source = copySource {
                Button("Copy \(source.name)\u{2019}s Checklist", role: .destructive) {
                    preflight.copyChecklist(from: source.id, to: rocketId)
                    copySource = nil
                }
            }
            Button("Cancel", role: .cancel) { copySource = nil }
        } message: {
            Text("\(name)\u{2019}s steps and order become the same as \(copySource?.name ?? "the other rocket")\u{2019}s.")
        }
        .sheet(item: $editingItem) { item in
            let isNew = !preflight.master.items.contains { $0.id == item.id }
            PreflightItemEditSheet(item: item, isNew: isNew) { edited in
                if isNew {
                    preflight.addStep(edited, to: rocketId)
                } else {
                    preflight.updateMasterItem(edited.id) { $0 = edited }
                }
            }
        }
    }

    // MARK: Running

    @ViewBuilder
    private func runSections(_ items: [PreflightItem],
                             _ config: PreflightRocketConfig?) -> some View {
        let progress = PreflightChecklist.progress(items: items, config: config, ctx: ctx)
        Section {
            // One row: as separate rows the list ruled a line above and
            // below the progress bar.
            VStack(alignment: .leading, spacing: 10) {
                HStack {
                    VStack(alignment: .leading, spacing: 4) {
                        Text(name)
                            .font(.headline)
                        Text(progressLine(progress))
                            .font(.caption)
                            .foregroundColor(progress.isComplete ? .green : .secondary)
                    }
                    Spacer()
                    if progress.isComplete {
                        // Decorative: the line beside it says "complete".
                        Image(systemName: "checkmark.seal.fill")
                            .font(.title2)
                            .foregroundColor(.green)
                            .accessibilityHidden(true)
                    }
                }
                ProgressView(value: Double(progress.done),
                             total: Double(max(progress.total, 1)))
                    .tint(progress.isComplete ? .green : .orange)
                if let line = runLine(config) {
                    Text(line)
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                // A frozen run reads its record alone: nothing is paused.
                if let pause, config?.launchedAt == nil,
                   items.contains(where: { $0.kind.isAuto }) {
                    Text(pause)
                        .font(.caption)
                        .foregroundColor(.orange)
                }
                // #878: one quiet line, never a block — see
                // PreflightChecklist.deploymentRedundancyAdvisory.
                if let advisory = PreflightChecklist.deploymentRedundancyAdvisory(profile) {
                    Text(advisory)
                        .font(.caption)
                        .foregroundColor(.orange)
                }
            }
            .padding(.vertical, 4)
        }

        if items.isEmpty {
            Section {
                Text("No steps yet. Add the ones this rocket needs: from the Step Menu, new ones, or another rocket\u{2019}s checklist.")
                    .font(.caption)
                    .foregroundColor(.secondary)
                Button {
                    withAnimation { editing = true }
                } label: {
                    Label("Add Steps", systemImage: "plus")
                }
            }
        }

        ForEach(PreflightChecklist.sections(items)) { section in
            Section {
                if section.steps.isEmpty {
                    Text("No steps under this heading.")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
                ForEach(section.steps) { item in
                    row(item, config)
                }
            } header: {
                if let heading = section.heading {
                    headingHeader(heading, PreflightChecklist.progress(
                        items: section.steps, config: config, ctx: ctx))
                }
            }
        }

        if items.contains(where: { $0.kind.isAuto }) {
            Text("Steps marked \u{201C}auto\u{201D} are verified by the app, not by hand. Once seen good they stay ticked until you reset. If the rocket reports one bad while it is on the pad, its tick comes off. \u{201C}Board settings confirmed\u{201D} also comes off when a board still has to be sent a setting.")
                .font(.caption)
                .foregroundColor(.secondary)
                .listRowBackground(Color.clear)
        }
    }

    private func progressLine(_ progress: PreflightProgress) -> String {
        if progress.total == 0 { return "No steps yet" }
        if progress.isComplete { return "All \(progress.total) steps complete" }
        return "\(progress.done) of \(progress.total) steps done"
    }

    /// Where the run stands in time, so last week's ticks never pass for
    /// today's: flown (frozen), or begun at the earliest tick.
    private func runLine(_ config: PreflightRocketConfig?) -> String? {
        if let launched = config?.launchedAt {
            return "Flown \(PreflightClock.text(launched)). The list stands as it was at liftoff. Reset to start the next flight."
        }
        if let started = config?.runStartedAt {
            return "Started \(PreflightClock.text(started)). Ticks stay until you reset."
        }
        return nil
    }

    private func headingHeader(_ heading: PreflightItem,
                               _ progress: PreflightProgress) -> some View {
        HStack {
            Text(heading.title)
            Spacer()
            if progress.total > 0 {
                Text("\(progress.done)/\(progress.total)")
                    .foregroundColor(progress.isComplete ? .green : .secondary)
            }
        }
        .font(.subheadline.weight(.semibold))
        .foregroundColor(.primary)
        .textCase(nil)
    }

    @ViewBuilder
    private func row(_ item: PreflightItem, _ config: PreflightRocketConfig?) -> some View {
        if let state = PreflightChecklist.autoState(item, in: ctx, config: config) {
            autoRow(item, state)
        } else {
            manualRow(item, checkedAt: config?.checked[item.id.uuidString])
        }
    }

    private func manualRow(_ item: PreflightItem, checkedAt: Date?) -> some View {
        let checked = checkedAt != nil
        return Button {
            preflight.setChecked(item.id, checked: !checked, for: rocketId)
        } label: {
            HStack(spacing: 10) {
                Image(systemName: checked ? "checkmark.circle.fill" : "circle")
                    .font(.title3)
                    .foregroundColor(checked ? .green : .secondary)
                VStack(alignment: .leading, spacing: 2) {
                    Text(item.title)
                        .foregroundColor(checked ? .secondary : .primary)
                        .strikethrough(checked, color: .secondary)
                    if !item.detail.isEmpty {
                        Text(item.detail)
                            .font(.caption)
                            .foregroundColor(.secondary)
                    }
                }
                Spacer()
                if let checkedAt {
                    Text(PreflightClock.text(checkedAt))
                        .font(.caption2)
                        .foregroundColor(.secondary)
                }
            }
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .accessibilityValue(checked ? "Checked" : "Not checked")
    }

    private func autoRow(_ item: PreflightItem, _ state: PreflightAutoState) -> some View {
        HStack(spacing: 10) {
            stateIcon(state)
                .font(.title3)
            VStack(alignment: .leading, spacing: 2) {
                Text(item.title)
                    .foregroundColor(state.countsAsDone ? .secondary : .primary)
                autoCaption(item, state)
                    .font(.caption)
            }
            Spacer()
            Text("AUTO")
                .font(.caption2.weight(.semibold))
                .foregroundColor(.teal)
        }
    }

    @ViewBuilder
    private func autoCaption(_ item: PreflightItem, _ state: PreflightAutoState) -> some View {
        switch state {
        case .good(let since):
            if let since {
                Text("Verified \(PreflightClock.text(since))").foregroundColor(.secondary)
            } else if !item.detail.isEmpty {
                Text(item.detail).foregroundColor(.secondary)
            }
        case .held(let since, let note):
            Text("Verified \(PreflightClock.text(since))" + (note.map { " \u{00B7} \($0)" } ?? ""))
                .foregroundColor(.secondary)
        case .lapsed(let wasGood, let reason):
            // Some of the settings step's reasons are sentences already.
            Text("\(reason)\(reason.hasSuffix(".") ? "" : ".") Was good \(PreflightClock.text(wasGood)).")
                .foregroundColor(.red)
        case .pending(let reason):
            Text(reason).foregroundColor(.orange)
        case .notApplicable(let reason):
            Text(reason).foregroundColor(.secondary)
        }
    }

    @ViewBuilder
    private func stateIcon(_ state: PreflightAutoState) -> some View {
        switch state {
        case .good, .held:
            Image(systemName: "checkmark.circle.fill").foregroundColor(.green)
                .accessibilityLabel("Verified")
        case .lapsed:
            Image(systemName: "exclamationmark.triangle.fill").foregroundColor(.red)
                .accessibilityLabel("No longer good")
        case .pending:
            Image(systemName: "circle.dashed").foregroundColor(.orange)
                .accessibilityLabel("Not verified")
        case .notApplicable:
            Image(systemName: "minus.circle").foregroundColor(.secondary)
                .accessibilityLabel("Not applicable")
        }
    }

    // MARK: Editing

    @ViewBuilder
    private func editSections(_ items: [PreflightItem]) -> some View {
        Section {
            if items.isEmpty {
                Text("No steps yet. Add some below.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(items) { item in
                HStack(spacing: 10) {
                    Button {
                        preflight.unassign(item.id, from: rocketId)
                    } label: {
                        Image(systemName: "minus.circle.fill").foregroundColor(.red)
                    }
                    .buttonStyle(.borderless)
                    .accessibilityLabel("Remove \(item.title) from \(name)")
                    PreflightItemRow(item: item)
                        .frame(maxWidth: .infinity, alignment: .leading)
                        .contentShape(Rectangle())
                        .onTapGesture { editingItem = item }
                }
            }
            .onMove { offsets, dest in
                preflight.moveAssigned(fromOffsets: offsets, toOffset: dest, for: rocketId)
            }

            newStepMenu
        } header: {
            SectionHeaderWithNote(
                title: "\(name)\u{2019}s Checklist",
                note: "In run order. Drag to reorder, tap a step to change its text. Removing a step takes it off this rocket only.")
        }

        Section {
            let available = preflight.unassignedItems(for: rocketId)
            if available.isEmpty {
                Text(preflight.master.items.isEmpty
                     ? "The Step Menu is empty. Make this rocket\u{2019}s first step with New Step."
                     : "Every Step Menu step is on this rocket\u{2019}s checklist.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(available) { item in
                HStack {
                    PreflightItemRow(item: item)
                        .frame(maxWidth: .infinity, alignment: .leading)
                    Button {
                        preflight.assign(item.id, to: rocketId)
                    } label: {
                        Image(systemName: "plus.circle.fill").foregroundColor(.green)
                    }
                    .buttonStyle(.borderless)
                    .accessibilityLabel("Add \(item.title) to \(name)")
                }
            }
        } header: {
            SectionHeaderWithNote(title: "Add from Step Menu",
                                  note: "Steps already made, for this rocket or another.")
        }

        let others = profileStore.rockets.filter {
            $0.id != rocketId && !preflight.effectiveItems(for: $0.id).isEmpty
        }
        if !others.isEmpty {
            Section {
                Menu {
                    ForEach(others) { other in
                        Button(other.name) {
                            if items.isEmpty {
                                preflight.copyChecklist(from: other.id, to: rocketId)
                            } else {
                                copySource = other
                            }
                        }
                    }
                } label: {
                    Label("Copy Another Rocket\u{2019}s Checklist", systemImage: "doc.on.doc")
                        .preflightWholeRowTap()
                }
            } footer: {
                Text("Gives this rocket the other one\u{2019}s steps, in its order.")
            }
        }
    }

    /// New step, made here: it joins the Step Menu and this rocket's list.
    /// An auto check already in the menu is offered under Add from Step Menu
    /// instead (each auto check exists once).
    private var newStepMenu: some View {
        Menu {
            Button {
                editingItem = PreflightItem(title: "")
            } label: {
                Label("Custom Step\u{2026}", systemImage: "square.and.pencil")
            }
            Button {
                editingItem = .heading("")
            } label: {
                Label("Heading\u{2026}", systemImage: "text.alignleft")
            }
            let unused = PreflightItemKind.allCases.filter {
                $0.isAuto && !preflight.masterAutoKinds.contains($0)
            }
            if !unused.isEmpty {
                Divider()
                ForEach(unused, id: \.self) { kind in
                    Button {
                        preflight.addStep(.auto(kind), to: rocketId)
                    } label: {
                        Label(kind.defaultTitle, systemImage: "bolt.badge.checkmark")
                    }
                }
            }
        } label: {
            Label("New Step", systemImage: "plus")
                .preflightWholeRowTap()
        }
    }
}

// MARK: - Dashboard advisory

/// One quiet line below the rocket state banner: checklist progress for
/// the rocket this section's link names, tap to open its checklist.
/// Deliberately compact — it must not add dashboard clutter, and it never
/// recolors the state banner (design decision 2026-08-22: sensor-health
/// owns that).
///
/// The rocket is the link's own (`RocketProfileStore.rocketNamed(by:in:)`),
/// never "the active rocket": that is the one of the board whose settings are
/// synced, and under another rocket's board, a board in no rocket, a base
/// station following someone else or the Virtual Rocket this row used to tick
/// and un-tick the active rocket's list with their telemetry.  Renders nothing
/// when the link names no rocket, or its rocket has no checklist.
///
/// A base station following a board ID that looks shared still names its
/// board's rocket here while one of the person's boards is on the ID, so the
/// line stays and the checklist opens (hand ticks, and the reason its auto
/// steps are paused); the reading below goes through
/// `BLEFleet.link(flying:in:)`, which reads nothing then.  When it names none
/// because it cannot choose between two of the person's boards, and one of
/// their rockets has a checklist, the row says why
/// (`BLEFleet.checklistCannotTell`).
///
/// It is on screen whenever a rocket's dashboard is, so it is also what
/// keeps the run's record of the auto steps up to date at the pad.
struct PreflightAdvisoryRow: View {
    @ObservedObject var device: BLEDevice
    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var profileStore: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    /// Opens the checklist of the rocket this row is showing.
    let onTap: (UUID) -> Void

    var body: some View {
        if let rocketId = profileStore.rocketNamed(by: device, in: fleet)?.rocketId {
            let items = preflight.effectiveItems(for: rocketId)
            if items.contains(where: { !$0.kind.isHeading }) {
                // The same reading the checklist screen shows, through the
                // same link: two sections for one rocket agree, and write
                // the same thing.
                let reading = PreflightReading.now(rocketId: rocketId, fleet: fleet,
                                                   profileStore: profileStore,
                                                   preflight: preflight, syncer: syncer)
                let progress = PreflightChecklist.progress(
                    items: items, config: preflight.config(for: rocketId), ctx: reading.ctx)
                Button(action: { onTap(rocketId) }) {
                    HStack(spacing: 6) {
                        Image(systemName: progress.isComplete
                              ? "checkmark.circle.fill" : "checklist")
                            .foregroundColor(progress.isComplete ? .green : .orange)
                        Text(progress.isComplete
                             ? "Preflight complete"
                             : "Preflight \(progress.done)/\(progress.total)")
                            .foregroundColor(progress.isComplete ? .secondary : .orange)
                        Image(systemName: "chevron.right")
                            .font(.caption2)
                            .foregroundColor(.secondary)
                    }
                    .font(.caption.weight(.semibold))
                    .frame(maxWidth: .infinity)
                }
                .buttonStyle(.plain)
                .recordingPreflight(reading.seen, for: rocketId)
            }
        } else if let why = fleet.checklistCannotTell(
            for: device, in: profileStore,
            hasChecklist: { id in
                preflight.effectiveItems(for: id).contains { !$0.kind.isHeading }
            }) {
            Text(why)
                .font(.caption)
                .foregroundColor(.orange)
                .frame(maxWidth: .infinity, alignment: .leading)
        }
    }
}

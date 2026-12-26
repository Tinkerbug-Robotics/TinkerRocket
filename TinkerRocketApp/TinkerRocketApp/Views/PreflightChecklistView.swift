//
//  PreflightChecklistView.swift
//  TinkerRocketApp
//
//  One pre-flight checklist, a board's in the rocket it flies in, on one
//  screen.  Tick it through on the flight line; Edit turns the same list into
//  its editor (add steps from the Step Menu or make new ones, drag to reorder,
//  take steps off, copy another list).  Reached from the rocket's page, the
//  Preflight Checklist page and the dashboard's advisory line, with or without
//  the board connected: the prep-table steps are ticked before the rocket is
//  ever powered.
//
//  Manual steps are ticked by hand.  Auto steps are verified by the app and
//  can't be tapped; once seen good they stay ticked, with their time, until
//  the operator resets the run, and only the rocket itself reporting one bad
//  on the pad, or a setting the board is yet to be sent, takes its
//  tick off (PreflightChecklist.autoState).  Nothing but Reset clears a run.
//

import SwiftUI

// MARK: - Recording

/// Writes what the live board shows into its list's run, as it changes:
/// auto steps seen good, ones found not met on the pad, liftoff.
/// Every view that evaluates a checklist against a live link carries it, so
/// the record keeps up whichever of them is on screen.  What a link shows,
/// and for which list, is `PreflightReading.now` (Models/PreflightLink.swift).
private struct PreflightRunRecorder: ViewModifier {
    let list: ChecklistID
    let seen: PreflightObservation
    @EnvironmentObject var preflight: PreflightStore

    /// What to write and where, watched as one value.  Watching the reading
    /// alone, a change of list that left it equal wrote nothing, and one
    /// that changed it wrote the new list's reading into the old list's
    /// run: the closure still held the list it was built with.
    private struct Entry: Equatable {
        let list: ChecklistID
        let seen: PreflightObservation
    }

    func body(content: Content) -> some View {
        let entry = Entry(list: list, seen: seen)
        content
            .onAppear { preflight.record(entry.seen, for: entry.list) }
            .onChange(of: entry) { preflight.record($0.seen, for: $0.list) }
    }
}

extension View {
    fileprivate func recordingPreflight(_ seen: PreflightObservation,
                                        for list: ChecklistID) -> some View {
        modifier(PreflightRunRecorder(list: list, seen: seen))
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

/// A board's checklist in its rocket.  The auto steps read the one connected
/// link that speaks for the board (`BLEFleet.link(to:in:)`), whichever screen
/// it was opened from; with none, the list shows what the run holds.
struct PreflightChecklistView: View {
    let list: ChecklistID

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
        let reading = PreflightReading.now(list: list, fleet: fleet,
                                           profileStore: profileStore,
                                           preflight: preflight, syncer: syncer)
        PreflightChecklistBody(list: list, known: fleet.knownDevices, ctx: reading.ctx,
                               profile: reading.profile, seen: reading.seen,
                               pause: reading.pause)
    }
}

/// A checklist as the dashboard's sheet.  Which one is fixed when the sheet
/// opens: a base station that moves on to another board must not turn the list
/// under the operator's thumb into that board's.
struct PreflightChecklistSheet: View {
    let list: ChecklistID

    @Environment(\.dismiss) private var dismiss

    var body: some View {
        NavigationView {
            PreflightChecklistView(list: list)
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
    let list: ChecklistID
    /// My Devices, for what the boards are called.  Observed: a board that gets
    /// another name changes nothing else that is handed in here.
    @ObservedObject var known: KnownDeviceStore
    let ctx: PreflightAutoContext
    /// The rocket's settings, while a link speaks for the board.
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
    /// The checklist that waits on the replace confirmation.
    @State private var copySource: ChecklistID?

    /// What a sentence calls this list, and one it can be copied from.
    private func name(_ list: ChecklistID) -> String {
        known.checklistName(list, rockets: profileStore, preflight: preflight)
    }

    private var name: String { name(list) }

    var body: some View {
        let items = preflight.effectiveItems(for: list)
        let config = preflight.config(for: list)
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
                        .disabled(!preflight.hasRunState(for: list))
                }
                Button(editing ? "Done" : "Edit") {
                    withAnimation { editing.toggle() }
                }
            }
        }
        .recordingPreflight(seen, for: list)
        .confirmationDialog("Reset \(name)\u{2019}s checklist?", isPresented: $confirmReset,
                            titleVisibility: .visible) {
            Button("Untick Every Step", role: .destructive) {
                preflight.resetRun(for: list)
            }
        } message: {
            Text("Starts a new flight: every tick comes off, the ones you made and the ones the app verified. Nothing else resets this list.")
        }
        .confirmationDialog("Replace this checklist?",
                            isPresented: Binding(get: { copySource != nil },
                                                 set: { if !$0 { copySource = nil } }),
                            titleVisibility: .visible) {
            if let source = copySource {
                Button("Copy \(name(source))\u{2019}s Checklist", role: .destructive) {
                    preflight.copyChecklist(from: source, to: list)
                    copySource = nil
                }
            }
            Button("Cancel", role: .cancel) { copySource = nil }
        } message: {
            Text("\(name)\u{2019}s steps and order become the same as \(copySource.map(name) ?? "the other checklist")\u{2019}s.")
        }
        .sheet(item: $editingItem) { item in
            let isNew = !preflight.master.items.contains { $0.id == item.id }
            PreflightItemEditSheet(item: item, isNew: isNew) { edited in
                if isNew {
                    preflight.addStep(edited, to: list)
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
                        Text(profileStore.rocket(list.rocketId)?.name ?? "Rocket")
                            .font(.headline)
                        // Which board's list this is: another one of the
                        // rocket has its own.
                        if let unitID = list.unitID {
                            Text(known.boardName(unitID))
                                .font(.subheadline)
                        }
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
                Text("No steps yet. Add the ones you need: from the Step Menu, new ones, or another checklist.")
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
            Text("Steps marked \u{201C}auto\u{201D} are verified by the app, not by hand. Once seen good they stay ticked until you reset. If the rocket reports one bad while it is on the pad, its tick comes off. \u{201C}Board settings confirmed\u{201D} also comes off when the board still has to be sent a setting.")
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
            preflight.setChecked(item.id, checked: !checked, for: list)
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
                        preflight.unassign(item.id, from: list)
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
                preflight.moveAssigned(fromOffsets: offsets, toOffset: dest, for: list)
            }

            newStepMenu
        } header: {
            SectionHeaderWithNote(
                title: "\(name)\u{2019}s Checklist",
                note: "In run order. Drag to reorder, tap a step to change its text. Removing a step takes it off this checklist only.")
        }

        Section {
            let available = preflight.unassignedItems(for: list)
            if available.isEmpty {
                Text(preflight.master.items.isEmpty
                     ? "The Step Menu is empty. Make this checklist\u{2019}s first step with New Step."
                     : "Every Step Menu step is on this checklist.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(available) { item in
                HStack {
                    PreflightItemRow(item: item)
                        .frame(maxWidth: .infinity, alignment: .leading)
                    Button {
                        preflight.assign(item.id, to: list)
                    } label: {
                        Image(systemName: "plus.circle.fill").foregroundColor(.green)
                    }
                    .buttonStyle(.borderless)
                    .accessibilityLabel("Add \(item.title) to \(name)")
                }
            }
        } header: {
            SectionHeaderWithNote(title: "Add from Step Menu",
                                  note: "Steps already made, for this checklist or another.")
        }

        let others = known.checklistsToCopy(to: list, rockets: profileStore, preflight: preflight)
        if !others.isEmpty {
            Section {
                Menu {
                    ForEach(others, id: \.self) { other in
                        Button(name(other)) {
                            if items.isEmpty {
                                preflight.copyChecklist(from: other, to: list)
                            } else {
                                copySource = other
                            }
                        }
                    }
                } label: {
                    Label("Copy Another Checklist", systemImage: "doc.on.doc")
                        .preflightWholeRowTap()
                }
            } footer: {
                Text("Gives this checklist the other one\u{2019}s steps, in its order.")
            }
        }
    }

    /// New step, made here: it joins the Step Menu and this list.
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
                        preflight.addStep(.auto(kind), to: list)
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
/// the board this section's link names, tap to open its checklist.
/// Deliberately compact — it must not add dashboard clutter, and it never
/// recolors the state banner (design decision 2026-08-22: sensor-health
/// owns that).
///
/// The board is the link's own (`RocketProfileStore.rocketNamed(by:in:)`),
/// never "the active rocket's": that is the one whose settings are synced, and
/// under another board, a board in no rocket, a base station following someone
/// else or the Virtual Rocket this row used to tick and un-tick the active
/// rocket's list with their telemetry.  What it renders, and when nothing, is
/// `BLEFleet.checklistLine`.
///
/// A Board ID that looks shared still names its board here while one of the
/// person's boards is on it, so the line stays and the checklist opens (hand
/// ticks, and the reason its auto steps are paused); the reading below goes
/// through `BLEFleet.link(to:in:)`, which reads nothing then.  When a base
/// station names none because it cannot choose between two of the person's
/// boards, and one of them has a checklist, the row says why.
///
/// It is on screen whenever a rocket's dashboard is, so it is also what
/// keeps the run's record of the auto steps up to date at the pad.
struct PreflightAdvisoryRow: View {
    @ObservedObject var device: BLEDevice
    /// Through a base station: the board heard on this ID; nil for the one it
    /// follows.
    var boardID: UInt8? = nil
    /// In the card of them all (`PreflightLinesCard`), which names the board.
    var inCard = false
    @EnvironmentObject var fleet: BLEFleet
    @EnvironmentObject var preflight: PreflightStore
    @EnvironmentObject var profileStore: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    @Environment(\.preflightLinesInCard) private var linesInCard
    /// Opens the checklist this row is showing.
    let onTap: (ChecklistID) -> Void

    var body: some View {
        if inCard || !linesInCard {
            switch fleet.checklistLine(for: BoardLink(device, boardID: boardID),
                                       in: profileStore, preflight: preflight) {
            case .list(let list):
                progressRow(list)
            case .cannotTell(let why):
                Text(why)
                    .font(.caption)
                    .foregroundColor(.orange)
                    .frame(maxWidth: .infinity, alignment: .leading)
            case nil:
                EmptyView()
            }
        }
    }

    private func progressRow(_ list: ChecklistID) -> some View {
        // The same reading the checklist screen shows, through the same link:
        // two sections for one board agree, and write the same thing.
        let reading = PreflightReading.now(list: list, fleet: fleet,
                                           profileStore: profileStore,
                                           preflight: preflight, syncer: syncer)
        let progress = PreflightChecklist.progress(
            items: preflight.effectiveItems(for: list),
            config: preflight.config(for: list), ctx: reading.ctx)
        let noSteps = progress.total == 0
        let quiet = noSteps || progress.isComplete
        return Button(action: { onTap(list) }) {
            HStack(spacing: 6) {
                Image(systemName: progress.isComplete ? "checkmark.circle.fill" : "checklist")
                    .foregroundColor(progress.isComplete ? .green : noSteps ? .secondary : .orange)
                if inCard {
                    // The other lines are other boards', of this rocket or not.
                    Text(BoardText.checklistName(
                        rocket: profileStore.rocket(list.rocketId)?.name ?? "Rocket",
                        board: fleet.knownDevices.boardName(list.unitID ?? ""), others: true))
                        .foregroundColor(.primary)
                    Spacer(minLength: 8)
                }
                Text(noSteps ? (inCard ? "No steps yet" : "Preflight: no steps yet")
                     : progress.isComplete ? (inCard ? "Complete" : "Preflight complete")
                     : (inCard ? "" : "Preflight ") + "\(progress.done)/\(progress.total)")
                    .foregroundColor(quiet ? .secondary : .orange)
                Image(systemName: "chevron.right")
                    .font(.caption2)
                    .foregroundColor(.secondary)
            }
            .font(inCard ? .subheadline.weight(.semibold) : .caption.weight(.semibold))
            .frame(maxWidth: .infinity)
            .padding(.vertical, inCard ? 8 : 0)
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .recordingPreflight(reading.seen, for: list)
    }
}

private struct PreflightLinesInCardKey: EnvironmentKey {
    static let defaultValue = false
}

extension EnvironmentValues {
    /// The line of this section's checklist is somewhere else on the
    /// dashboard, so the section leaves it out: in the card with every board's,
    /// or in the first of two sections of one board.
    var preflightLinesInCard: Bool {
        get { self[PreflightLinesInCardKey.self] }
        set { self[PreflightLinesInCardKey.self] = newValue }
    }
}

/// The checklist line of every board on the dashboard, together at its top,
/// while there is more than one: each section is several screens tall, so the
/// second board's line under its own state banner would be far below the first.
struct PreflightLinesCard: View {
    let links: [BoardLink]
    let onTap: (BoardLink, ChecklistID) -> Void

    var body: some View {
        VStack(alignment: .leading, spacing: 2) {
            Text("Preflight")
                .font(.caption)
                .foregroundColor(.secondary)
            ForEach(Array(links.enumerated()), id: \.offset) { _, link in
                PreflightAdvisoryRow(device: link.device, boardID: link.boardID, inCard: true) {
                    onTap(link, $0)
                }
            }
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 8)
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.secondarySystemBackground))
        .cornerRadius(10)
    }
}

// MARK: - What the lists are called

extension KnownDeviceStore {
    /// A list by its rocket, and by its board where the rocket has another one
    /// (`BoardText.checklistName`).
    func checklistName(_ list: ChecklistID, rockets: RocketProfileStore, preflight: PreflightStore) -> String {
        let owners = rockets.boards(in: list.rocketId).map(Optional.some)
            + preflight.listsWithSteps().filter { $0.rocketId == list.rocketId }.map(\.unitID)
        return BoardText.checklistName(rocket: rockets.rocket(list.rocketId)?.name ?? "Rocket",
                                       board: list.unitID.map(boardName),
                                       others: owners.contains { $0 != list.unitID })
    }

    /// The checklists of a rocket: one for each board in it, and its own while
    /// there is none, or while that one has steps that no board took.
    func checklists(of rocketId: UUID, rockets: RocketProfileStore, preflight: PreflightStore) -> [ChecklistID] {
        let own = ChecklistID(rocketId: rocketId)
        let boards = rockets.boards(in: rocketId).map { ChecklistID(rocketId: rocketId, unitID: $0) }
        return boards.isEmpty || preflight.hasSteps(own) ? boards + [own] : boards
    }

    /// The lists that `list` can be made a copy of, in the order of the rockets
    /// and by name in each: with steps, any rocket's and any board's, one that
    /// has left its rocket too.
    func checklistsToCopy(to list: ChecklistID, rockets: RocketProfileStore,
                          preflight: PreflightStore) -> [ChecklistID] {
        let all = Dictionary(grouping: preflight.listsWithSteps().filter { $0 != list }, by: \.rocketId)
        return rockets.rockets.flatMap { rocket in
            (all[rocket.id] ?? []).sorted {
                let names = ($0.unitID.map(boardName) ?? "", $1.unitID.map(boardName) ?? "")
                return names.0 == names.1 ? ($0.unitID ?? "") < ($1.unitID ?? "") : names.0 < names.1
            }
        }
    }
}

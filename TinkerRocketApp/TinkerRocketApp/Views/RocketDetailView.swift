//
//  RocketDetailView.swift
//  TinkerRocketApp
//
//  A rocket's page: its name, notes, settings, airframe numbers, recovery and
//  pre-flight checklist, and the boards that fly in it, all reachable with
//  nothing connected. And what every prompt that puts a board in a rocket
//  needs: this page is not one of them. Design:
//  docs/plans/rockets-and-devices.md. Android twin: RocketsScreens.kt.
//

import SwiftUI

// MARK: - Choosing a board's rocket

/// A board that is to go in a rocket, as the prompts for it need it.
struct BoardToMove {
    let unitID: String
    /// Empty when it was never given one.
    let givenName: String
    let family: BoardFamily?
    /// Its direct link, while it has one.
    let link: BLEDevice?

    var name: String { BoardText.boardName(name: givenName, hardwareID: unitID) }
    /// What a rocket made for it is called until the user names it.
    var rocketName: String { givenName.isEmpty ? "Rocket \(unitID.suffix(4))" : givenName }
}

extension BoardToMove {
    init(_ device: BLEDevice) {
        self.init(unitID: device.unitID, givenName: device.unitName, family: device.boardFamily, link: device)
    }

    init(_ record: KnownDevice, link: BLEDevice?) {
        self.init(unitID: record.unitID, givenName: record.effectiveName, family: record.boardFamily, link: link)
    }
}

/// Which rocket a board goes in, as picked in one of those prompts.
enum RocketChoice: Hashable {
    case unchosen
    case new
    case existing(UUID)

    /// Whether the board can go there: a new rocket needs a name.
    func isMade(newName: String, store: RocketProfileStore) -> Bool {
        switch self {
        case .unchosen: return false
        case .new: return !newName.trimmingCharacters(in: .whitespacesAndNewlines).isEmpty
        case .existing(let id): return store.rocket(id) != nil
        }
    }

    /// What the choice does, which every prompt says before the board is
    /// moved. nil when nothing is chosen. A new rocket has no settings yet: it
    /// only reads.
    func text(for board: BoardToMove, store: RocketProfileStore, syncer: ActiveRocketSyncer,
              units: UnitSystem) -> String? {
        var rocket = BoardText.newRocket
        var target: UUID?
        var settings: RocketProfile?
        var others: [String] = []
        switch self {
        case .unchosen:
            return nil
        case .new:
            break
        case .existing(let id):
            guard let existing = store.rocket(id) else { return nil }
            guard store.rocketOfBoard(board.unitID) != id else { return BoardText.alreadyIn(board: board.name) }
            rocket = existing.name
            target = id
            settings = store.settings(of: id)
            others = store.boards(in: id)
        }
        let calibrated = store.magCalElsewhere(board.unitID, than: target)
        return BoardText.moveMessage(
            rocket: rocket, owned: settings?.owned ?? [], family: board.family,
            pyro: settings.map { ActiveRocketSyncer.pyroChannels($0) } ?? [],
            notSent: settings.map { SettingsLimits.notSent($0.owned, $0) } ?? [],
            connected: board.link?.isConnected ?? false,
            canTake: board.link.map { syncer.canTakeSettings($0) } ?? false,
            otherBoards: !others.isEmpty,
            calibratedElsewhere: calibrated.isElsewhere, calibratedIn: calibrated.rocket, units: units)
    }

    /// Put the board in the chosen rocket, creating it first for `.new`.
    func apply(unitID: String, newName: String, store: RocketProfileStore) {
        switch self {
        case .unchosen:
            break
        case .new:
            let rocket = store.addRocket(name: newName)
            store.moveBoard(unitID, to: rocket.id)
        case .existing(let id):
            store.moveBoard(unitID, to: id)
        }
    }
}

/// The "Rocket" section: an existing rocket or a new one with a name, and what
/// the choice does.
struct RocketChoiceSection: View {
    @Binding var choice: RocketChoice
    @Binding var newName: String
    let board: BoardToMove
    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var syncer: ActiveRocketSyncer
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    private var caption: String {
        ["The rocket this board flies in.", choice.text(for: board, store: store, syncer: syncer, units: unitSystem)]
            .compactMap { $0 }.joined(separator: " ")
    }

    var body: some View {
        Section(header: Text("Rocket"), footer: Text(caption)) {
            Picker("Rocket", selection: $choice) {
                if !store.rockets.isEmpty {
                    Text("Choose…").tag(RocketChoice.unchosen)
                }
                ForEach(store.rockets) { r in
                    Text(r.name).tag(RocketChoice.existing(r.id))
                }
                Text("New rocket").tag(RocketChoice.new)
            }
            if choice == .new {
                TextField("New rocket name", text: $newName)
                    .autocapitalization(.words)
            }
        }
    }
}

/// For a connected, set-up board that is in no rocket (its rocket was
/// deleted, or a person or the app took the board out of it): pick one. Over
/// the dashboard, and in the board's settings.
struct WhichRocketSection: View {
    @ObservedObject var device: BLEDevice
    /// The prompt over the dashboard can be put off, and says why it asks.
    var notNow: (() -> Void)? = nil
    @EnvironmentObject var store: RocketProfileStore
    @State private var choice: RocketChoice = .unchosen
    @State private var newName = ""

    private var board: BoardToMove { BoardToMove(device) }

    var body: some View {
        Group {
            Section {
                Label("Which rocket is \(board.name) in?", systemImage: "questionmark.circle")
                    .font(.headline)
                    .accessibilityAddTraits(.isHeader)
                Text(note)
                    .font(.caption).foregroundColor(.secondary)
            }
            RocketChoiceSection(choice: $choice, newName: $newName, board: board)
            Section {
                Button {
                    choice.apply(unitID: device.unitID, newName: newName, store: store)
                } label: {
                    Text("Fly Here").fontWeight(.semibold).frame(maxWidth: .infinity)
                }
                .disabled(!choice.isMade(newName: newName, store: store))
                // Not from where the centered text starts.
                .alignmentGuide(.listRowSeparatorLeading) { _ in 0 }
                if let notNow {
                    Button(action: notNow) {
                        Text("Not Now").foregroundColor(.secondary).frame(maxWidth: .infinity)
                    }
                }
            }
        }
        .onAppear {
            if newName.isEmpty { newName = board.rocketName }
            if store.rockets.isEmpty { choice = .new }
        }
    }

    /// Why the board is in none, when the app knows, else what that means for
    /// it. One that was erased has no settings to keep: its settings say so, too.
    private var note: String {
        let last = store.rocket(store.lastRocket(of: device.unitID))?.name
        if store.unassignReason(of: device.unitID) == .erased { return BoardText.erased(rocket: last) }
        if notNow != nil, let last { return BoardText.lastIn(rocket: last) }
        return BoardText.noRocket
    }
}

// MARK: - Rocket page

struct RocketDetailView: View {
    let rocketId: UUID

    @EnvironmentObject var store: RocketProfileStore
    @EnvironmentObject var fleet: BLEFleet

    @State private var nameText = ""
    @State private var showSettings = false

    private var rocket: Rocket? { store.rocket(rocketId) }

    var body: some View {
        Form {
            if let rocket {
                ChangesUnsavedSection()
                Section("Rocket") {
                    TextField("Name", text: $nameText)
                        .autocapitalization(.words)
                        .onSubmit {
                            store.renameRocket(rocketId, to: nameText)
                            // It may have got another: a second "Atlas" is "Atlas 2".
                            nameText = store.rocket(rocketId)?.name ?? nameText
                        }
                    TextField("Notes", text: Binding(
                        get: { rocket.notes },
                        set: { v in store.updateRocket(rocketId) { $0.notes = v } }),
                              axis: .vertical)
                        .lineLimit(1...4)
                }

                Section(footer: Text(BoardText.settingsCaption(
                    owned: store.owned(by: rocketId),
                    families: fleet.knownDevices.families(store.boards(in: rocketId))))) {
                    Button {
                        showSettings = true
                    } label: {
                        Label("Rocket Settings", systemImage: "gearshape")
                    }
                }

                // The gains are for the fins: where the settings have no fin
                // control, there is nothing to work out.
                if AppFeatures(families: fleet.knownDevices.families(store.boards(in: rocketId))).finControl {
                    Section(footer: Text(AirframeView.caption)) {
                        NavigationLink {
                            AirframeView(rocketId: rocketId)
                        } label: {
                            Label(AirframeView.title, systemImage: "ruler")
                        }
                    }
                }

                pyroSection
                recoverySection(rocket)

                Section {
                    ChecklistRows(rocketId: rocket.id, title: "Preflight Checklist") {
                        Image(systemName: "checklist")
                    }
                }

                boardsSection
            } else {
                Text("This rocket was deleted.").foregroundColor(.secondary)
            }
        }
        .navigationTitle(rocket?.name ?? "Rocket")
        .onAppear { nameText = rocket?.name ?? "" }
        .onDisappear {
            if let r = rocket, nameText != r.name { store.renameRocket(rocketId, to: nameText) }
        }
        .sheet(isPresented: $showSettings) {
            RocketSettingsHost(rocketId: rocketId)
                .environmentObject(fleet)
        }
    }

    // MARK: Pyro channels

    /// What each one does in flight, to read back before a flight; they are
    /// changed under Rocket Settings (#2157).
    private var pyroSection: some View {
        Section("Pyro Channels") {
            if let settings = store.settings(of: rocketId), settings.owned.contains(.pyro) {
                let channels = ActiveRocketSyncer.pyroChannels(settings)
                ForEach(1...channels.count, id: \.self) { ch in
                    PyroChannelRow(channel: ch, config: channels[ch - 1]).accessibilityElement(children: .combine)
                }
            } else {
                Text(BoardText.pyroNotSet).foregroundColor(.secondary)
            }
        }
    }

    // MARK: Recovery

    private func recoverySection(_ rocket: Rocket) -> some View {
        Section(header: Text("Recovery"),
                footer: Text(RecoveryFields.footer)) {
            RecoveryFields(rocket: rocket, main: store.settings(of: rocketId)?.pyroMain) { mutate in
                store.updateRocket(rocketId, mutate)
            }
        }
    }

    // MARK: Boards

    /// Which ones fly in it now. They are not picked here: the rows open
    /// nothing.
    private var boardsSection: some View {
        let boards = store.boards(in: rocketId)
        return Section(header: Text("Boards"),
                       footer: Text("A board's rocket is picked on its page in My Devices, or from the dashboard while "
                                    + "it is connected.")) {
            if boards.isEmpty {
                Text("No boards fly in this rocket yet.")
                    .font(.caption)
                    .foregroundColor(.secondary)
            }
            ForEach(boards, id: \.self) { boardRow($0) }
        }
    }

    private func boardRow(_ unit: String) -> some View {
        let known = fleet.knownDevices
        return HStack(spacing: 12) {
            DeviceTypeIcon(kind: .board)
                .frame(minWidth: 32)
                .accessibilityHidden(true)
            VStack(alignment: .leading, spacing: 2) {
                SideBySide {
                    Text(known.boardName(unit))
                } trailing: {
                    if fleet.connectedDevice(unitID: unit) != nil {
                        HStack(spacing: 6) {
                            Circle().fill(Color.green).frame(width: 8, height: 8)
                            Text("Connected")
                                .font(.caption)
                                .foregroundColor(.secondary)
                        }
                    }
                }
                Text(BoardText.boardLabel(family: known.device(for: unit)?.boardFamily))
                    .font(.caption)
                    .foregroundColor(.secondary)
                if let waiting = known.waitingToSend(unit, rockets: store) {
                    Text(waiting)
                        .font(.caption)
                        .foregroundColor(.orange)
                    if let device = fleet.connectedDevice(unitID: unit) { NotSyncedLine(device: device) }
                }
            }
        }
        .accessibilityElement(children: .combine)
    }
}

/// Why a connected board does not get what it waits for: another one is synced.
/// A view of its own, so that the sync's changes stay out of the page, where a
/// field can have the focus.
private struct NotSyncedLine: View {
    let device: BLEDevice
    @EnvironmentObject private var syncer: ActiveRocketSyncer

    var body: some View {
        if case .otherBoard(let synced) = syncer.state(of: device) {
            Text(BoardText.notSynced(board: synced))
                .font(.caption)
                .foregroundColor(.orange)
        }
    }
}

/// `BoardText.changesUnsaved`, at the top of the page.
struct ChangesUnsavedSection: View {
    @EnvironmentObject var store: RocketProfileStore

    var body: some View {
        if store.changesUnsaved {
            Section { Text(BoardText.changesUnsaved).font(.caption).foregroundColor(.red) }
        }
    }
}

/// A rocket's settings, opened from its page: the settings screen on a stand-in
/// device that is never connected, so it edits the rocket whatever is.
struct RocketSettingsHost: View {
    let rocketId: UUID
    /// A rocket-type name, so the screen lays out a flight computer's settings.
    @StateObject private var standIn = BLEDevice(peripheral: nil, name: "TR-R-Offline")

    var body: some View {
        SettingsView(device: standIn, rocketId: rocketId)
    }
}

/// A rocket's recovery inputs, in deploy order: the rocket page's Recovery
/// section and Drift Prediction's Rocket card (docs/plans/rockets-and-devices.md).
/// Rows only; the caller supplies the Section or card around them. The
/// drogue always opens at apogee. A rocket with no drogue (the Drogue switch
/// off) comes down at one rate: the drogue's rate and the main deploy
/// altitude are hidden, kept as they were, and the main's rate is the
/// Descent Rate (user, 2026-12-27).
struct RecoveryFields: View {
    let rocket: Rocket
    /// The pyro channel its main deploy height is that of, if one fires on altitude.
    var main: PyroMain?
    /// Applies an edit to the rocket (the store, or a scratch copy).
    let update: ((inout Rocket) -> Void) -> Void

    static let footer = "For landing predictions and voice callouts. Never sent to the rocket."
    static let drogueLabel = "Drogue"

    /// What the main's rate is called: with no drogue it is the one rate the
    /// rocket comes down at.
    static func mainRateLabel(hasDrogue: Bool) -> String {
        hasDrogue ? "Main Rate" : "Descent Rate"
    }

    var body: some View {
        RecoveryNumberField(label: "Apogee", unit: "ft", value: rocket.apogeeAglFt, min: 1) { v in
            update { $0.apogeeAglFt = v }
        }
        Toggle(Self.drogueLabel, isOn: Binding(
            get: { rocket.hasDrogue },
            set: { on in update { $0.hasDrogue = on } }))
        if rocket.hasDrogue {
            RecoveryNumberField(label: "Drogue Rate", unit: "fps", value: rocket.drogueRateFps, min: 0.1) { v in
                update { $0.drogueRateFps = v }
            }
            if let main {
                PyroMainRow(main: main)
            } else {
                RecoveryNumberField(label: "Main Deploy", unit: "ft", value: rocket.mainDeployAltAglFt, min: 1) { v in
                    update { $0.mainDeployAltAglFt = v }
                }
            }
        }
        RecoveryNumberField(label: Self.mainRateLabel(hasDrogue: rocket.hasDrogue), unit: "fps",
                            value: rocket.mainRateFps, min: 0.1) { v in
            update { $0.mainRateFps = v }
        }
    }
}

/// The main deploy height where a pyro channel has the say: to read, not to type.
struct PyroMainRow: View {
    let main: PyroMain

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack {
                Text("Main Deploy")
                Spacer()
                Text(main.altitudeFt, format: .number)
                Text("ft").foregroundColor(.secondary).font(.caption)
            }
            Text(main.source).font(.caption).foregroundColor(.secondary)
        }
        .accessibilityElement(children: .combine)
    }
}

/// One recovery number. The field keeps its own text while it has focus and
/// saves when focus leaves, like the app's other settings fields (#144), so
/// clearing it to type a new number saves nothing on the way. It used to save
/// on every keystroke: deleting "700" saved 70, then 7, and the emptied field
/// showed the saved 7 again before the new number could be typed. An empty
/// or too-small entry keeps the value saved before. The Airframe page's
/// numbers are the same but for the empty one (`emptyIsZero`).
struct RecoveryNumberField: View {
    let label: String
    let unit: String
    let value: Double
    let min: Double
    /// 0 is a number that is not entered yet: it shows an empty field, and
    /// emptying the field saves 0.
    var emptyIsZero = false
    let set: (Double) -> Void

    @State private var text = ""
    /// What the field last showed of the saved value: text still equal to it
    /// was not edited, so leaving the field saves nothing.
    @State private var shown = ""
    @FocusState private var focused: Bool

    var body: some View {
        HStack {
            Text(label)
            Spacer()
            TextField(label, text: $text, prompt: emptyIsZero ? Text("") : nil)
                .keyboardType(.decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(maxWidth: 110)
                .focused($focused)
            Text(unit).foregroundColor(.secondary).font(.caption)
        }
        .toolbar {
            // Only the field being edited adds the button, so the keyboard
            // gets one Done, not one per row (the decimal pad has no return).
            if focused {
                ToolbarItemGroup(placement: .keyboard) {
                    Spacer()
                    Button("Done") { focused = false }
                }
            }
        }
        .onAppear { show(value) }
        .onChange(of: value) { saved in
            if !focused { show(saved) }
        }
        .onChange(of: focused) { isFocused in
            if !isFocused { commit() }
        }
        // Leaving the page with the keyboard up still saves what was typed.
        .onDisappear { commit() }
    }

    private func show(_ v: Double) {
        shown = Self.format(v, emptyIsZero: emptyIsZero)
        text = shown
    }

    private func commit() {
        guard text != shown else { return }
        if let v = Self.valueToSave(text, min: min, emptyIsZero: emptyIsZero) {
            set(v)
            show(v)
        } else {
            show(value)
        }
    }

    static func format(_ v: Double, emptyIsZero: Bool = false) -> String {
        emptyIsZero && v == 0 ? "" : v.formatted(.number)
    }

    /// The number an entry saves, or nil to keep the saved value: an empty
    /// entry (0 with `emptyIsZero`), one that isn't a number, or one below `min`.
    static func valueToSave(_ entry: String, min: Double, emptyIsZero: Bool = false) -> Double? {
        let trimmed = entry.trimmingCharacters(in: .whitespaces)
        if emptyIsZero, trimmed.isEmpty { return 0 }
        guard !trimmed.isEmpty,
              let v = try? Double(trimmed, format: .number),
              v.isFinite, v >= min else { return nil }
        return v
    }
}

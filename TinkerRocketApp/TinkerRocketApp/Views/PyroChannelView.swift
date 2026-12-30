import SwiftUI
import UIKit

/// The page of one pyro channel, from its tile on the dashboard and from
/// Settings, with Cancel and Save: a pyro channel changes only on Save (owner,
/// 2026-12-28; docs/design-language.md, "Commit discipline"). The syncer sends
/// the board what it is then owed. Android: `PyroChannelScreen`.
struct PyroChannelView: View {
    /// The fleet's live instance: a reconnect swaps in a rebuilt one, and what
    /// is typed stays.
    @ObservedObject var device: BLEDevice
    /// See SettingsView.rocketId and RocketSettingsScope.unitID.
    let openedRocketId: UUID?
    let unitID: String
    let channel: Int
    var onSaved: () -> Void = {}
    @EnvironmentObject private var store: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    @EnvironmentObject private var fleet: BLEFleet
    @Environment(\.dismiss) private var dismiss
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// What is typed, and the rocket it is for. nil until the board has
    /// reported its channels: before that they may still change.
    @State private var typed: (rocketId: UUID, draft: PyroChannelDraft)?
    @State private var asking = false
    @State private var test: PyroTestRun?

    private var scope: RocketSettingsScope {
        RocketSettingsScope(device: device, openedRocketId: openedRocketId, unitID: unitID,
                            store: store, syncer: syncer, fleet: fleet)
    }
    private var draft: PyroChannelDraft? { typed.flatMap { $0.rocketId == scope.rocketId ? $0.draft : nil } }
    private var hasChanges: Bool { draft?.hasChanges == true }
    private var channels: [PyroChannelConfig]? {
        store.settings(of: scope.rocketId).map(ActiveRocketSyncer.pyroChannels)
    }

    var body: some View {
        NavigationStack {
            Form {
                ChangesUnsavedSection()
                if let draft {
                    // Each behind its own AnyView: see RocketSettingsPage.
                    AnyView(PyroChannelFields(draft: Binding(get: { self.draft ?? draft }, set: { typed?.draft = $0 }),
                                              apogeeFt: scope.rocket?.apogeeAglFt))
                    AnyView(state)
                    if !scope.offline {
                        PyroChannelTestControls(device: device, rocket: rocket, channel: channel, test: $test)
                    }
                } else {
                    Text(syncer.waitingText(for: device)).foregroundColor(.secondary)
                }
            }
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .principal) {
                    PyroPageTitle(title: PyroChannelText.title(channel), rocket: scope.rocket?.name)
                }
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { leave() } }
                ToolbarItem(placement: .confirmationAction) {
                    Button(PyroChannelText.save) { save() }.disabled(draft?.canSave != true)
                }
                ToolbarItemGroup(placement: .keyboard) {
                    Spacer()
                    Button("Done") {
                        UIApplication.shared.sendAction(#selector(UIResponder.resignFirstResponder),
                                                        to: nil, from: nil, for: nil)
                    }
                }
            }
        }
        .asksBeforeASwipe(hasChanges) { asking = true }
        .alert(draft?.canSave == true ? PyroChannelText.leaveTitle(channel) : PyroChannelText.discardTitle(channel),
               isPresented: $asking) {
            if draft?.canSave == true { Button(PyroChannelText.save) { save() } }
            Button(PyroChannelText.discard, role: .destructive) { dismiss() }
            Button(PyroChannelText.keepEditing, role: .cancel) {}
        } message: {
            Text(PyroChannelText.leaveMessage(channel, held: held))
        }
        .pyroTest($test)
        .onAppear { load() }
        .onChange(of: scope.pyroReady) { _ in load() }
        .onChange(of: scope.rocketId) { _ in load() }
        .onChange(of: store.settings(of: scope.rocketId)) { _ in load() }
        .onChange(of: unitSystem) { typed?.draft.show(in: $0) }
    }

    /// The rocket's channel into the fields, and again when it changes. Not
    /// over what was typed.
    private func load() {
        guard let rocketId = scope.rocketId, scope.pyroReady, !hasChanges,
              let settings = store.settings(of: rocketId) else { return }
        typed = (rocketId, PyroChannelDraft(ActiveRocketSyncer.pyroChannels(settings)[channel - 1],
                                            isSet: settings.owned.contains(.pyro), units: unitSystem))
    }

    private func leave() {
        if hasChanges { asking = true } else { dismiss() }
    }

    private func save() {
        guard let rocketId = scope.rocketId, let draft, draft.canSave, let edited = draft.channel, var channels else { return }
        channels[channel - 1] = edited
        // Saving states all four channels, so they become the rocket's own.
        store.edit(rocketId, own: [.pyro]) { $0.setPyroChannels(channels) }
        Haptics.play(.pyroSave)
        onSaved()
        dismiss()
    }

    // MARK: - What the board has

    /// A test fires what the board holds, whatever is typed here.
    private var rocket: PyroRocket { fleet.pyroRocket(on: device, store: store, syncer: syncer) }

    private var held: PyroHeld? {
        scope.offline || !device.isConnected ? nil
            : device.rocketConfig.map { PyroHeld($0, channel: channel, poweredOn: device.telemetry.pwr_pin_on, units: unitSystem) }
    }

    /// Another enabled channel with a trigger the rocket refuses. This one can
    /// be saved all the same: with two such channels each would wait for the
    /// other.
    private var otherRefused: Int? {
        channels.flatMap { all in
            (1...4).first { $0 != channel && PyroTriggerRule.anyRefused([all[$0 - 1]]) }
        }
    }

    @ViewBuilder
    private var state: some View {
        Section {
            if let held { Text(held.line) }
            if !scope.offline, !device.isConnected {
                Text(PyroChannelText.notConnected(fleet.knownDevices.boardName(unitID)))
            }
            if let other = otherRefused {
                Text(PyroChannelText.otherRefused(other)).foregroundColor(.red)
            }
        }
        .font(.subheadline).foregroundColor(.secondary)
    }
}

extension PyroHeld {
    init(_ report: RocketConfig, channel: Int, poweredOn: Bool, units: UnitSystem) {
        let (enabled, mode, value) = report.pyroTrigger(channel)
        self.init(source: report.pyroSource, stored: report.pyroStoredOnFlightComputer, poweredOn: poweredOn,
                  enabled: enabled, trigger: PyroTriggerRule.triggerDescription(mode: mode, value: value, unitSystem: units))
    }
}

extension RocketConfig {
    /// A pyro channel (1 to 4) as the board reports it.
    func pyroTrigger(_ channel: Int) -> (enabled: Bool, mode: UInt8, value: Float) {
        switch channel {
        case 1: return (pyro1Enabled, pyro1TriggerMode, pyro1TriggerValue)
        case 2: return (pyro2Enabled, pyro2TriggerMode, pyro2TriggerValue)
        case 3: return (pyro3Enabled, pyro3TriggerMode, pyro3TriggerValue)
        case 4: return (pyro4Enabled, pyro4TriggerMode, pyro4TriggerValue)
        default: return (false, 0, 0)
        }
    }
}

/// Its title, and under it the rocket.
private struct PyroPageTitle: View {
    let title: String
    let rocket: String?

    var body: some View {
        VStack(spacing: 0) {
            Text(title).font(.headline)
            if let rocket { Text(rocket).font(.caption).foregroundColor(.secondary) }
        }
        .accessibilityElement(children: .combine)
        .accessibilityAddTraits(.isHeader)
    }
}

// MARK: - The fields

/// It reads no telemetry: live rows beside a text field that is typed in hung
/// the keyboard (#361).
private struct PyroChannelFields: View {
    @Binding var draft: PyroChannelDraft
    /// How high the rocket is expected to fly.
    let apogeeFt: Double?

    var body: some View {
        Section {
            Toggle("Enabled", isOn: $draft.enabled)
            if draft.enabled {
                Picker("Trigger", selection: Binding(get: { draft.mode }, set: { draft.pick($0) })) {
                    ForEach(PyroTriggerRule.modeNames.indices, id: \.self) {
                        Text(PyroTriggerRule.modeNames[$0]).tag(UInt8($0))
                    }
                }
                .pickerStyle(.menu)
                row(PyroTriggerRule.valueLabel(mode: draft.mode, untilOn: draft.untilOn), $draft.value,
                    draft.valueRange, unit: valueUnit,
                    help: PyroTriggerRule.triggerHelp(mode: draft.mode, untilOn: draft.untilOn),
                    warning: AboveApogee.editorLine(draft.channel, apogeeFt: apogeeFt, units: draft.units))
            }
        }
        if draft.enabled && draft.isAscent {
            // Staging / air start: the channel's limits (owner, 2026-12-06).
            // The one that is latched over the whole flight comes first.
            Section {
                row("Max tilt since launch", $draft.tiltEver, draft.tiltEverRange, unit: "\u{00B0}", whole: true)
                row("Max tilt when it fires", $draft.tilt, draft.tiltRange, unit: "\u{00B0}", whole: true)
                row("Min height AGL", $draft.minHeight, draft.minHeightRange,
                    unit: UnitFormatter.altitudeUnit(draft.units))
                row("Min climb rate", $draft.minClimb, draft.minClimbRange, unit: UnitFormatter.speedUnit(draft.units))
                Toggle("Delay until predicted tilt", isOn: Binding(get: { draft.untilOn }, set: { draft.setUntil($0) }))
                if draft.untilOn {
                    row("Predicted tilt", $draft.untilTilt, draft.untilTiltRange, unit: "\u{00B0}", whole: true,
                        help: PyroTriggerRule.untilTiltHelpText)
                    row("Max delay", $draft.untilMax, draft.untilMaxRange, unit: valueUnit,
                        help: PyroTriggerRule.untilMaxDelayHelpText)
                }
                Text(PyroTriggerRule.ascentHelpText).font(.caption).foregroundColor(.secondary)
            }
        }
    }

    private var valueUnit: String {
        switch draft.mode {
        case PyroTriggerRule.modeAltitudeOnDescent: return "\(UnitFormatter.altitudeUnit(draft.units)) on descent"
        case PyroTriggerRule.modeTimeAfterLaunch: return "s after launch"
        case PyroTriggerRule.modeTimeAfterBurnout: return "s after burnout"
        default: return "s after apogee"
        }
    }

    /// A number, and under it what the rocket accepts, red while it holds Save
    /// off. The line is always there, so that no row comes or goes while its
    /// field is typed in.
    @ViewBuilder
    private func row(_ label: String, _ text: Binding<String>, _ range: PyroChannelDraft.RangeLine, unit: String,
                     whole: Bool = false, help: String? = nil, warning: String? = nil) -> some View {
        HStack {
            Text(label)
            Spacer()
            TextField("Value", text: text)
                .keyboardType(whole ? .numberPad : .decimalPad)
                .multilineTextAlignment(.trailing)
                .frame(width: 80)
                .accessibilityLabel(label)
            Text(unit).foregroundColor(.secondary)
        }
        VStack(alignment: .leading, spacing: 4) {
            if let help { Text(help).foregroundColor(.secondary) }
            Text(range.text).foregroundColor(range.accepted ? .secondary : .red)
            if let warning { Text(warning).foregroundColor(TRColor.rowCaution) }
        }
        .font(.caption)
    }
}

// MARK: - The rows in Settings

/// The rocket's four channels, each row opening its page.
struct PyroChannelRows: View {
    let channels: [PyroChannelConfig]
    let delivery: PyroDelivery?
    let open: (Int) -> Void

    var body: some View {
        Section {
            ForEach(1...channels.count, id: \.self) { ch in
                let c = channels[ch - 1]
                Button { open(ch) } label: {
                    HStack {
                        PyroChannelRow(channel: ch, config: c)
                        Image(systemName: "chevron.right")
                            .font(.footnote.weight(.semibold)).foregroundColor(Color(.tertiaryLabel))
                            .accessibilityHidden(true)
                    }
                }
                .accessibilityElement(children: .combine)
            }
        } footer: {
            if let delivery { PyroDeliveryLine(delivery: delivery) }
        }
    }
}

/// One channel and its trigger, as on its tile; red where the rocket would
/// refuse it.
struct PyroChannelRow: View {
    let channel: Int
    let config: PyroChannelConfig
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        SideBySide { Text(PyroChannelText.title(channel)).foregroundColor(.primary) } trailing: {
            Text(PyroTestText.trigger(config, unitSystem))
                .foregroundColor(PyroTriggerRule.anyRefused([config]) ? .red : .secondary)
        }
    }
}

struct PyroDeliveryLine: View {
    let delivery: PyroDelivery

    var body: some View {
        switch delivery {
        case .onBoard: Label(delivery.text, systemImage: "checkmark").foregroundColor(.green)
        case .sending, .waiting: Text(delivery.text).foregroundColor(.secondary)
        case .refused: Text(delivery.text).foregroundColor(.red)
        }
    }
}

// MARK: - Through a base station

/// Why the triggers are not known, under the tiles: orange where the board would
/// fire by other ones than its rocket's.
struct PyroRocketNote: View {
    let rocket: PyroRocket

    var body: some View {
        if let note = rocket.note {
            Text(note)
                .font(rocket.noteWarns ? .subheadline.weight(.semibold) : .caption2)
                .foregroundColor(rocket.noteWarns ? TRColor.rowCaution : .secondary)
                .fixedSize(horizontal: false, vertical: true)
        }
    }
}

/// The page of a channel whose rocket is on the radio, where nothing can be
/// changed: what the board holds as far as the app knows, and the test (owner,
/// 2026-12-28).
struct PyroChannelInfoView: View {
    @ObservedObject var device: BLEDevice
    let rocket: PyroRocket
    let channel: Int
    @Environment(\.dismiss) private var dismiss
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    @State private var test: PyroTestRun?

    var body: some View {
        NavigationStack {
            Form {
                Section {
                    if let channel = rocket.channels?[channel - 1] {
                        ForEach(PyroTestText.rows(channel, unitSystem), id: \.label) { row in
                            SideBySide { Text(row.label) } trailing: { Text(row.value).foregroundColor(.secondary) }
                                .accessibilityElement(children: .combine)
                        }
                    } else {
                        Text(PyroTestText.unknown)
                    }
                } footer: {
                    Text(rocket.note ?? PyroTestText.toChange)
                        .fontWeight(rocket.noteWarns ? .semibold : nil)
                        .foregroundColor(rocket.noteWarns ? TRColor.rowCaution : .secondary)
                }
                PyroChannelTestControls(device: device, rocket: rocket, channel: channel, test: $test)
            }
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .principal) {
                    PyroPageTitle(title: PyroChannelText.title(channel), rocket: rocket.name)
                }
                ToolbarItem(placement: .confirmationAction) { Button("Done") { dismiss() } }
            }
        }
        .pyroTest($test)
    }
}

// MARK: - The test

/// A test fire, held on the link it was started on. The screen follows the
/// fleet's live instance, but a test must not: if its link drops before T-0,
/// PyroTestView aborts (#292), and following would send the fire over the
/// rebuilt link instead, after a continuity check made on the old one. Closing
/// the test and opening it again starts one on the live link.
struct PyroTestRun: Identifiable {
    let device: BLEDevice
    let target: PyroTestTarget
    var id: Int { target.channel }
}

private extension View {
    func pyroTest(_ run: Binding<PyroTestRun?>) -> some View {
        fullScreenCover(item: run) { PyroTestView(device: $0.device, target: $0.target) }
    }
}

/// Which channel to test, from the button under the tiles.
struct PyroTestPicker: View {
    @ObservedObject var device: BLEDevice
    let rocket: PyroRocket
    @Environment(\.dismiss) private var dismiss
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    @State private var test: PyroTestRun?

    var body: some View {
        let block = device.pyroTestBlock(of: rocket.boardID)
        NavigationStack {
            List {
                Section {
                    ForEach(1...4, id: \.self) { channel in
                        Button {
                            test = PyroTestRun(device: device, target: rocket.target(channel, unitSystem))
                        } label: { row(channel, canTest: block == nil) }
                        .disabled(block != nil)
                    }
                } footer: {
                    PyroTestNote(block: block, relayed: device.isBaseStation,
                         unknownBoard: device.fleet?.followsUnknownBoard(device) == true)
                }
            }
            .navigationBarTitleDisplayMode(.inline)
            .toolbar {
                ToolbarItem(placement: .principal) { PyroPageTitle(title: PyroTestText.title, rocket: rocket.name) }
                ToolbarItem(placement: .cancellationAction) { Button("Cancel") { dismiss() } }
            }
        }
        .pyroTest($test)
    }

    private func row(_ channel: Int, canTest: Bool) -> some View {
        let set = rocket.channels?[channel - 1]
        return HStack {
            VStack(alignment: .leading, spacing: 4) {
                SideBySide {
                    Text(PyroChannelText.title(channel)).fontWeight(.semibold).foregroundColor(.primary)
                } trailing: {
                    if device.reaches(rocket.boardID),
                       let reading = device.pyroReading(channel: channel, enabled: set?.enabled ?? false) {
                        PyroContinuityBadge(reading: reading)
                    }
                }
                Text(PyroTestText.trigger(set, unitSystem)).font(.subheadline).foregroundColor(.secondary)
            }
            Text("Test").fontWeight(.semibold).foregroundColor(canTest ? .orange : .secondary).padding(.leading, 12)
        }
        .accessibilityElement(children: .combine)
    }
}

/// Under a button that opens a test: why it is gray, or how far to stand.
struct PyroTestNote: View {
    let block: PyroTestBlock?
    let relayed: Bool
    /// Through a base station: a board that My Devices does not have.
    var unknownBoard = false

    var body: some View {
        if unknownBoard { Text(PyroTestText.unknownBoard).foregroundColor(TRColor.rowCaution) }
        if let block {
            Text(block.text).foregroundColor(TRColor.rowCaution)
        } else if relayed {
            Text(PyroTestText.standBack)
        }
    }
}

/// Continuity and the test fire of one channel. A child view: what it reads is
/// live, and live rows beside a text field that is typed in hung the keyboard
/// (#361: a negative TUIKeyplane width on the first focus of the Delay).
///
/// The reading is the tile's (`PyroReading`).
private struct PyroChannelTestControls: View {
    @ObservedObject var device: BLEDevice
    let rocket: PyroRocket
    let channel: Int
    @Binding var test: PyroTestRun?
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    var body: some View {
        let block = device.pyroTestBlock(of: rocket.boardID)
        Section {
            if device.reaches(rocket.boardID),
               let reading = device.pyroReading(channel: channel,
                                                enabled: rocket.channels?[channel - 1].enabled ?? false) {
                HStack {
                    Text("Continuity")
                    Spacer()
                    PyroContinuityBadge(reading: reading, font: .subheadline.weight(.semibold))
                }
                .accessibilityElement(children: .combine)
            }
            Button(PyroChannelText.test) {
                test = PyroTestRun(device: device, target: rocket.target(channel, unitSystem))
            }
            .foregroundColor(block == nil ? .orange : .secondary)
            .disabled(block != nil)
        } footer: {
            PyroTestNote(block: block, relayed: device.isBaseStation,
                         unknownBoard: device.fleet?.followsUnknownBoard(device) == true)
        }
    }
}

// MARK: - A swipe that asks

extension View {
    /// The sheet this is in stays up on a swipe while `asks`, and `ask` runs.
    /// SwiftUI can hold a sheet up, but does not say that the user tried to
    /// swipe it away.
    func asksBeforeASwipe(_ asks: Bool, ask: @escaping () -> Void) -> some View {
        interactiveDismissDisabled(asks).background(SheetSwipe(asks: asks, ask: ask))
    }
}

private struct SheetSwipe: UIViewControllerRepresentable {
    let asks: Bool
    let ask: () -> Void

    func makeUIViewController(context: Context) -> Probe { Probe() }

    func updateUIViewController(_ probe: Probe, context: Context) {
        probe.listener.asks = asks
        probe.listener.ask = ask
        probe.listen()
    }

    /// It is there to find the sheet it is in.
    final class Probe: UIViewController {
        let listener = SheetSwipeListener()

        nonisolated deinit {}

        override func viewDidAppear(_ animated: Bool) {
            super.viewDidAppear(animated)
            listen()
        }

        func listen() {
            var top: UIViewController = self
            while let parent = top.parent { top = parent }
            guard top.presentingViewController != nil, let sheet = top.presentationController,
                  sheet.delegate !== listener else { return }
            listener.first = sheet.delegate
            sheet.delegate = listener
        }
    }
}

/// Stands in front of SwiftUI's own delegate of a sheet, which goes on getting
/// every call.
final class SheetSwipeListener: NSObject, UIAdaptivePresentationControllerDelegate {
    weak var first: UIAdaptivePresentationControllerDelegate?
    var asks = false
    var ask: () -> Void = {}

    nonisolated deinit {}

    override func responds(to selector: Selector!) -> Bool {
        super.responds(to: selector) || first?.responds(to: selector) == true
    }

    override func forwardingTarget(for selector: Selector!) -> Any? { first }

    func presentationControllerDidAttemptToDismiss(_ controller: UIPresentationController) {
        first?.presentationControllerDidAttemptToDismiss?(controller)
        if asks { ask() }
    }
}

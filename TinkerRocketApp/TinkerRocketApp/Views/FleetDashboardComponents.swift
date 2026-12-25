//
//  FleetDashboardComponents.swift
//  TinkerRocketApp
//
//  #390: the rocket-centric dashboard chrome — pair switcher (two
//  base-station/rocket pairs, one phone), always-visible units bar
//  (roster chips with link badges, freshness, focus and display
//  toggles), the base-station strip, and the read-only section a
//  non-focused relayed rocket renders as.
//

import SwiftUI
import CoreBluetooth

// MARK: - Pair switcher (≥2 base stations)

/// Segmented chips picking which base station's "pair" (the BS + the
/// rockets it carries) the dashboard foregrounds. Only rendered with two
/// or more BSes connected; switching is a pure view change — both pairs'
/// links keep streaming in the background.
struct PairSwitcherView: View {
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        HStack(spacing: 8) {
            ForEach(fleet.baseStations, id: \.peripheral?.identifier) { bs in
                let isForeground = bs === fleet.foregroundBaseStation
                Button {
                    fleet.foregroundBSID = bs.peripheral?.identifier
                } label: {
                    HStack(spacing: 6) {
                        Image(systemName: "antenna.radiowaves.left.and.right")
                            .font(.caption)
                        Text(bs.displayName)
                            .font(.caption)
                            .fontWeight(.semibold)
                            .lineLimit(1)
                    }
                    .padding(.horizontal, 14)
                    .padding(.vertical, 8)
                    .frame(maxWidth: .infinity)
                    .background(isForeground ? Color.accentColor : Color(.systemGray5))
                    .foregroundColor(isForeground ? .white : .primary)
                    .cornerRadius(10)
                }
            }
        }
    }
}

// MARK: - Units bar (roster chips)

/// Always-visible roster of the foreground pair's rockets (+ any directly
/// connected ones). A chip is filled while its rocket is displayed on the
/// dashboard; tapping toggles display (a pure view filter). The context
/// menu carries the radio-affecting action (base-station focus) and link
/// management (disconnect a direct link).
struct UnitsBarView: View {
    @ObservedObject var fleet: BLEFleet
    let subjects: [RocketSubject]

    var body: some View {
        ScrollView(.horizontal, showsIndicators: false) {
            HStack(spacing: 8) {
                ForEach(subjects) { subject in
                    RocketChip(fleet: fleet, subject: subject)
                }

                // Add device — explicit scan opens the picker sheet (#394).
                // #1413: greyed out when Bluetooth cannot scan; the dashboard's
                // status line is where the reason and the fix are shown.
                Button {
                    fleet.startScanning(userInitiated: true)
                } label: {
                    HStack(spacing: 4) {
                        Image(systemName: "plus").font(.caption)
                        Text("Add").font(.caption)
                    }
                    .padding(.horizontal, 12)
                    .padding(.vertical, 8)
                    .background(Color(.systemGray5))
                    .foregroundColor(fleet.bluetoothAvailability.canScan ? .blue : .secondary)
                    .cornerRadius(20)
                }
                .disabled(!fleet.bluetoothAvailability.canScan)
            }
            .padding(.horizontal, 4)
        }
        .padding(.vertical, 2)
    }
}

// MARK: - Voice marker

private struct VoiceCalloutsOnKey: EnvironmentKey {
    static let defaultValue = false
}

extension EnvironmentValues {
    /// Voice callouts are switched on. The dashboard sets it so the chip and
    /// the section header of the rocket the callouts follow
    /// (`BLEFleet.voiceRocketKey`) can carry a speaker.
    var voiceCalloutsOn: Bool {
        get { self[VoiceCalloutsOnKey.self] }
        set { self[VoiceCalloutsOnKey.self] = newValue }
    }
}

extension BLEFleet {
    /// The callouts are on and follow `subject`: the speaker marker's test.
    func speaksFor(_ subject: RocketSubject, voiceOn: Bool) -> Bool {
        guard voiceOn, let key = subject.key else { return false }
        return voiceRocketKey == key
    }
}

private struct RocketChip: View {
    @ObservedObject var fleet: BLEFleet
    let subject: RocketSubject
    @Environment(\.voiceCalloutsOn) private var voiceOn

    private var isHidden: Bool {
        guard let key = subject.key else { return false }
        return fleet.hiddenRocketKeys.contains(key)
    }

    private var isFocused: Bool {
        guard let bs = fleet.foregroundBaseStation,
              let focus = bs.focusRocketID else { return false }
        return subject.relays.contains { $0.baseStation === bs }
            && subject.key?.rocketID == focus
    }

    private var freshnessColor: Color {
        switch subject.freshness() {
        case .live, .paced: return .green
        case .stale:        return .orange
        case .lost:         return .gray
        }
    }

    var body: some View {
        Button {
            guard let key = subject.key else { return }
            if isHidden {
                fleet.hiddenRocketKeys.remove(key)
            } else {
                fleet.hiddenRocketKeys.insert(key)
            }
        } label: {
            HStack(spacing: 6) {
                Circle()
                    .fill(freshnessColor)
                    .frame(width: 7, height: 7)
                Text(subject.name)
                    .font(.caption)
                    .fontWeight(.medium)
                    .lineLimit(1)
                if isFocused {
                    Image(systemName: "scope").font(.system(size: 9))
                }
                if fleet.speaksFor(subject, voiceOn: voiceOn) {
                    Image(systemName: "speaker.wave.2.fill").font(.system(size: 9))
                        .accessibilityLabel("Voice callouts")
                }
                if subject.direct != nil {
                    Image(systemName: "iphone").font(.system(size: 9))
                }
                if !subject.relays.isEmpty {
                    Image(systemName: "antenna.radiowaves.left.and.right")
                        .font(.system(size: 9))
                }
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 8)
            .background(isHidden ? Color(.systemGray5) : Color.blue)
            .foregroundColor(isHidden ? .secondary : .white)
            .cornerRadius(20)
        }
        .contextMenu {
            if let key = subject.key,
               let bs = fleet.foregroundBaseStation,
               subject.relays.contains(where: { $0.baseStation === bs }),
               bs.focusRocketID != key.rocketID {
                Button {
                    fleet.setFocus(baseStation: bs, rocketID: key.rocketID)
                } label: {
                    Label("Focus base station here", systemImage: "scope")
                }
            }
            Button {
                guard let key = subject.key else { return }
                if isHidden { fleet.hiddenRocketKeys.remove(key) }
                else { fleet.hiddenRocketKeys.insert(key) }
            } label: {
                Label(isHidden ? "Show on dashboard" : "Hide from dashboard",
                      systemImage: isHidden ? "eye" : "eye.slash")
            }
            if let direct = subject.direct {
                Button(role: .destructive) {
                    fleet.disconnect(direct)
                } label: {
                    Label("Disconnect", systemImage: "xmark.circle")
                }
            }
        }
    }
}

// MARK: - Base-station strip

/// Thin infrastructure strip for the foreground base station: battery,
/// SD logging, and which rocket its radio is following. The BS stopped
/// impersonating a rocket — this is its home on the main dashboard.
struct BaseStationStripView: View {
    @ObservedObject var bs: BLEDevice
    @ObservedObject var knownDevices: KnownDeviceStore

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: "antenna.radiowaves.left.and.right")
                .foregroundColor(.orange)
            VStack(alignment: .leading, spacing: 2) {
                Text(bs.displayName)
                    .font(.subheadline.weight(.semibold))
                // Just the followed rocket — battery lives in the Battery
                // card's "Base Stn" row and logging state on the Status
                // card (phone-tested: the strip is a label, not a control).
                if let focus = bs.focusRocketID {
                    let remote = bs.remoteRockets.first { $0.rocketID == focus }
                    Label(knownDevices.heardName(networkID: bs.networkID, boardID: focus, name: remote?.unitName),
                          systemImage: "scope")
                        .font(.caption2)
                        .foregroundColor(.secondary)
                    // Its section has no header to say it while it is alone.
                    HeardBoardRocketLine(unitID: knownDevices.followedBoard(of: bs)?.unitID)
                }
            }
            Spacer()
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 10)
        .background(Color(.secondarySystemBackground))
        .cornerRadius(10)
    }
}

/// The rocket that a board flies in, as this phone has it: of a board heard
/// through a base station the radio carries only the name. `unitID`: the board
/// itself, or its record in My Devices; no line while there is none for sure.
/// Android twin: FleetDashboardScreen's HeardBoardRocketLine.
private struct HeardBoardRocketLine: View {
    let unitID: String?
    @EnvironmentObject private var store: RocketProfileStore

    var body: some View {
        if let unitID, !unitID.isEmpty {
            Text(BoardText.currentRocket(rocket: store.rocket(store.rocketOfBoard(unitID))?.name))
                .font(.caption2)
                .foregroundColor(.secondary)
        }
    }
}

// MARK: - Rocket section header

/// Header above each displayed rocket's cards: name, transport ("Direct
/// BLE" / "via <BS> · age"), freshness, and a collapse chevron when the
/// dashboard is showing more than one rocket. The rocket that the board flies in
/// stands under the name where no card says it: for a relayed board, and for a
/// direct one while its section is collapsed. A relayed rocket also gets its
/// board and firmware from its last Bluetooth link, a Follow button when the
/// base station is following another rocket, and a red line while its Board ID
/// looks shared by two boards. Once nothing hears the rocket, the transport line
/// says which link saw it last and how long ago.
struct RocketSectionHeader: View {
    let subject: RocketSubject
    let collapsible: Bool
    @Binding var collapsed: Bool
    /// A relayed rocket's record in My Devices: what its board is, and when it
    /// last reported over Bluetooth.  nil for a direct link.
    var record: KnownDevice? = nil
    /// My Devices, for a relayed rocket.
    var knownDevices: KnownDeviceStore? = nil
    /// The hardware ID of a direct link's board, while its card is not shown.
    var collapsedBoard: String? = nil
    /// Point the base station's radio at this rocket. nil hides the button
    /// (direct link, or already the followed rocket).
    var onFollow: (() -> Void)? = nil
    /// The voice callouts follow this rocket (`BLEFleet.speaksFor`).
    var speaks: Bool = false

    /// The warning for a Board ID that looks like two boards — the base
    /// station's "dup", or the relayed name alternating — or nil.
    static func duplicateIDWarning(for subject: RocketSubject, now: Date = Date()) -> String? {
        guard let key = subject.key,
              subject.relays.contains(where: { $0.remote.duplicateIDSuspected(now: now) })
        else { return nil }
        return "Two boards may be using board ID \(key.rocketID), so pyro testing is blocked. "
            + "Disconnect, then give one a different ID in My Devices."
    }

    /// Whether a section that hides its header when it is the only one on
    /// screen must show it anyway: the duplicate-ID warning has nowhere else
    /// to go, and a rocket that flew and went quiet should say "lost".
    static func needsHeaderWhenSolo(_ subject: RocketSubject, flown: Bool,
                                    now: Date = Date()) -> Bool {
        if duplicateIDWarning(for: subject, now: now) != nil { return true }
        if flown, case .lost = subject.freshness(now: now) { return true }
        return false
    }

    /// "Direct BLE", "via Base 1", "via Base 1 · 12 s ago", and once nothing
    /// has heard the rocket for a minute "via Base 1 · lost, last seen over
    /// LoRa 3 minutes ago" (or "over Bluetooth …" when that link saw it
    /// later).  While any link hears it, no "last seen" is shown.  Android
    /// twin: FleetDashboard.sourceLine.
    static func sourceLine(for subject: RocketSubject, bluetoothSeen: Date?, now: Date) -> String {
        if subject.direct?.isConnected == true {
            return "Direct BLE"
        }
        guard let relay = subject.freshestRelay else { return "No link" }
        let via = "via \(relay.baseStation.displayName)"
        switch subject.freshness(now: now) {
        case .live:
            return via
        case .paced(let age, let every):
            return "\(via) · every \(LoraPadPacing.gapText(ms: Int((every * 1000).rounded()))), "
                + "last \(RocketFreshness.ageText(age)) ago"
        case .stale(let age):
            return "\(via) · \(Int(age)) s ago"
        case .lost(let seen):
            if let text = lastSeenText(lora: seen, bluetooth: bluetoothSeen, now: now) {
                return "\(via) · lost, \(text)"
            }
            return "\(via) · lost"
        }
    }

    /// "last seen over LoRa 3 minutes ago" or "last seen over Bluetooth 2
    /// days ago": whichever link heard the rocket last (LoRa on a tie), or
    /// nil when neither ever did.  Android twin: FleetDashboard.lastSeenText.
    static func lastSeenText(lora: Date?, bluetooth: Date?, now: Date) -> String? {
        let link: String
        let seen: Date
        if let bt = bluetooth, lora.map({ bt > $0 }) ?? true {
            (link, seen) = ("Bluetooth", bt)
        } else if let lora {
            (link, seen) = ("LoRa", lora)
        } else {
            return nil
        }
        return "last seen over \(link) \(FirmwareStamp.relative(seen, now: now))"
    }

    private func nameAlternates(now: Date) -> Bool {
        guard let key = subject.key, let knownDevices else { return false }
        return subject.relays.contains {
            knownDevices.nameAlternates(boardID: key.rocketID, heardBy: $0.baseStation, now: now)
        }
    }

    private var freshnessColor: Color {
        switch subject.freshness() {
        case .live, .paced: return .green
        case .stale:        return .orange
        case .lost:         return .gray
        }
    }

    var body: some View {
        // 1 Hz timeline so the age label advances between packets.
        TimelineView(.periodic(from: .now, by: 1)) { context in
            HStack(spacing: 8) {
                Circle().fill(freshnessColor).frame(width: 8, height: 8)
                VStack(alignment: .leading, spacing: 1) {
                    HStack(spacing: 4) {
                        Text(subject.name)
                            .font(.headline)
                        if speaks {
                            Image(systemName: "speaker.wave.2.fill")
                                .font(.caption)
                                .foregroundColor(.secondary)
                                .accessibilityLabel("Voice callouts follow this rocket")
                        }
                    }
                    // Not while the relayed name alternates between two of this
                    // phone's boards, or the line would flip between their
                    // rockets (the rule of the checklist's line).
                    if !nameAlternates(now: context.date) {
                        HeardBoardRocketLine(unitID: record?.unitID ?? collapsedBoard)
                    }
                    Text(Self.sourceLine(for: subject, bluetoothSeen: record?.lastSeen,
                                         now: context.date))
                        .font(.caption2)
                        .foregroundColor(.secondary)
                    if let identityLine = record.flatMap({ FirmwareStamp.identityLine(for: $0) }) {
                        Text(identityLine)
                            .font(.caption2)
                            .foregroundColor(.secondary)
                    }
                    if let warning = Self.duplicateIDWarning(for: subject, now: context.date) {
                        Label(warning, systemImage: "exclamationmark.triangle.fill")
                            .font(.caption2.weight(.semibold))
                            .foregroundColor(.red)
                    }
                }
                Spacer()
                if let onFollow {
                    // The chip's long-press "Focus base station here" does the
                    // same; this is the discoverable one.
                    Button(action: onFollow) {
                        Label("Follow", systemImage: "scope")
                            .font(.caption.weight(.semibold))
                    }
                    .buttonStyle(.bordered)
                    .controlSize(.small)
                    .accessibilityHint("Points the base station's radio at this rocket")
                }
                if collapsible {
                    Image(systemName: collapsed ? "chevron.down" : "chevron.up")
                        .font(.caption)
                        .foregroundColor(.secondary)
                }
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 8)
            .background(Color(.tertiarySystemBackground))
            .cornerRadius(8)
            .contentShape(Rectangle())
            .onTapGesture {
                if collapsible {
                    withAnimation(.easeInOut(duration: 0.2)) { collapsed.toggle() }
                }
            }
        }
    }
}

// MARK: - Non-focused relayed rocket section

/// Telemetry cards for a relayed rocket that is NOT the one mirrored by
/// the base-station link (the focused rocket renders the full interactive
/// dashboard). Driven straight off its RemoteRocket stream; the action row
/// targets THIS rocket through the carrying base station (cmd 50), with
/// desired-state computed from this rocket's telemetry.
struct RelayRocketSectionView: View {
    let subject: RocketSubject
    /// The base station carrying this rocket's stream (command target).
    let via: BLEDevice
    @ObservedObject var remote: RemoteRocket
    let collapsible: Bool
    /// Supplies the latched per-rocket fix that the direction arrow needs —
    /// BLEDevice.lastValidRocketFix only tracks the BS's FOCUSED rocket, and
    /// this view renders the non-focused ones.
    var fleet: BLEFleet? = nil
    /// Phone location, also for the arrow. Optional so previews stay cheap.
    var locationManager: LocationManager? = nil
    /// The base station whose radio focus Follow moves: the foreground one
    /// when it carries this rocket (that is the focus the dashboard renders),
    /// nil to hide Follow.
    var followTarget: BLEDevice? = nil
    /// Not private: a test shows the section collapsed.
    @State var collapsed = false
    @Environment(\.voiceCalloutsOn) private var voiceOn

    private var follow: (() -> Void)? {
        guard let bs = followTarget, let fleet, bs.focusRocketID != remote.rocketID else { return nil }
        let rid = remote.rocketID
        return { fleet.setFocus(baseStation: bs, rocketID: rid) }
    }

    /// Its My Devices record: board and firmware from its last Bluetooth
    /// link, and when that was.
    private var record: KnownDevice? {
        fleet?.knownDevices.rocket(networkID: via.networkID, rocketID: remote.rocketID,
                                   name: remote.unitName)
    }

    /// Latched fix for THIS rocket, keyed by (network, rocket) — rocket ids
    /// are only unique per network (#390).
    private var rocketFix: LastValidRocketFix? {
        fleet?.lastValidRocketFixes[RocketKey(networkID: via.networkID,
                                              rocketID: remote.rocketID)]
    }

    /// Live if the last relayed frame is recent, or the rocket is between the
    /// frames it spaces out on the ground (`RocketFreshness.paced`).
    /// Re-evaluated by the section's 1 Hz timeline — enough for the signal
    /// card's warning styling.
    private func trackingHealthy(_ freshness: RocketFreshness) -> Bool {
        if case .paced = freshness { return true }
        return Date().timeIntervalSince(remote.lastSeen) < 5
    }

    var body: some View {
        VStack(spacing: 12) {
            RocketSectionHeader(subject: subject,
                                collapsible: collapsible,
                                collapsed: $collapsed,
                                record: record,
                                knownDevices: fleet?.knownDevices,
                                onFollow: follow,
                                speaks: fleet?.speaksFor(subject, voiceOn: voiceOn) ?? false)
            // 1 Hz clock.  remote.lastSeen is @Published, so a NEW frame
            // re-renders this section — but the case that matters here is
            // frames STOPPING, and then nothing publishes and the staleness
            // treatment would never engage.  The header runs its own ticker
            // for exactly this reason; the cards need one too.
            TimelineView(.periodic(from: .now, by: 1)) { context in
                let freshness = subject.freshness(now: context.date)
                staleAwareBody(freshness: freshness, now: context.date)
            }
        }
    }

    @ViewBuilder
    private func staleAwareBody(freshness: RocketFreshness, now: Date) -> some View {
        VStack(spacing: 12) {
            if collapsed && collapsible {   // as in DirectRocketSection
                CollapsedRocketSummary(telemetry: remote.telemetry)
                    .opacity(freshness.cardOpacity)
            } else {
                // Every relayed rocket gets the hop line, not just the one the
                // base station follows: the mode is the base station's, the
                // channel and state are this rocket's own frame.
                RocketStateView(state: remote.telemetry.state,
                                hopBadge: hopBadge(
                                    isBaseStation: via.isBaseStation,
                                    hopModeOn: via.rocketConfig?.loraHopDisabled == false,
                                    hopChannel: remote.telemetry.hop_channel,
                                    state: remote.telemetry.state))
                    .opacity(freshness.cardOpacity)
                if let fleet {
                    RegistryCalibrationLine(subject: subject, knownDevices: fleet.knownDevices)
                }

                // Advisory line under the state banner, same shape and rule
                // as the preflight and "LoRa off" lines: it never recolors
                // the banner, and renders nothing while the stream is live.
                StaleTelemetryAdvisoryRow(freshness: freshness, now: now)
                BatteryHighAdvisoryRow(telemetry: remote.telemetry)
                    .opacity(freshness.cardOpacity)
                // The same card stack the focused/direct dashboard renders.
                // This branch used to hand-assemble a shorter list and had
                // silently lost SignalStrengthView (arrow + GNSS bar + LoRa
                // bars), IMUView, StatusFlagsView, FlightEventFlagsView and
                // HealthCardView. isBaseStation: true — relayed frames carry
                // the relaying BS's own battery fields, so the battery card
                // shows the Rocket row AND the "Base Stn" row, same as before.
                RocketTelemetryCards(
                    telemetry: remote.telemetry,
                    isBaseStation: true,
                    bleRSSI: via.connectedRSSI,
                    locationManager: locationManager,
                    rocketFix: rocketFix,
                    trackingHealthy: trackingHealthy(freshness),
                    baseNetworkID: via.unitID.isEmpty ? 0 : Int(via.networkID),
                    staleOpacity: freshness.cardOpacity,
                    staleAgeSec: freshness.staleAgeSec(now: now),
                    // A relayed rocket names no board: the edition decides.
                    showsCamera: via.features.camera,
                    showsRailCurrent: via.features.railCurrent
                )
                // NOT dimmed: the controls still work on a stale rocket, and
                // a faded button reads as disabled.
                relayActions
            }
        }
    }

    /// Camera + rocket logging, targeted at this rocket only. Rocket
    /// logging here is the rocket's own flash recording (LoRa cmd 23) —
    /// the base station's SD log is controlled from the BS screen.
    private var relayActions: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Controls")
                .font(.headline)

            // Boards with a camera port only (AppFeatures.camera).
            if via.features.camera {
                Button {
                    let desired: UInt8 = remote.telemetry.camera_recording ? 0 : 1
                    via.sendRelayCommand(targetRocketID: remote.rocketID,
                                         innerCommand: 1,
                                         innerPayload: Data([desired]))
                } label: {
                    HStack {
                        Image(systemName: remote.telemetry.camera_recording ? "video.fill" : "video")
                        Text(remote.telemetry.camera_recording ? "Stop Camera" : "Start Camera")
                    }
                    .frame(maxWidth: .infinity)
                    .padding()
                    .background(remote.telemetry.camera_recording ? Color.red : Color.blue)
                    .foregroundColor(.white)
                    .cornerRadius(10)
                }
            }

            Button {
                let desired: UInt8 = remote.telemetry.rocketLoggingActive ? 0 : 1
                via.sendRelayCommand(targetRocketID: remote.rocketID,
                                     innerCommand: 23,
                                     innerPayload: Data([desired]))
            } label: {
                HStack {
                    Image(systemName: remote.telemetry.rocketLoggingActive
                          ? "stop.circle.fill" : "record.circle")
                    Text(remote.telemetry.rocketLoggingActive
                         ? "Stop Rocket Logging" : "Start Rocket Logging")
                }
                .frame(maxWidth: .infinity)
                .padding()
                .background(remote.telemetry.rocketLoggingActive ? Color.red : Color.orange)
                .foregroundColor(.white)
                .cornerRadius(10)
            }

        }
        .padding()
        .frame(maxWidth: .infinity, alignment: .leading)
        .background(Color(.systemGray6))
        .cornerRadius(10)
    }
}

// MARK: - A relayed rocket's calibration (#1629)

/// A relayed rocket's calibration can only be what its board said over
/// Bluetooth last time (the LoRa link carries none of it), so the line says
/// so. Nothing when that board was never read or lacks nothing. Android twin:
/// FleetDashboardScreen's RegistryCalibrationLine.
struct RegistryCalibrationLine: View {
    let subject: RocketSubject
    @ObservedObject var knownDevices: KnownDeviceStore

    /// The line's text, or nil when it stays silent.
    static func text(for subject: RocketSubject, in store: KnownDeviceStore) -> String? {
        guard let key = subject.key,
              let line = store.rocket(networkID: key.networkID, rocketID: key.rocketID,
                                      name: subject.freshestRelay?.remote.unitName)?
                .calibration?.notCalibratedLine
        else { return nil }
        return line + " (as of its last Bluetooth link)"
    }

    var body: some View {
        if let line = Self.text(for: subject, in: knownDevices) {
            HStack(spacing: 6) {
                Image(systemName: "exclamationmark.triangle")
                Text(line)
                Spacer(minLength: 0)
            }
            .font(.caption.weight(.semibold))
            .foregroundColor(.orange)
            .padding(.horizontal, 4)
        }
    }
}

// MARK: - Firmware mismatch (three rockets, one base station)

/// One orange line under the base-station strip when the units on screen are
/// not all on the same firmware commit. Only the sha is compared (see
/// FirmwareStamp.gitSha): a dirty tree, a board suffix or a bench build of
/// the same commit is not a mismatch.
struct FirmwareMismatchRow: View {
    let text: String

    /// The units to compare: the base station first (it leads the line),
    /// then each rocket on the dashboard. A direct link reports its own
    /// versions; a relayed rocket's come from the registry (its last Bluetooth
    /// link). A rocket whose two computers share a commit is one entry.
    static func units(baseStation: BLEDevice?, rockets: [RocketSubject],
                      knownDevices: KnownDeviceStore) -> [FirmwareStamp.Unit] {
        var units: [FirmwareStamp.Unit] = []
        if let bs = baseStation {
            units.append(.init(label: bs.displayName, version: bs.firmwareVersion))
        }
        for subject in rockets {
            let oc: String?, fc: String?
            if let d = subject.direct, d.isConnected {
                oc = d.firmwareVersion
                fc = d.fcFirmwareVersion
            } else if let key = subject.key,
                      let rec = knownDevices.rocket(networkID: key.networkID, rocketID: key.rocketID,
                                                    name: subject.freshestRelay?.remote.unitName) {
                oc = rec.ocFirmware
                fc = rec.fcFirmware
            } else {
                continue
            }
            switch (FirmwareStamp.gitSha(of: oc), FirmwareStamp.gitSha(of: fc)) {
            case let (o?, f?) where o != f:
                units.append(.init(label: "\(subject.name) OC", version: oc))
                units.append(.init(label: "\(subject.name) FC", version: fc))
            case (.some, _):
                units.append(.init(label: subject.name, version: oc))
            default:
                units.append(.init(label: subject.name, version: fc))
            }
        }
        return units
    }

    var body: some View {
        HStack(alignment: .top, spacing: 6) {
            Image(systemName: "exclamationmark.triangle")
            Text(text)
            Spacer(minLength: 0)
        }
        .font(.caption)
        .foregroundColor(.orange)
        .padding(.horizontal, 4)
        .accessibilityElement(children: .combine)
    }
}

/// One-line summary shown while a rocket's section is collapsed:
/// state · altitude · speed · battery.
/// One quiet line under the rocket state banner while telemetry is not live
/// (#836 item 3).
///
/// The section header already carries the age ("via Base 1 · 47 s ago"), but
/// it is caption2 secondary text that doubles as the transport line, sitting
/// ABOVE the state banner — easy to read past on a pad, where the eye goes to
/// the big state word and the cards under it.  This repeats the fact where
/// those cards start.
///
/// Advisory only: it never recolors the state banner, matching the preflight
/// and "LoRa off" lines it sits alongside.  Renders nothing while live.
struct StaleTelemetryAdvisoryRow: View {
    let freshness: RocketFreshness
    var now: Date = Date()

    /// The rendered text, or nil when the line stays silent.
    /// `messageForTest` is the same value — SwiftUI bodies are not directly
    /// assertable, so the copy the test reads has to be the copy the body
    /// renders.
    var messageForTest: String? { message }

    private var isPaced: Bool {
        if case .paced = freshness { return true }
        return false
    }

    private var message: String? {
        switch freshness {
        case .live:
            return nil
        case .paced(let age, let every):
            return LoraPadPacing.cardLine(ageMs: Int((age * 1000).rounded()),
                                          gapMs: Int((every * 1000).rounded()))
        case .stale(let age):
            return "Telemetry \(RocketFreshness.ageText(age)) old"
        case .lost(let seen):
            guard let seen else { return "No telemetry received" }
            return "Link lost — last heard \(RocketFreshness.ageText(now.timeIntervalSince(seen))) ago"
        }
    }

    var body: some View {
        if let message {
            HStack(spacing: 6) {
                Image(systemName: isPaced ? "timer" : "clock.badge.exclamationmark")
                    .font(.caption)
                Text(message)
                    .font(.caption)
                    .fixedSize(horizontal: false, vertical: true)
                Spacer(minLength: 0)
            }
            // Paced is not a warning: the rocket sends as often as its
            // region allows on the ground.
            .foregroundColor(isPaced ? .secondary : .orange)
            .padding(.horizontal, 4)
            .accessibilityElement(children: .combine)
            .accessibilityLabel(message)
        }
    }
}

struct CollapsedRocketSummary: View {
    let telemetry: TelemetryData

    var body: some View {
        HStack(spacing: 12) {
            Text(RocketStateView.displayLabel(for: telemetry.state))
                .font(.caption.weight(.bold))
            Text(telemetry.pressureAltDisplay)
                .font(.system(.caption, design: .monospaced))
            Text(telemetry.altitudeRateDisplay)
                .font(.system(.caption, design: .monospaced))
            Spacer()
            Text(telemetry.socDisplay)
                .font(.system(.caption, design: .monospaced))
        }
        .padding(.horizontal, 12)
        .padding(.vertical, 8)
        .background(Color(.systemGray6))
        .cornerRadius(8)
    }
}

//
//  DashboardCards.swift
//  TinkerRocketApp
//
//  The cards of the rocket on screen that the pinned rows brought with them:
//  its warnings, Readiness, Flight, Recovery, Position, Recording and the
//  Details page.  Their order is `DashboardCard`'s.  The other cards (Signal,
//  Pyro, Battery, Tools) are in DashboardView.swift.
//

import Combine
import CoreLocation
import SwiftUI

extension View {
    /// How every card of the dashboard looks. The whole Signal card has to be on
    /// the first screen of the smallest phone with two rockets on it (owner,
    /// 2026-12-27), so the ones over it are close-set.
    func dashboardCard() -> some View {
        padding(.horizontal, 16)
            .padding(.vertical, 12)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(Color(.systemGray6))
            .cornerRadius(10)
    }
}

// MARK: - Warnings

/// One line above the first card. A tap, where it has one, opens what mends it.
struct AttentionNote: Identifiable {
    let text: String
    var icon = "exclamationmark.triangle"
    var level: StatusLevel = .caution
    var open: (() -> Void)?

    var id: String { text }
}

/// Every warning that is not a reason in the Readiness card, together. Notes:
/// none of them changes the verdict or keeps a board from arming.
struct AttentionCard: View {
    let notes: [AttentionNote]

    var body: some View {
        if !notes.isEmpty {
            VStack(alignment: .leading, spacing: 8) {
                ForEach(notes) { note in
                    if let open = note.open {
                        Button(action: open) { line(note, opens: true) }.buttonStyle(.plain)
                    } else {
                        line(note, opens: false)
                    }
                }
            }
            .padding(.horizontal, 12)
            .padding(.vertical, 10)
            .frame(maxWidth: .infinity, alignment: .leading)
            .background(TRColor.statusWarn.opacity(0.12))
            .cornerRadius(10)
        }
    }

    private func line(_ note: AttentionNote, opens: Bool) -> some View {
        HStack(alignment: .firstTextBaseline, spacing: 8) {
            Image(systemName: note.icon)
            Text(note.text).fixedSize(horizontal: false, vertical: true)
            Spacer(minLength: 0)
            if opens { Image(systemName: "chevron.right").font(.caption2) }
        }
        .font(.footnote.weight(.semibold))
        .foregroundColor(note.level.textColor)
        .contentShape(Rectangle())
        .accessibilityElement(children: .combine)
    }
}

// MARK: - On the pad

/// One thing that keeps the rocket from being ready, in a sentence: under the
/// verdict in the pinned row, and in Readiness.
struct ReasonLine: View {
    let reason: PadVerdict.Reason

    var body: some View {
        HStack(alignment: .firstTextBaseline, spacing: 8) {
            Image(systemName: reason.level.icon).foregroundColor(reason.level.textColor)
            Text(reason.long).multilineTextAlignment(.leading).fixedSize(horizontal: false, vertical: true)
        }
        .font(.footnote)
        .accessibilityElement(children: .combine)
    }
}

/// Why the verdict in the pinned row is what it is: every reason in a sentence,
/// the subsystems' dots, the checklist's count and whether the board has its
/// rocket's settings. The verdict itself is not said again.
struct ReadinessCard<Checklist: View, Settings: View>: View {
    let telemetry: TelemetryData
    let verdict: PadVerdict
    var relayed = false
    var pyroSettings = PadVerdict.PyroSettings.onBoard
    /// The values are the rocket's (`DashboardVisibility.showValueViews`).
    var showsDots = true
    /// Between the frames of a rocket that spaces them out on the ground.
    var pacing: String?
    @ViewBuilder let checklist: Checklist
    @ViewBuilder let settings: Settings
    /// All the reasons at once would push the Signal card off the first screen.
    /// The first is the one the row names, the dots have each one's subsystem,
    /// and a tap on "3 More" opens the rest. A tap on the verdict in the pinned
    /// row opens them there.
    @State private var showsAll = false

    private var folded: Int { showsAll ? 0 : verdict.more }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(alignment: .firstTextBaseline) {
                Text("Readiness").font(.headline)
                if folded > 0 {
                    Button("\(folded) More") { showsAll = true }
                        .font(.footnote.weight(.semibold))
                        .accessibilityHint("Shows the other reasons")
                }
                Spacer(minLength: 8)
                checklist
            }
            BootProgressLine(state: telemetry.state, boot: telemetry.fcBootProgress)
            if let detail = verdict.detail {
                Text(detail).font(.footnote).fixedSize(horizontal: false, vertical: true)
            } else if verdict.level == .neutral {
                Text(verdict.headline).font(.footnote).foregroundColor(.secondary)
            }
            ForEach(verdict.reasons.dropLast(folded), id: \.long) { ReasonLine(reason: $0) }
            if showsDots && telemetry.hasSensorHealth {
                HealthDotRow(rows: PadVerdict.healthRows(telemetry, pyroSettings: pyroSettings))
                // The GNSS board's IMU, while its dot is amber or red: why, in
                // one line under the dots ("gw"; without it, the colour's own
                // line). The same sentence is the dot's VoiceOver hint.
                if let line = telemetry.gnssImuReasonLine {
                    Text(line)
                        .font(.caption)
                        .foregroundColor(telemetry.gnssImuHealth == .bad ? .red : .orange)
                        .fixedSize(horizontal: false, vertical: true)
                }
                // It matters under a green verdict. Beside a reason it would
                // push the Signal card off the first screen.
                if relayed && (verdict.reasons.isEmpty || showsAll) {
                    Text(PadVerdict.notOverRadio)
                        .font(.caption).foregroundColor(.secondary)
                        .fixedSize(horizontal: false, vertical: true)
                }
            }
            if let pacing {
                Label(pacing, systemImage: "timer")
                    .font(.caption).foregroundColor(.secondary)
                    .fixedSize(horizontal: false, vertical: true)
            }
            settings
        }
        .dashboardCard()
    }
}

// MARK: - In the air

/// Boost and coast: the two numbers that matter, large, with their highest.
struct FlightCard: View {
    let telemetry: TelemetryData
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// "548 ft/s, Mach 0.49", by the speed of sound at sea level.
    static func topSpeedText(_ mps: Float?) -> String {
        guard let mps else { return "—" }
        return UnitFormatter.speed(Double(mps), decimals: 0) + String(format: ", Mach %.2f", Double(mps) / 340.3)
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 10) {
            Text("Flight").font(.headline)
            HStack(alignment: .top) {
                number("Altitude AGL", PinnedRow.Headline.altitudeText(telemetry.pressure_alt.map(Double.init)),
                       "Max \(PinnedRow.Headline.altitudeText(telemetry.max_alt_m.map(Double.init)))")
                Spacer(minLength: 8)
                number("Vertical speed", rate, "Max \(Self.topSpeedText(telemetry.max_speed_mps))")
            }
            FlightEventFlagsView(telemetry: telemetry)
        }
        .dashboardCard()
    }

    private var rate: String {
        guard let mps = telemetry.altitude_rate else { return "—" }
        return (mps < 0 ? "−" : "+") + PinnedRow.Headline.rateText(Double(mps))
    }

    private func number(_ label: String, _ value: String, _ most: String) -> some View {
        VStack(alignment: .leading, spacing: 2) {
            Text(label).font(.caption).foregroundColor(.secondary)
            Text(value).font(.title.weight(.bold)).monospacedDigit().lineLimit(1).minimumScaleFactor(0.6)
            Text(most).font(.caption).foregroundColor(.secondary).lineLimit(1).minimumScaleFactor(0.7)
        }
        .accessibilityElement(children: .combine)
    }
}

// MARK: - Where it is

/// "34.496120, -116.959040", to read out, copy and share.
struct CoordinateLine<More: View>: View {
    let coordinate: CLLocationCoordinate2D
    @ViewBuilder var more: More

    var body: some View {
        let text = String(format: "%.6f, %.6f", coordinate.latitude, coordinate.longitude)
        VStack(alignment: .leading, spacing: 10) {
            Text(text).font(.system(.footnote, design: .monospaced)).textSelection(.enabled)
            // Under each other where large text leaves no room side by side.
            ViewThatFits(in: .horizontal) {
                HStack(spacing: 10) { buttons(text).fixedSize() }
                VStack(alignment: .leading, spacing: 10) { buttons(text) }
            }
            .buttonStyle(.bordered)
            .controlSize(.small)
        }
    }

    @ViewBuilder private func buttons(_ text: String) -> some View {
        Button("Copy") { UIPasteboard.general.string = text }
        ShareLink(item: text) { Text("Share") }
        more
    }
}

/// Coming down and on the ground: how far, which way, and how old that is. The
/// arrow is the Signal card's, right below.
struct RecoveryCard<Map: View>: View {
    let fix: LastValidRocketFix
    let away: PinnedRow.Away?
    let now: Date
    @ViewBuilder let openMap: Map
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    private var age: TimeInterval { max(0, now.timeIntervalSince(fix.fixDate)) }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            ViewThatFits(in: .horizontal) {
                HStack(alignment: .firstTextBaseline) {
                    title
                    Spacer(minLength: 8)
                    lastFix
                }
                VStack(alignment: .leading, spacing: 4) { title; lastFix }
            }
            if let away {
                HStack(alignment: .firstTextBaseline, spacing: 12) {
                    Text(UnitFormatter.distance(away.distanceM)).font(.title.weight(.bold)).monospacedDigit()
                    Text("\(compassLabel(away.bearingDeg)), \(Int(away.bearingDeg.rounded()) % 360)°").fontWeight(.semibold)
                }
            }
            CoordinateLine(coordinate: fix.coordinate) { openMap }
        }
        .dashboardCard()
    }

    private var title: some View { Text("Recovery").font(.headline) }

    private var lastFix: some View {
        Text("Last Fix \(RocketFreshness.ageText(age)) Ago")
            .font(.footnote.weight(.semibold))
            .foregroundColor(age > RocketFreshness.lostAfter ? TRColor.rowStop : .secondary)
    }
}

/// The receiver's own word on its fix, and the last position.
struct PositionCard: View {
    let telemetry: TelemetryData
    var fix: LastValidRocketFix?
    /// The receiver the flight computer found ("u-blox", "mosaic-G5"): a V9
    /// finds its receiver at boot, and this is how the pad sees which.
    var receiver: String?

    private var status: String {
        let slot = PinnedRow.gnssSlot(telemetry, phase: .onPad).text
        let fixText = slot.hasPrefix("3D") ? "3D Fix · \(telemetry.num_sats) Satellites" : slot
        return [fixText, telemetry.gnss_h_acc_m.map { "±\(UnitFormatter.distance(Double($0)))" }, receiver]
            .compactMap { $0 }.joined(separator: " · ")
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Position").font(.headline)
            Text(status).font(.footnote)
            // Before the first fix: what the receiver hears ("gt").
            if let line = telemetry.gnssTrackingLine {
                Text(line).font(.caption).foregroundColor(.secondary).fixedSize(horizontal: false, vertical: true)
            }
            if let fix { CoordinateLine(coordinate: fix.coordinate) { EmptyView() } }
        }
        .dashboardCard()
    }
}

// MARK: - Details

/// The numbers that a flyer rarely reads, one tap from the dashboard: motion,
/// radio, data rates, currents, the firmware's own words.
struct RocketDetailsView: View {
    @ObservedObject var device: BLEDevice
    @ObservedObject var fleet: BLEFleet

    private var telemetry: TelemetryData { device.telemetry }
    private var relayed: Bool { device.isBaseStation }
    private var subject: RocketSubject? { fleet.rocket(on: device) }

    var body: some View {
        ScrollView {
            VStack(spacing: 16) {
                if !relayed { ActiveRocketHeader(device: device) }
                TimelineView(.periodic(from: .now, by: 1)) { context in link(now: context.date) }
                FlightSummaryView(telemetry: telemetry, showsAttitude: true)
                IMUView(telemetry: telemetry, isBaseStation: relayed,
                        orientationName: relayed ? telemetry.relayedOrientationName : device.imuOrientationName,
                        orientationMode: relayed ? telemetry.relayedOrientationMode : device.imuOrientationMode)
                if relayed { LoRaSignalView(telemetry: telemetry) }
                GPSView(telemetry: telemetry, receiver: relayed ? nil : device.fcGnss)
                BatteryView(telemetry: telemetry, isBaseStation: relayed, showsCurrent: true)
                // #1096: a climbing Frames Dropped means the link between the
                // two computers is losing sensor data.
                if !relayed { DataRatesView(telemetry: telemetry) }
            }
            .padding()
        }
        .navigationTitle("Details")
        .navigationBarTitleDisplayMode(.inline)
    }

    private func link(now: Date) -> some View {
        let record = subject.flatMap { relayed ? fleet.knownDevices.heardBoard($0, now: now) : nil }
        let hop = hopBadge(isBaseStation: relayed, hopModeOn: device.rocketConfig?.loraHopDisabled == false,
                           hopChannel: telemetry.hop_channel, state: telemetry.state)
        // A relayed board's are from its last Bluetooth link.
        let versions = relayed
            ? [record.flatMap { FirmwareStamp.identityLine(for: $0) }].compactMap { $0 }
            : [("Out computer", device.firmwareVersion), ("Flight computer", device.fcFirmwareVersion)]
                .filter { !$0.1.isEmpty }.map { "\($0.0) \($0.1)" }
        return VStack(alignment: .leading, spacing: 6) {
            Text("Link and firmware").font(.headline)
            if let subject {
                Text(RocketLink.sourceLine(for: subject, bluetoothSeen: record?.lastSeen, now: now))
            }
            if record != nil { Text("Settings as last confirmed over Bluetooth") }
            Text("Firmware state: \(telemetry.state)")
            if let hop { Text(hop.text) }
            ForEach(versions, id: \.self) { Text($0).foregroundColor(.secondary) }
        }
        .font(.footnote)
        .dashboardCard()
    }
}

extension HopBadge {
    var text: String {
        switch self {
        case .active:   return "Frequency Hopping"
        case .engaging: return "Hopping — engaging…"
        case .armed:    return "Hopping armed — starts when pad-ready"
        }
    }
}

// MARK: - The flight computer's start

/// What the flight computer is doing while it starts, and nothing otherwise.
/// Two very different things land here.  With "bs" present it is mid-boot and
/// we name the step.  Without it, a state still reading INITIALIZATION means it
/// has NEVER spoken (rail off, or not yet alive) — the OC's zeroed
/// rocket_state, not a rocket that is initializing — so say so.
struct BootProgressLine: View {
    let state: String
    /// FC boot progress — carried only while setup_fc() is still running.
    var boot: TelemetryData.FcBootProgress?

    // When the app first saw the boot state it is showing now.  "bt" is stamped
    // when a step STARTS and then repeats unchanged in every frame, so it
    // cannot say how long the FC has been sitting there; this can.
    @State private var stepSeenAt = Date()

    // The dwell needs its own clock.  Relying on the body being re-evaluated by
    // incoming telemetry fails in precisely the two cases the stall line exists
    // to catch: a WEDGED boot leaves `boot` unchanged (so SwiftUI has no reason
    // to re-render), and a dropped link stops delivering frames altogether — in
    // both the dwell would freeze and the stall would never appear.  1 Hz,
    // matching the Android twin's ticker; `now` is only written while a line is
    // actually showing, so there is no steady-state invalidation cost.
    private let ticker = Timer.publish(every: 1, on: .main, in: .common).autoconnect()
    @State private var now = Date()
    // The state the timestamp belongs to.  Without it the first render after a
    // step change still reads the OLD timestamp (onChange runs after the body),
    // which flashes "no progress for 300s" the instant a boot begins on a
    // dashboard that has been open a while.
    @State private var stepSeenFor: TelemetryData.FcBootProgress?

    var line: String? {
        if let boot { return boot.line(dwell: dwell) }
        return state == "INITIALIZATION" ? "Waiting for flight computer…" : nil
    }

    private var color: Color {
        guard let boot else { return .secondary }   // waiting on a silent FC
        // Rescue mode and "no flight loop" never "stall" (they stay put by
        // design), but neither is any more a healthy boot than a stalled one.
        return (boot.isRescue || boot.isNoFlightLoop || boot.isStalled(dwell: dwell) ||
                !boot.degradedSubsystems.isEmpty)
            ? .orange : .secondary
    }

    private var dwell: TimeInterval {
        guard boot != nil, boot == stepSeenFor else { return 0 }
        return now.timeIntervalSince(stepSeenAt)
    }

    var body: some View {
        Group {
            if let line {
                Text(line).font(.footnote).foregroundColor(color).fixedSize(horizontal: false, vertical: true)
            } else {
                EmptyView()
            }
        }
        .onAppear { noteStep() }
        .onChange(of: boot) { _ in noteStep() }
        .onReceive(ticker) { t in
            if line != nil { now = t }
        }
    }

    private func noteStep() {
        stepSeenAt = Date()
        now = stepSeenAt
        stepSeenFor = boot
    }
}

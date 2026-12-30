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

extension AttentionNote {
    /// One of the list's own lines (`PadNotes`). `settings`: what opens
    /// Settings here, nil where nothing can.
    init(_ note: PadNotes.Note, settings: (() -> Void)? = nil) {
        self.init(text: note.text, icon: note.kind.icon, level: note.level,
                  open: note.opensSettings ? settings : nil)
    }
}

extension PadNotes.Kind {
    var icon: String {
        switch self {
        case .pyroFault:            return "bolt.trianglebadge.exclamationmark"
        case .twoBoards:            return "exclamationmark.triangle.fill"
        case .firmware:             return "exclamationmark.arrow.triangle.2.circlepath"
        case .loraOff, .noRegion, .lostOnChannel, .radioBoard: return "antenna.radiowaves.left.and.right.slash"
        case .holdup:               return "bolt.slash"
        case .pyroOverlap:          return "bolt.horizontal"
        case .trimmed:              return "chart.bar.doc.horizontal"
        case .pacing:               return "timer"
        case .battery, .selfPowered, .notCalibrated, .firmwareDiffers: return "exclamationmark.triangle"
        }
    }
}

/// Every warning that is not a reason of the verdict, together (`PadNotes`).
/// None of them changes the verdict or keeps a board from arming, and none is
/// red while the verdict judges the board: what is red on the pad is a reason.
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

extension View {
    /// Of a board whose link dropped: what stands there is as it was, and
    /// nothing can be sent.
    func greyed(_ isGreyed: Bool) -> some View {
        disabled(isGreyed).opacity(isGreyed ? 0.5 : 1)
    }
}

/// After a confirmed Power Off, until live Bluetooth data says how it went: the
/// card without its tiles, since nobody has seen the board since.
struct PyroNotKnownCard: View {
    let ladder: PyroLadder

    var body: some View {
        VStack(alignment: .leading, spacing: 6) {
            Text(ladder.title).font(.headline)
            PyroLadderLines(ladder: ladder)
        }
        .fixedSize(horizontal: false, vertical: true)
        .dashboardCard()
    }
}

/// The lines under the pyro card's title: red and orange ones stand out, the
/// rest is quiet.
struct PyroLadderLines: View {
    let ladder: PyroLadder

    var body: some View {
        ForEach(Array(ladder.lines.enumerated()), id: \.offset) { _, line in
            switch line.level {
            case .stop, .caution:
                Text(line.text)
                    .font(.subheadline.weight(.semibold))
                    .foregroundColor(line.level == .stop ? TRColor.rowStop : TRColor.rowCaution)
                    .fixedSize(horizontal: false, vertical: true)
            case .neutral, .ok:
                Text(line.text).font(.footnote).foregroundColor(.secondary).fixedSize(horizontal: false, vertical: true)
            }
        }
    }
}

// MARK: - On the pad

/// The subsystems' dots, the checklist's count and whether the board has its
/// rocket's settings. The verdict and its reasons are in the pinned row, and are
/// not said again (user, 2026-12-28).
struct ReadinessCard<Checklist: View, Settings: View>: View {
    let telemetry: TelemetryData
    let verdict: PadVerdict
    var relayed = false
    var known = PadVerdict.Known()
    /// nil: no base station is connected, and the card has no LoRa dot.
    var lora: LoraDot?
    /// The values are the rocket's (`DashboardVisibility.showValueViews`).
    var showsDots = true
    /// Between the frames of a rocket that spaces them out on the ground.
    var pacing: String?
    @ViewBuilder let checklist: Checklist
    @ViewBuilder let settings: Settings

    /// The dot whose page is open, by its name: the page follows the dot, so it
    /// shows when what was done about it helped.
    private struct Asked: Identifiable { let id: String }
    @State private var asked: Asked?

    private var rows: [TelemetryData.SensorHealthRow] {
        let board = PadVerdict.healthRows(telemetry, pyroSettings: known.pyroSettings)
        return lora?.among(board) ?? board
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            HStack(alignment: .firstTextBaseline) {
                Text("Readiness").font(.headline)
                Spacer(minLength: 8)
                checklist
            }
            BootProgressLine(state: telemetry.state, boot: telemetry.fcBootProgress)
            // What the row has no room for: of a start-up that failed, what to do.
            if let detail = verdict.detail {
                Text(detail).font(.footnote).fixedSize(horizontal: false, vertical: true)
            }
            if showsDots && telemetry.hasSensorHealth {
                HealthDotRow(rows: rows) { asked = Asked(id: $0) }
                // The GNSS board's IMU, while its dot is amber or red: why, in
                // one line under the dots ("gw"; without it, the colour's own
                // line). The same sentence is the dot's VoiceOver hint.
                if let line = telemetry.gnssImuReasonLine {
                    Text(line)
                        .font(.caption)
                        .foregroundColor(telemetry.gnssImuHealth == .bad ? TRColor.rowStop : TRColor.rowCaution)
                        .fixedSize(horizontal: false, vertical: true)
                }
                // It matters under a green verdict. Until then there are
                // reasons to see to first.
                if relayed && verdict.reasons.isEmpty {
                    Text(PadVerdict.notOverRadio(telemetry))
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
        .sheet(item: $asked) { dot in
            if dot.id == LoraDot.name {
                let radio = lora ?? .noBaseStation
                DotDetailSheet(state: radio.state, detail: radio.detail)
            } else {
                // A channel's own row goes when it is not enabled any more.
                let row = rows.first { $0.name == dot.id } ?? .init(name: dot.id, state: .ok)
                DotDetailSheet(state: row.state,
                               detail: DotDetail.of(row, in: telemetry, relayed: relayed, known: known))
            }
        }
    }
}

/// Why a health dot is not green, what to do, and what it means for the flight.
struct DotDetailSheet: View {
    let state: TelemetryData.SensorHealth
    let detail: DotDetail
    @Environment(\.dismiss) private var dismiss
    /// As tall as what it says: what it means for the flight is at the end, and
    /// half a screen cuts it off.
    @State private var height: CGFloat = 480

    var body: some View {
        ScrollView {
            VStack(alignment: .leading, spacing: 18) {
                HStack(spacing: 10) {
                    HStack(spacing: 10) {
                        HealthMark(state: state, size: 16)
                        Text(detail.title).font(.title3.weight(.bold))
                    }
                    .accessibilityElement(children: .ignore)
                    .accessibilityLabel("\(detail.title), \(DotDetail.word(state))")
                    .accessibilityAddTraits(.isHeader)
                    Spacer(minLength: 0)
                    Button("Done") { dismiss() }.fontWeight(.semibold)
                }
                part(DotDetail.whyTitle, detail.why)
                part(DotDetail.fixTitle, detail.fix)
                part(DotDetail.flightTitle(state), detail.flight)
            }
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(.horizontal, 20)
            .padding(.top, 26)
            .padding(.bottom, 12)
            .background(GeometryReader { text in
                Color.clear
                    .onAppear { height = text.size.height }
                    .onChange(of: text.size.height) { height = $0 }
            })
        }
        .presentationDetents([.height(height)])
        .presentationDragIndicator(.visible)
    }

    @ViewBuilder
    private func part(_ title: String, _ text: String) -> some View {
        if !text.isEmpty {
            VStack(alignment: .leading, spacing: 4) {
                Text(title).font(.headline).accessibilityAddTraits(.isHeader)
                Text(text).fixedSize(horizontal: false, vertical: true)
            }
        }
    }
}

// MARK: - In the air

/// "Flight", and beside it the clock from launch.
struct FlightTitle: View {
    let seen: FlightSeen?
    let now: Date

    var body: some View {
        HStack(alignment: .firstTextBaseline, spacing: 10) {
            Text("Flight").font(.headline)
            if let clock = seen?.clock(now: now) {
                Text(clock).font(.headline).monospacedDigit().foregroundColor(.secondary)
            }
        }
    }
}

/// A line whose place is there before its text is. `longest`: about as long as
/// it gets, for the rows it takes in large text.
struct HeldLine: View {
    let text: String?
    let longest: String
    var alignment: Alignment = .topLeading

    var body: some View {
        ZStack(alignment: alignment) {
            Text(longest).hidden()
            if let text { Text(text) }
        }
    }
}

/// The Flight card (`FlightReading`): two numbers large enough to read at arm's
/// length, and under them the rest.
struct FlightCard: View {
    let telemetry: TelemetryData
    let phase: DisplayPhase
    var seen: FlightSeen?
    var now = Date()
    /// The link dropped: "Last Values" stands in the corner, over the card.
    var isLast = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    /// In the air what comes and goes has its place from the launch on, blank
    /// until there is something to say, so that no card below moves when it
    /// comes (owner, 2026-12-30). There is room for one line of it over the
    /// Signal card, which stays on the first screen: the parachute seen last.
    /// The touchdown stands beside the title.
    var body: some View {
        let reading = FlightReading.of(telemetry, phase: phase, units: unitSystem)
        let touchdown = seen?.touchdown(now: now)
        VStack(alignment: .leading, spacing: 8) {
            if phase.inFlight, !isLast {
                SideBySide {
                    FlightTitle(seen: seen, now: now)
                } trailing: {
                    HeldLine(text: touchdown, longest: "Touchdown in a Few Seconds", alignment: .topTrailing)
                        .font(.footnote).monospacedDigit()
                }
            } else {
                FlightTitle(seen: seen, now: now)
            }
            if !reading.large.isEmpty { FlightFigureRow(figures: reading.large, large: true) }
            if !reading.small.isEmpty { FlightFigureRow(figures: reading.small) }
            lines(highest: reading.highest, touchdown: isLast ? touchdown : nil)
            FlightEventFlagsView(telemetry: telemetry)
        }
        .dashboardCard()
    }

    @ViewBuilder
    private func lines(highest: String?, touchdown: String?) -> some View {
        let canopies = seen?.canopyLines(system: unitSystem) ?? []
        if phase.inFlight || !canopies.isEmpty {
            VStack(alignment: .leading, spacing: 0) {
                if phase.inFlight {
                    HeldLine(text: highest, longest: "Max 10000 ft AGL · 548 ft/s, Mach 0.49")
                    HeldLine(text: canopies.last, longest: "Drogue Seen T+2:05 at 10000 ft").fontWeight(.semibold)
                    if let touchdown { Text(touchdown) }
                } else {
                    // On the ground every parachute is listed.
                    ForEach(canopies, id: \.self) { Text($0).fontWeight(.semibold) }
                }
            }
            .font(.footnote)
            .monospacedDigit()
            .fixedSize(horizontal: false, vertical: true)
        }
    }
}

/// Two numbers side by side, each under its name.
struct FlightFigureRow: View {
    let figures: [FlightReading.Figure]
    var large = false
    @Environment(\.dynamicTypeSize) private var textSize

    var body: some View {
        let layout = textSize.isAccessibilitySize
            ? AnyLayout(VStackLayout(alignment: .leading, spacing: 8))
            : AnyLayout(HStackLayout(alignment: .top, spacing: 12))
        layout {
            ForEach(figures, id: \.label) { figure in
                VStack(alignment: .leading, spacing: 2) {
                    Text(figure.label).font(.caption).foregroundColor(.secondary)
                    Text(figure.text)
                        .font(large ? .system(size: Self.largeSize, weight: .bold) : .callout.weight(.semibold))
                        .monospacedDigit().lineLimit(1).minimumScaleFactor(0.5)
                }
                .frame(maxWidth: .infinity, alignment: .leading)
                .accessibilityElement(children: .combine)
            }
        }
    }

    /// Fixed: it is read at arm's length at every text size, and larger still
    /// "12,840 ft" would not fit half a phone.
    static let largeSize: CGFloat = 36
}

// MARK: - Where it is

/// "34.496120, -116.959040", to read out, copy and share.
struct CoordinateLine<More: View>: View {
    let coordinate: CLLocationCoordinate2D
    @ViewBuilder var more: More

    var body: some View {
        let text = RocketPlateText.position(coordinate)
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
                    Text(ArrowText.bearing(away.bearingDeg)).fontWeight(.semibold)
                }
            }
            CoordinateLine(coordinate: fix.coordinate) { openMap }
        }
        .dashboardCard()
    }

    private var title: some View { Text("Recovery").font(.headline) }

    private var lastFix: some View {
        Text(ArrowText.lastFix(ageS: age))
            .font(.footnote.weight(.semibold))
            .foregroundColor(age > RocketFreshness.lostAfter ? TRColor.rowStop : .secondary)
    }
}

/// Over a position that the rocket's newest packet does not have any more: how
/// old it is.
struct LastFixAge: View {
    let telemetry: TelemetryData
    let fix: LastValidRocketFix
    let now: Date

    var body: some View {
        if LastValidRocketFix.fromTelemetry(telemetry, rocketID: fix.rocketID) == nil {
            Text(ArrowText.lastFix(ageS: now.timeIntervalSince(fix.fixDate)))
                .font(.footnote.weight(.semibold)).foregroundColor(TRColor.rowCaution)
        }
    }
}

/// How good the satellite lock is, in the colour of the GNSS dot, then how
/// close, and by which receiver.
struct GnssLockLine: View {
    let telemetry: TelemetryData
    let hadFix: Bool
    var receiver: String?

    var body: some View {
        let lock = GnssReading.line(telemetry, hadFix: hadFix)
        let more = [telemetry.gnss_h_acc_m.map { "±\(UnitFormatter.distance(Double($0)))" }, receiver]
            .compactMap { $0 }.map { " · " + $0 }.joined()
        (Text(lock.text).fontWeight(.semibold).foregroundColor(lock.level.textColor) + Text(more))
            .font(.footnote)
            .fixedSize(horizontal: false, vertical: true)
    }
}

/// The receiver's own word on its fix, and the last position.
struct PositionCard: View {
    let telemetry: TelemetryData
    var fix: LastValidRocketFix?
    var now = Date()
    /// The receiver the flight computer found ("u-blox", "mosaic-G5"): a V9
    /// finds its receiver at boot, and this is how the pad sees which.
    var receiver: String?
    /// How much the receiver's own words fade with age. The last position does
    /// not: it is still the one to walk to.
    var fade = 1.0

    var body: some View {
        VStack(alignment: .leading, spacing: 8) {
            Text("Position").font(.headline)
            GnssLockLine(telemetry: telemetry, hadFix: fix != nil, receiver: receiver).opacity(fade)
            // Before the first fix: what the receiver hears ("gt").
            if let line = telemetry.gnssTrackingLine {
                Text(line).font(.caption).foregroundColor(.secondary).fixedSize(horizontal: false, vertical: true)
                    .opacity(fade)
            }
            if let fix {
                LastFixAge(telemetry: telemetry, fix: fix, now: now)
                CoordinateLine(coordinate: fix.coordinate) { EmptyView() }
            }
        }
        .dashboardCard()
    }
}

// MARK: - Details

/// The numbers that a flyer rarely reads, one tap from the dashboard: motion,
/// radio, data rates, the firmware's own words.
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
                MotionView(telemetry: telemetry)
                IMUView(telemetry: telemetry, isBaseStation: relayed,
                        orientationName: relayed ? telemetry.relayedOrientationName : device.imuOrientationName,
                        orientationMode: relayed ? telemetry.relayedOrientationMode : device.imuOrientationMode)
                if relayed { LoRaSignalView(telemetry: telemetry) }
                TimelineView(.periodic(from: .now, by: 1)) { context in
                    GPSView(telemetry: telemetry, receiver: relayed ? nil : device.fcGnss,
                            fix: subject?.key.flatMap { fleet.lastValidRocketFixes[$0] } ?? device.lastValidRocketFix,
                            now: context.date)
                }
                BatteryView(rocket: telemetry, phase: DisplayPhase.of(telemetry, relayed: relayed),
                            station: relayed ? device : fleet.foregroundBaseStation, exact: true)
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
            if let hop { Text(hop.line(channel: telemetry.hop_channel)) }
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
        case .waiting:  return "Hopping not started — starts when the checks finish"
        }
    }

    /// The channel the last frame came on: it says that both ends walk the
    /// same schedule (#150).
    func line(channel: Int?) -> String {
        self == .active ? text + (channel.map { " · Channel \($0)" } ?? "") : text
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
            ? TRColor.rowCaution : .secondary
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

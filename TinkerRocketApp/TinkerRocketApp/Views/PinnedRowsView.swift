//
//  PinnedRowsView.swift
//  TinkerRocketApp
//
//  The rows that stay at the top of the connected dashboard: three lines for
//  the rocket on screen, one for every other one, and one for the base station.
//  What they say is `PinnedRow`'s; which rocket is on screen is
//  `BLEFleet.shownRocket`'s.  Android twin: PinnedRows.kt.
//

import SwiftUI

struct PinnedRowsView: View {
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var locationManager: LocationManager
    /// The height of the page, for how much of it the rows may take.
    var pageHeight: CGFloat = 0
    @EnvironmentObject private var store: RocketProfileStore
    @EnvironmentObject private var syncer: ActiveRocketSyncer
    /// A page of the base station's own, from its line.
    var onBaseStation: (BoardPage, BLEDevice) -> Void = { _, _ in }
    @Environment(\.voiceCalloutsOn) private var voiceOn
    @State private var rowsHeight: CGFloat = 0
    /// A tap on the rocket on screen opened its verdict's reasons.
    @State private var showsReasons = false
    /// The rocket a tap asked about first (`RowTap.confirm`).
    @State private var asking: Question?

    private struct Question {
        let target: RocketSubject.ID
        let text: String
    }

    /// Of the page. With more rockets the rows scroll.
    static let mostOfThePage: CGFloat = 0.4
    /// While the reasons are open.
    static let mostWithReasons: CGFloat = 0.6

    /// The page's bars stop growing as well.
    static let largestText = DynamicTypeSize.accessibility1

    private var cap: CGFloat {
        pageHeight > 0 ? pageHeight * (showsReasons ? Self.mostWithReasons : Self.mostOfThePage) : .infinity
    }

    var body: some View {
        VStack(spacing: 0) {
            // 1 Hz: a rocket that has gone quiet publishes nothing, and its age
            // still has to count.
            TimelineView(.periodic(from: .now, by: 1)) { context in
                rows(now: context.date)
            }
            Divider()
            if let bs = fleet.shownBaseStation {
                if let lost = fleet.lostLink(of: bs) {
                    LostLinkLine(link: lost, fleet: fleet, name: bs.displayName, icon: BaseLineView.icon)
                } else {
                    BaseLineView(bs: bs, fleet: fleet, locationManager: locationManager) { onBaseStation($0, bs) }
                }
            } else {
                NoBaseLineView(fleet: fleet)
            }
            Divider()
        }
        // Larger, a line no longer fits the width, and the rows are all there is
        // on the first screen.
        .dynamicTypeSize(...Self.largestText)
        .background(Color(.systemBackground))
        .onChange(of: fleet.shownRocket?.id) { _ in showsReasons = false }
        .alert(RowTap.confirmTitle, isPresented: Binding(get: { asking != nil }, set: { if !$0 { asking = nil } }),
               presenting: asking) { question in
            Button("Switch") {
                Haptics.play(.switchRocket)
                if let rocket = fleet.scopedRockets.first(where: { $0.id == question.target }) { fleet.show(rocket) }
            }
            Button("Cancel", role: .cancel) {}
        } message: { question in
            Text(question.text)
        }
    }

    private func rows(now: Date) -> some View {
        let rows = fleet.namedRows(store: store, syncer: syncer, phone: locationManager.userLocation, now: now)
        let shown = fleet.shownRocket?.id
        // The last one's stands under the rows, where it does not scroll away.
        let last = rows.last.flatMap { $0.rocket.id == shown ? fleet.lostLink(ofRow: $0.rocket) : nil }
        return VStack(spacing: 0) {
            scrolling(rows, shown: shown)
            if let last { bluetoothLine(last) }
        }
    }

    private func bluetoothLine(_ lost: LostLink) -> some View {
        LostLinkLine(link: lost, fleet: fleet, name: "Bluetooth", icon: "iphone.radiowaves.left.and.right", adds: false)
    }

    private func scrolling(_ rows: [NamedRow], shown: RocketSubject.ID?) -> some View {
        ScrollView {
            VStack(spacing: 0) {
                if shown == nil, let bs = fleet.shownBaseStation {
                    ListeningRow(bs: bs, knownDevices: fleet.knownDevices)
                }
                ForEach(rows, id: \.rocket.id) { named in
                    if named.rocket.id != rows.first?.rocket.id || shown == nil { Divider() }
                    let isShown = named.rocket.id == shown
                    if let lost = fleet.lostLink(ofRow: named.rocket) {
                        if isShown {
                            button(named, isShown: true, among: rows)
                            if named.rocket.id != rows.last?.rocket.id { bluetoothLine(lost) }
                        } else {
                            ViewThatFits(in: .horizontal) {
                                HStack(spacing: 0) {
                                    button(named, isShown: false, among: rows, lost: lost)
                                    LookButton(link: lost, fleet: fleet).padding(.trailing, 16)
                                }
                                VStack(spacing: 0) {
                                    button(named, isShown: false, among: rows)
                                    bluetoothLine(lost)
                                }
                            }
                        }
                    } else {
                        button(named, isShown: isShown, among: rows)
                    }
                }
            }
            .onGeometryChange(for: CGFloat.self) { $0.size.height } action: { rowsHeight = $0 }
        }
        .frame(height: rowsHeight > 0 ? min(rowsHeight, cap) : nil)
        .scrollDisabled(rowsHeight <= cap)
    }

    /// - Parameter lost: its dropped link, to say in the row itself.
    private func button(_ named: NamedRow, isShown: Bool, among rows: [NamedRow], lost: LostLink? = nil) -> some View {
        Button { tap(named, among: rows) } label: {
            Group {
                if isShown {
                    ShownRocketRow(named: named, heading: locationManager.heading, speaks: speaks(named),
                                   showsReasons: showsReasons)
                } else {
                    OtherRocketRow(named: named, speaks: speaks(named), lost: lost)
                }
            }
            .contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .accessibilityLabel(spoken(named, isShown: isShown))
        .accessibilityAddTraits(isShown ? .isSelected : [])
        .accessibilityHint(hint(named, isShown: isShown))
        .contextMenu {
            // Not the one in the air: its row is how it is followed down.
            if !isShown, !named.row.phase.inFlight, let key = named.rocket.key {
                Button { fleet.hiddenRocketKeys.insert(key) } label: { Label("Hide", systemImage: "eye.slash") }
            }
            if let direct = named.rocket.direct {
                Button(role: .destructive) {
                    Haptics.play(.disconnect)
                    fleet.disconnect(direct)
                } label: {
                    Label("Disconnect", systemImage: "xmark.circle")
                }
            }
            if let lost = fleet.lostLink(of: named.rocket.lost) {
                Button(role: .destructive) { fleet.forget(lost.id) } label: {
                    Label("Remove", systemImage: "xmark.circle")
                }
            }
        }
        .background(ChecklistRecorder(rocket: named.rocket, fleet: fleet))
    }

    private func hint(_ named: NamedRow, isShown: Bool) -> String {
        guard isShown else { return "Shows this rocket" }
        guard named.row.opensReasons else { return "" }
        return showsReasons ? "Hides the reasons" : "Shows every reason"
    }

    private func speaks(_ named: NamedRow) -> Bool { fleet.speaksFor(named.rocket, voiceOn: voiceOn) }

    private func tap(_ named: NamedRow, among rows: [NamedRow]) {
        guard named.rocket.id != fleet.shownRocket?.id else {
            if named.row.opensReasons { withAnimation { showsReasons.toggle() } }
            return
        }
        guard fleet.tap(on: named.rocket) == .confirm else { return fleet.show(named.rocket) }
        let followed = rows.first {
            $0.rocket.key?.rocketID == fleet.foregroundBaseStation?.focusRocketID && $0.rocket.direct == nil
        }
        asking = Question(target: named.rocket.id,
                          text: RowTap.confirmText(flying: followed?.shortName ?? "The rocket it follows",
                                                   lost: followed?.row.age.level == .stop,
                                                   target: named.shortName))
    }

    private func spoken(_ named: NamedRow, isShown: Bool) -> String {
        let row = named.row
        var parts: [String?] = [named.name, named.board, row.phase == .powerOffSent ? nil : row.phase.word.capitalized,
                                row.sim ? SimBanner.tagSpoken : nil, row.age.text, row.headline.spoken]
        if named.rocket.lost != nil { parts.append("Bluetooth Lost") }
        if isShown {
            if showsReasons && row.opensReasons { parts += row.verdict.reasons.map(\.long) }
            parts += PinnedRow.slotNames.enumerated().map { "\($1) \(row.slots[$0].text)" }
        }
        if speaks(named) { parts.append("Voice callouts") }
        return parts.compactMap { $0 }.joined(separator: ", ")
    }
}

// MARK: - The rows

extension StatusLevel {
    /// As text on the page.
    var textColor: Color {
        switch self {
        case .neutral: return .primary
        case .ok:      return TRColor.rowOk
        case .caution: return TRColor.rowCaution
        case .stop:    return TRColor.rowStop
        }
    }

    /// Under white text.
    var fillColor: Color {
        switch self {
        case .neutral: return TRColor.verdictIdle
        case .ok:      return TRColor.verdictOk
        case .caution: return TRColor.verdictCaution
        case .stop:    return TRColor.verdictStop
        }
    }

    var icon: String {
        switch self {
        case .neutral: return "minus.circle"
        case .ok:      return "checkmark.circle.fill"
        case .caution: return "exclamationmark.triangle.fill"
        case .stop:    return "xmark.octagon.fill"
        }
    }
}

extension PinnedRow {
    static let slotNames = ["Pyro", "Battery", "GNSS", "Log"]
    var slots: [Slot] { [pyro, battery, gnss, log] }
}

extension PinnedRow.Headline {
    static func rateText(_ mps: Double?) -> String {
        mps.map { UnitFormatter.speed(abs($0), decimals: 0) } ?? "—"
    }

    static func altitudeText(_ meters: Double?) -> String { meters.map { UnitFormatter.altitude($0) } ?? "—" }

    /// "1840 ft NE".
    static func awayText(_ away: PinnedRow.Away) -> String {
        "\(UnitFormatter.distance(away.distanceM)) \(compassLabel(away.bearingDeg))"
    }

    var spoken: String {
        switch self {
        case .verdict(let v): return v.headline
        case .flight(let altitude, let rate):
            return "\(Self.altitudeText(altitude)), \((rate ?? 0) < 0 ? "down" : "up") \(Self.rateText(rate))"
        case .recovery(let away): return "\(Self.awayText(away)) to Last Fix"
        }
    }
}

/// The three lines of the rocket whose cards are below.
struct ShownRocketRow: View {
    let named: NamedRow
    /// Which way the phone points, for the arrow to the last fix.
    var heading: Double = 0
    var speaks = false
    /// Under the verdict, every reason of it.
    var showsReasons = false
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial
    @Environment(\.dynamicTypeSize) private var textSize

    private var row: PinnedRow { named.row }

    var body: some View {
        VStack(alignment: .leading, spacing: 4) {
            HStack(alignment: .firstTextBaseline, spacing: 8) {
                Text(named.name).font(.subheadline.weight(.bold)).lineLimit(1).layoutPriority(1)
                if let board = named.board {
                    Text(board).font(.caption).foregroundColor(.secondary).lineLimit(1)
                }
                Text(row.phase.word).font(.footnote.weight(.semibold)).lineLimit(1).fixedSize()
                if row.sim { SimTag() }
                if speaks { SpeakerMark() }
                Spacer(minLength: 0)
                Text(row.age.text)
                    .font(.subheadline.weight(.semibold)).monospacedDigit()
                    .foregroundColor(row.age.level.textColor)
                    .lineLimit(1).fixedSize()
            }
            headline.frame(minHeight: 32)
            if showsReasons && row.opensReasons {
                VStack(alignment: .leading, spacing: 8) {
                    ForEach(row.verdict.reasons, id: \.long) { reason in
                        HStack(alignment: .firstTextBaseline, spacing: 8) {
                            Image(systemName: reason.level.icon).foregroundColor(reason.level.textColor)
                            Text(reason.long).multilineTextAlignment(.leading)
                                .fixedSize(horizontal: false, vertical: true)
                        }
                        .font(.footnote)
                    }
                }
                .padding(.horizontal, 10)
                .padding(.vertical, 6)
            }
            ViewThatFits(in: .horizontal) {
                HStack(alignment: .top, spacing: 0) {
                    ForEach(row.slots.indices, id: \.self) { i in
                        if i > 0 { Spacer(minLength: 8) }
                        slot(i)
                    }
                }
                // Larger text, or a narrow phone.
                Grid(alignment: .leading, horizontalSpacing: 16, verticalSpacing: 4) {
                    GridRow { slot(0); slot(1) }
                    GridRow { slot(2); slot(3) }
                }
                .frame(maxWidth: .infinity, alignment: .leading)
            }
        }
        .padding(.horizontal, 16)
        .padding(.top, 5)
        .padding(.bottom, 6)
        .frame(maxWidth: .infinity, alignment: .leading)
    }

    private func slot(_ i: Int) -> some View {
        VStack(alignment: .leading, spacing: 0) {
            Text(PinnedRow.slotNames[i]).font(.caption2).foregroundColor(.secondary)
            Text(row.slots[i].text)
                .font(.footnote.weight(.semibold))
                .foregroundColor(row.slots[i].level.textColor)
        }
        .lineLimit(1)
        .fixedSize()
    }

    @ViewBuilder
    private var headline: some View {
        switch row.headline {
        case .verdict(let verdict):
            HStack(spacing: 8) {
                Image(systemName: verdict.level.icon)
                // Larger text goes on in a second line.
                Text(verdict.headline).lineLimit(textSize > .xLarge ? 2 : 1).minimumScaleFactor(0.7)
                Spacer(minLength: 0)
                if row.opensReasons {
                    // The arrow: a tap opens them, right here under the bar.
                    HStack(spacing: 4) {
                        if verdict.more > 0 { Text("+\(verdict.more)") }
                        Image(systemName: showsReasons ? "chevron.up" : "chevron.down").imageScale(.small)
                    }
                    .font(.subheadline.weight(.bold))
                }
            }
            .font(.title3.weight(.bold))
            .foregroundColor(.white)
            .padding(.horizontal, 10)
            .frame(maxWidth: .infinity, minHeight: 32)
            .background(verdict.level.fillColor)
            .cornerRadius(8)
        case .flight(let altitude, let rate):
            HStack(spacing: 8) {
                Text(PinnedRow.Headline.altitudeText(altitude))
                Text("·").foregroundColor(.secondary)
                Image(systemName: (rate ?? 0) < 0 ? "arrow.down" : "arrow.up").font(.headline.weight(.bold))
                Text(PinnedRow.Headline.rateText(rate))
            }
            .font(.title3.weight(.bold)).monospacedDigit()
            .lineLimit(1).minimumScaleFactor(0.7)
        case .recovery(let away):
            HStack(spacing: 8) {
                Image(systemName: "location.north.fill")
                    .foregroundColor(TRColor.accent)
                    .rotationEffect(.degrees(away.bearingDeg - heading))
                Text(PinnedRow.Headline.awayText(away)).font(.title3.weight(.bold)).monospacedDigit()
                Text("to Last Fix").font(.subheadline).foregroundColor(.secondary)
            }
            .font(.title3)
            .lineLimit(1).minimumScaleFactor(0.7)
        }
    }
}

/// Any other rocket, in one line. A tap shows it.
private struct OtherRocketRow: View {
    let named: NamedRow
    let speaks: Bool
    /// Its own link, which dropped.
    var lost: LostLink?
    @AppStorage("unitSystem") private var unitSystem: UnitSystem = .imperial

    private var row: PinnedRow { named.row }

    private var age: PinnedRow.Slot { lost?.state(at: Date()) ?? row.age }

    var body: some View {
        HStack(spacing: 8) {
            Text(named.shortName).font(.subheadline.weight(.bold)).lineLimit(1)
            Text(row.phase.word).font(.footnote.weight(.semibold)).lineLimit(1).fixedSize()
            if row.sim { SimTag() }
            if speaks { SpeakerMark() }
            Spacer(minLength: 0)
            headline.font(.subheadline.weight(.semibold)).lineLimit(1).minimumScaleFactor(0.8).layoutPriority(1)
            Text(age.text)
                .font(.footnote.weight(.semibold)).monospacedDigit()
                .foregroundColor(age.level.textColor)
                .lineLimit(1).fixedSize()
        }
        .padding(.horizontal, 16)
        .frame(maxWidth: .infinity, minHeight: 44)
    }

    @ViewBuilder
    private var headline: some View {
        switch row.headline {
        case .verdict(let verdict):
            Label(verdict.brief, systemImage: verdict.level.icon)
                .labelStyle(.titleAndIcon)
                .foregroundColor(verdict.level == .neutral ? .secondary : verdict.level.textColor)
        case .flight(let altitude, let rate):
            HStack(spacing: 4) {
                Text(PinnedRow.Headline.altitudeText(altitude))
                Image(systemName: (rate ?? 0) < 0 ? "arrow.down" : "arrow.up").font(.caption.weight(.bold))
                Text(PinnedRow.Headline.rateText(rate))
            }
            .monospacedDigit()
        case .recovery(let away):
            Text(PinnedRow.Headline.awayText(away)).monospacedDigit()
        }
    }
}

/// Beside the phase of a rocket whose flight is a simulated one.
private struct SimTag: View {
    var body: some View {
        Text(SimBanner.tag)
            .font(.caption2.weight(.heavy))
            .foregroundColor(.white)
            .padding(.horizontal, 5)
            .padding(.vertical, 1)
            .background(TRColor.verdictCaution)
            .cornerRadius(4)
            .fixedSize()
    }
}

private struct SpeakerMark: View {
    var body: some View {
        Image(systemName: "speaker.wave.2.fill").font(.caption2).foregroundColor(.secondary)
    }
}

/// While the base station has yet to hear the rocket it follows, or any.
private struct ListeningRow: View {
    @ObservedObject var bs: BLEDevice
    @ObservedObject var knownDevices: KnownDeviceStore

    var body: some View {
        HStack(spacing: 8) {
            Image(systemName: "dot.radiowaves.left.and.right").foregroundColor(.secondary)
            Text(text).font(.subheadline.weight(.semibold)).lineLimit(2)
            Spacer(minLength: 0)
        }
        .padding(.horizontal, 16)
        .frame(maxWidth: .infinity, minHeight: 44)
        .accessibilityElement(children: .combine)
    }

    private var text: String {
        guard let followed = bs.focusRocketID else { return "No rocket heard yet" }
        let name = knownDevices.heardName(networkID: bs.networkID, boardID: followed, name: nil)
        return "\(name): Not Heard Yet"
    }
}

// MARK: - A dropped link

/// Under what a board said last, its link: since when it is gone, and
/// Reconnect; while the app looks for it, that, and Stop (owner, 2026-12-28).
struct LostLinkLine: View {
    let link: LostLink
    @ObservedObject var fleet: BLEFleet
    let name: String
    let icon: String
    /// The base station's line is where Add is.
    var adds = true

    var body: some View {
        ViewThatFits(in: .horizontal) {
            HStack(spacing: 8) {
                title
                state
                Spacer(minLength: 0)
                buttons
            }
            VStack(alignment: .leading, spacing: 0) {
                HStack(spacing: 8) {
                    title
                    Spacer(minLength: 0)
                    state
                }
                .padding(.top, 6)
                HStack(spacing: 16) {
                    Spacer(minLength: 0)
                    buttons
                }
            }
        }
        .baseLine()
    }

    private var title: some View {
        HStack(spacing: 8) {
            Image(systemName: icon)
            Text(name).fontWeight(.bold).lineLimit(1)
        }
    }

    private var state: some View {
        // 1 Hz: nothing else redraws it.
        TimelineView(.periodic(from: .now, by: 1)) { context in
            let state = link.state(at: context.date)
            Text(state.text).fontWeight(.semibold).monospacedDigit().foregroundColor(state.level.textColor).lineLimit(1)
        }
    }

    @ViewBuilder
    private var buttons: some View {
        LookButton(link: link, fleet: fleet)
        if adds {
            HiddenRocketsButton(fleet: fleet)
            AddDeviceButton(fleet: fleet)
        }
    }
}

extension LostLink {
    func state(at now: Date) -> PinnedRow.Slot {
        isLooking ? .init(LinkLoss.looking, .caution)
                  : .init(LinkLoss.lostText(now.timeIntervalSince(droppedAt)), .stop)
    }
}

/// Reconnect, or Stop while the app looks for the board.
private struct LookButton: View {
    let link: LostLink
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        // Bluetooth is off: Stop still works.
        let can = link.isLooking || fleet.bluetoothAvailability.canScan
        Button {
            Haptics.play(link.isLooking ? .stopLooking : .reconnect)
            if link.isLooking { fleet.stopLooking(for: link.id) } else { fleet.look(for: link.id) }
        } label: {
            Text(link.isLooking ? LinkLoss.stop : LinkLoss.reconnect)
                .font(.footnote.weight(.bold)).lineLimit(1).fixedSize()
                .frame(minHeight: 32).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .foregroundColor(can ? TRColor.accent : .secondary)
        .disabled(!can)
        .accessibilityLabel("\(link.isLooking ? LinkLoss.stop : LinkLoss.reconnect) \(link.device.displayName)")
    }
}

// MARK: - The base station's line

/// Where the base station's line will be: Add is how it gets there while the
/// rocket's board stays connected.
private struct NoBaseLineView: View {
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        HStack(spacing: 10) {
            Image(systemName: "antenna.radiowaves.left.and.right.slash")
            // A board that has yet to say what it is may be one.
            if !fleet.devices.contains(where: { $0.deviceType == .unknown }) {
                Text("No base station connected").lineLimit(1)
            }
            Spacer(minLength: 0)
            HiddenRocketsButton(fleet: fleet)
            AddDeviceButton(fleet: fleet)
        }
        .baseLine()
    }
}

private extension View {
    func baseLine() -> some View {
        font(.footnote)
            .foregroundColor(.secondary)
            .padding(.horizontal, 16)
            .frame(maxWidth: .infinity, minHeight: 32)
    }
}

/// The base station in one line, or two where that is too narrow for all of it:
/// its battery, its own log, whether it hears the rocket that is on screen by
/// its own link, and Add. Its name opens its own settings and logs, and starts or
/// stops its log: the bar and the page are the rocket's (user, 2026-12-28).
struct BaseLineView: View {
    @ObservedObject var bs: BLEDevice
    @ObservedObject var fleet: BLEFleet
    @ObservedObject var locationManager: LocationManager
    let open: (BoardPage) -> Void

    static let icon = "antenna.radiowaves.left.and.right"

    private var line: BaseStationLine {
        .of(bs.baseBattery, logs: bs.telemetry.bs_logging_active,
            closesInSec: bs.telemetry.bs_log_silence_remaining_s.map(Int.init), storage: bs.bsStorage)
    }

    var body: some View {
        VStack(alignment: .leading, spacing: 0) {
            ViewThatFits(in: .horizontal) {
                HStack(spacing: 8) {
                    // Whole, or what it says goes on a line of its own.
                    name.fixedSize()
                    says
                    Spacer(minLength: 0)
                    buttons
                }
                VStack(alignment: .leading, spacing: 0) {
                    HStack(spacing: 10) {
                        name
                        Spacer(minLength: 0)
                        buttons
                    }
                    HStack(spacing: 10) { says }.minimumScaleFactor(0.7).padding(.bottom, 6)
                }
            }
            // What is wrong with the base station itself. It holds no rocket back.
            ForEach(line.notes, id: \.text) { note in
                Label(note.text, systemImage: note.level.icon)
                    .foregroundColor(note.level.textColor)
                    .fixedSize(horizontal: false, vertical: true)
                    .padding(.bottom, 6)
            }
        }
        .baseLine()
        // Phone GPS drives the direction-to-rocket arrow — only useful while a
        // base station is relaying positions.
        .onAppear {
            locationManager.startUpdates()
            // Re-report promptly on (re)appear: the fix at the start of a
            // logging session is the one worth having.
            locationManager.resetFixThrottle()
        }
        .onDisappear { locationManager.stopUpdates() }
        // …and, since the phone IS the base station's position, push it down so
        // the CSV records it. The BS has no GNSS, so without this the range
        // between the two ends is displayed and then discarded, and a range
        // test cannot be reconstructed from its own logs. Throttled inside
        // reportFix; the BS ignores it unless a session is open.
        .onReceive(locationManager.$userLocation) { _ in
            locationManager.reportFix(to: bs)
        }
        // The phone's LoRa region (cmd 86), looked up on the phone.
        .phoneRegionReport(bs, locationManager)
    }

    private var name: some View {
        Menu {
            Button { open(.settings) } label: { Label("Settings", systemImage: "gearshape") }
            Button { open(.files) } label: { Label("LoRa Logs", systemImage: "book") }
            let logs = bs.telemetry.bs_logging_active
            Button {
                Haptics.play(.logging)
                bs.sendSetBSLogging(!logs)
            } label: {
                Label(logs ? "Stop Base Stn Log" : "Start Base Stn Log",
                      systemImage: logs ? "stop.circle" : "record.circle")
            }
        } label: {
            HStack(spacing: 8) {
                Image(systemName: Self.icon).foregroundColor(TRColor.rowCaution)
                HStack(spacing: 3) {
                    Text(bs.displayName).fontWeight(.bold).lineLimit(1)
                    Image(systemName: "chevron.down").imageScale(.small)
                }
            }
            .frame(minHeight: 32)
            .contentShape(Rectangle())
        }
        .accessibilityLabel(bs.displayName)
        .accessibilityHint("Its settings and logs")
    }

    @ViewBuilder
    private var buttons: some View {
        HiddenRocketsButton(fleet: fleet)
        AddDeviceButton(fleet: fleet)
    }

    @ViewBuilder
    private var says: some View {
        slot(line.battery).accessibilityLabel("Battery \(line.battery.text)")
        slot(line.log)
        // 1 Hz: a rocket it no longer hears publishes nothing.
        TimelineView(.periodic(from: .now, by: 1)) { context in
            if let heard = fleet.shownRocket?.heardSlot(by: bs, now: context.date) {
                slot(heard)
            }
        }
    }

    /// Plain while there is nothing to say about it.
    private func slot(_ slot: PinnedRow.Slot) -> some View {
        Text(slot.text)
            .fontWeight(slot.level == .neutral ? .regular : .semibold)
            .foregroundColor(slot.level == .neutral ? .secondary : slot.level.textColor)
            .lineLimit(1)
    }
}

/// Brings back the rows that were hidden.
struct HiddenRocketsButton: View {
    @ObservedObject var fleet: BLEFleet

    private var hidden: [RocketKey] {
        let shown = Set(fleet.dashboardRockets.compactMap(\.key))
        return fleet.scopedRockets.compactMap(\.key).filter { !shown.contains($0) }
    }

    var body: some View {
        if !hidden.isEmpty {
            Button("\(hidden.count) Hidden") { fleet.hiddenRocketKeys.subtract(hidden) }
                .accessibilityLabel("Show \(hidden.count) Hidden")
        }
    }
}

/// Connect another board: an explicit scan opens the picker (#394).
/// #1413: greyed out when Bluetooth cannot scan; the front page's status line
/// is where the reason and the fix are shown.
struct AddDeviceButton: View {
    @ObservedObject var fleet: BLEFleet

    var body: some View {
        Button { fleet.startScanning(userInitiated: true) } label: {
            Text("+ Add").fontWeight(.bold).frame(minHeight: 32).contentShape(Rectangle())
        }
        .foregroundColor(fleet.bluetoothAvailability.canScan ? TRColor.accent : .secondary)
        .disabled(!fleet.bluetoothAvailability.canScan)
        .accessibilityLabel("Add")
    }
}

// MARK: - Every board's checklist

/// Keeps the run's record of the auto steps of one rocket's checklist up to
/// date while its row is on screen, which is always: the count itself stands in
/// the Readiness card of the rocket on screen, and another rocket's board can
/// pass a check meanwhile.
private struct ChecklistRecorder: View {
    let rocket: RocketSubject
    let fleet: BLEFleet

    var body: some View {
        if let direct = rocket.direct {
            Recorder(link: BoardLink(direct), fleet: fleet, source: direct)
        } else if let relay = rocket.relays.first(where: { $0.baseStation === fleet.foregroundBaseStation })
                    ?? rocket.freshestRelay {
            Recorder(link: BoardLink(relay.baseStation, boardID: relay.remote.rocketID), fleet: fleet,
                     source: relay.remote)
        }
    }

    /// Goes by each frame of `source`: a check can pass in one and not in the
    /// next.
    private struct Recorder<Source: ObservableObject>: View {
        let link: BoardLink
        @ObservedObject var fleet: BLEFleet
        @ObservedObject var source: Source
        @EnvironmentObject private var store: RocketProfileStore
        @EnvironmentObject private var preflight: PreflightStore
        @EnvironmentObject private var syncer: ActiveRocketSyncer

        var body: some View {
            if case .list(let list)? = fleet.checklistLine(for: link, in: store, preflight: preflight) {
                Color.clear.recordingPreflight(
                    PreflightReading.now(list: list, fleet: fleet, profileStore: store, preflight: preflight,
                                         syncer: syncer).seen,
                    for: list)
            }
        }
    }
}

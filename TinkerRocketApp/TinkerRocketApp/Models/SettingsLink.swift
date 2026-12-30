//
//  SettingsLink.swift
//  TinkerRocketApp
//
//  What this connection has shown about a board's settings: what the board
//  reported, whether its flight computer has answered, how far the writes have
//  got, and what each group was last sent (docs/plans/rockets-and-devices.md,
//  "When a board connects").
//
//  The out computer acknowledges a write at once, keeps it in memory, and hands
//  the flight computer about one command a second. A pulled battery empties that
//  memory. So a write counts twice: once it is acknowledged, and once the flight
//  computer has had time to take it.
//
//  The BLEDevice keeps it and drops it with the link, so it outlives the
//  syncer's attach, the board being Unassigned and its rocket being deleted.
//

import Foundation

struct SettingsLink {
    /// The commands the out computer keeps to itself, the same on Android. It
    /// hands on every other one, settings or not, and they all wait in the same
    /// memory. A command nobody listed counts as handed on.
    static let keptByOutComputer: Set<UInt8> = [
        2, 3, 8, 9, 10, 11, 17, 18, 20, 23, 40, 41, 42, 45, 46, 60, 68, 82, 85, 86, 87, 89, 90, 91, 92,
    ]
    /// The continuity and the fire test: the out computer hands them on before
    /// everything else that waits.
    private static let handedOnFirst: Set<UInt8> = [35, 36]
    /// The angles of the servo test. The newest replace those that wait, so no
    /// more than two are ever on the board: one on its way and one waiting.
    private static let servoTest: UInt8 = 24
    /// The most writes that can be ahead of the next connection's: the out
    /// computer's queue has 20 places (CMD_QUEUE_DEPTH), and a command written
    /// again takes the place of the one that waits. One more may be on its way
    /// to the flight computer.
    private static let mostLeftOpen = 21

    /// A config group as sent to the board, by a write that has not failed.
    struct Sent {
        /// The settings it was sent from. Only the group's own fields count.
        var settings: RocketProfile
        /// The number of its write, which the board's answer goes by. nil: it
        /// was made on the last connection, or it is to be made again.
        var write: Int?
        /// How many writes the flight computer has taken once it has this one:
        /// its number, or more when others were handed on first.
        var place = 0
        /// The board is known to hold it.
        var confirmed = false
    }

    /// What a connection left behind, for the next one with the same board: the
    /// out computer may still hand it on, minutes later.
    struct LeftOpen {
        /// The writes the flight computer has not had time to take, as far as
        /// the out computer can still have them.
        var writes: Int
        /// The values sent and not confirmed.
        var sent: [ConfigGroup: RocketProfile]
    }

    /// Tells this connection from the next one with the same device.
    let id = UUID()

    // MARK: - What the board said

    /// What the board's own readback says. `BLEDevice.rocketConfig` also shows
    /// what was sent since, which the board may not hold.
    private(set) var report: RocketConfig?

    /// The main `config` report has arrived. What only that report carries is
    /// the app's own default until then, whatever else has been read.
    private(set) var mainReported = false

    /// The flight computer itself has reported: the first `config_pyro` with
    /// `src` `fc` has arrived.
    private(set) var flightComputerReported = false
    /// What that first one said about its settings being stored (`fnv`). False
    /// on a flight computer that was erased or replaced, or never set up.
    private(set) var storedAtFirstReport: Bool?

    /// How many writes had been taken when the last `config_pyro` arrived. nil
    /// before the first.
    private(set) var pyroReportedAt: Int?
    /// The same of the last `config_pyro_lim`: the ascent channels' limits, in a
    /// report of their own right after the channels'.
    private(set) var pyroLimitsReportedAt: Int?

    /// The board could take settings for a while and its flight computer did
    /// not answer: an old one behind a newer out computer never does.
    var waitUsedUp = false
    /// The same of an ascent channel's limits: firmware from before they were
    /// reported never sends them.
    var limitsWaitUsedUp = false

    /// There is a readback to go by.
    var hasReadback: Bool { mainReported || pyroReportedAt != nil }

    /// Firmware from before the readback named its sources: its settings can't
    /// be checked against the flight computer.
    var namesNoSource: Bool { pyroReportedAt != nil && report?.pyroSource == .unknown }

    /// The flight computer has answered, as far as it ever will. Firmware that
    /// names no source has when the board can take settings.
    func answered(canTake: Bool) -> Bool {
        flightComputerReported || (namesNoSource && canTake)
    }

    /// The flight computer reports a channel that fires on the way up, and has
    /// not reported its limits.
    var limitsMissing: Bool {
        guard pyroReportedAt != nil, let report, report.pyroSource == .flightComputer,
              report.pyroLimitsSource != .flightComputer else { return false }
        return [report.pyro1TriggerMode, report.pyro2TriggerMode, report.pyro3TriggerMode, report.pyro4TriggerMode]
            .contains { PyroTriggerRule.isAscent($0) }
    }

    /// A readback frame arrived, which says this of the board.
    mutating func noteReport(_ change: (inout RocketConfig) -> Void) {
        var now = report ?? RocketConfig()
        change(&now)
        report = now
    }

    /// The frame was the main `config` one.
    mutating func noteMainReport() { mainReported = true }

    /// The frame was `config_pyro`.
    mutating func notePyroReport() {
        pyroReportedAt = taken
        if report?.pyroSource == .flightComputer && !flightComputerReported {
            flightComputerReported = true
            storedAtFirstReport = report?.pyroStoredOnFlightComputer
        }
    }

    /// The frame was `config_pyro_lim`.
    mutating func notePyroLimitsReport() { pyroLimitsReportedAt = taken }

    // MARK: - What was written

    /// The commands written that the out computer hands on, how many of them it
    /// has acknowledged, and how many the flight computer has had time to take.
    private(set) var writes = 0
    private(set) var acknowledged = 0
    private(set) var taken = 0
    /// The writes not answered yet, oldest first, and whether each is one of
    /// those.
    private var unanswered: [(command: UInt8, counts: Bool)] = []
    /// When the last of them was acknowledged.
    private var lastAnswer: Date?
    /// The places of the servo test's writes that count and are not taken yet.
    private var servoTests: [Int] = []

    /// What each group was last sent, as far as this connection knows: what the
    /// board has, or is about to get, whatever it reports.
    private(set) var sent: [ConfigGroup: Sent] = [:]
    /// What it was sent before that, oldest first: it stands again if the last
    /// write fails.
    private var sentBefore: [ConfigGroup: [Sent]] = [:]
    /// The values whose write failed, of the groups not written since. They are
    /// not written again on this connection until the value changes or Send All
    /// is pressed.
    private(set) var failed: [ConfigGroup: RocketProfile] = [:]

    /// The pyro config last written on this connection, which a report of the
    /// flight computer has to confirm. nil: that write failed, or it is to be
    /// made again.
    var pyroWritten: Sent? {
        guard failed[.pyro] == nil, let last = sent[.pyro], last.write != nil else { return nil }
        return last
    }
    /// The write of the pyro config the board was last asked about.
    var askedAbout: Int?
    /// Pyro settings were written on this connection. What the flight computer
    /// reports from then on is this connection's own doing, and is not asked
    /// about (`RocketConfig.pyroSend`).
    private(set) var wrotePyro = false

    /// The board's calibrations were pushed, or asked for, on this connection.
    var calibrationsSynced = false

    /// `command` was written to the command characteristic.
    mutating func noteWrite(_ command: UInt8) {
        servoTests.removeAll { $0 <= taken }
        let counts = !Self.keptByOutComputer.contains(command)
            && !(command == Self.servoTest && servoTests.count == 2)
        unanswered.append((command, counts))
        guard counts else { return }
        writes += 1
        if command == Self.servoTest { servoTests.append(writes) }
        if Self.handedOnFirst.contains(command) { moveBack() }
    }

    /// A write that is handed on first takes its place before those not taken
    /// yet.
    private mutating func moveBack() {
        let taken = self.taken
        changeEachSent { _, one in if one.place > taken { one.place += 1 } }
        servoTests = servoTests.map { $0 + 1 }
    }

    private mutating func changeEachSent(_ change: (ConfigGroup, inout Sent) -> Void) {
        for group in sent.keys { change(group, &sent[group]!) }
        for (group, all) in sentBefore {
            for i in all.indices { change(group, &sentBefore[group]![i]) }
        }
    }

    /// The board answered its oldest unanswered write: it takes them in order,
    /// and does not say which it means. A write that failed never got there; its
    /// number is used up all the same. Returns the command, nil when none was
    /// left to answer.
    @discardableResult
    mutating func noteAnswer(failed: Bool, at now: Date) -> UInt8? {
        guard !unanswered.isEmpty else { return nil }
        let (command, counts) = unanswered.removeFirst()
        guard counts else { return command }
        acknowledged += 1
        lastAnswer = now
        for (group, last) in sent {
            if last.write == acknowledged {
                if failed {
                    self.failed[group] = last.settings
                    sent[group] = sentBefore[group]?.popLast()
                } else {
                    sentBefore[group] = nil
                }
            } else if let i = sentBefore[group]?.firstIndex(where: { $0.write == acknowledged }) {
                if failed { sentBefore[group]?.remove(at: i) } else { sentBefore[group]?.removeFirst(i) }
            }
        }
        return command
    }

    /// `group` was written from `settings`, as the last write made.
    mutating func noteSent(_ group: ConfigGroup, from settings: RocketProfile) {
        if let last = sent[group] { sentBefore[group, default: []].append(last) }
        sent[group] = Sent(settings: settings, write: writes, place: writes)
        failed[group] = nil
        if group == .pyro { wrotePyro = true }
    }

    /// Nothing was sent of `group`, as far as this connection goes: the board's
    /// report counts.
    mutating func forget(_ group: ConfigGroup) {
        sent[group] = nil
        sentBefore[group] = nil
        failed[group] = nil
    }

    /// The flight computer has had time to take the next write. Returns the
    /// groups this confirms: every one whose last write is taken now. Pyro is
    /// not one of them unless the firmware names no source: only the flight
    /// computer's own report confirms it (`RocketConfig.pyroAnswer`).
    mutating func noteTaken(at now: Date) -> Set<ConfigGroup> {
        taken += 1
        // The next write's time starts where this one's ended, but not before
        // the board had it.
        let left = (waits[.taken]?.heard ?? 0) - Wait.taken.seconds
        waits[.taken]?.heard = max(0, min(left, lastAnswer.map(now.timeIntervalSince) ?? left))

        let taken = self.taken, byTime = namesNoSource
        var confirmed: Set<ConfigGroup> = []
        changeEachSent { group, one in
            guard one.write != nil, one.place <= taken, !one.confirmed, group != .pyro || byTime else { return }
            one.confirmed = true
            confirmed.insert(group)
        }
        return confirmed.filter { failed[$0] == nil && sent[$0]?.confirmed == true }
    }

    /// The flight computer reported the pyro config of `settings` as its own.
    mutating func notePyroConfirmed(_ settings: RocketProfile) {
        sent[.pyro]?.settings = settings
        sent[.pyro]?.confirmed = true
    }

    /// The board does not hold what it was sent of `groups` after all: that is
    /// to be written again.
    mutating func noteLost(_ groups: Set<ConfigGroup>) {
        for g in groups {
            sent[g]?.write = nil
            sent[g]?.confirmed = false
        }
    }

    /// The board has acknowledged the last write of `group`.
    func isAcknowledged(_ group: ConfigGroup) -> Bool {
        guard let write = sent[group]?.write else { return false }
        return acknowledged >= write
    }

    /// Send All: `groups` are to be written again. What is known of the board
    /// stays; a write that failed says nothing of it.
    mutating func sendAgain(_ groups: Set<ConfigGroup>) {
        for g in groups {
            sent[g]?.write = nil
            failed[g] = nil
        }
    }

    /// What was written and not taken yet is to be written again: a flight
    /// computer in a simulated flight goes on taking commands, and ignores the
    /// settings it refuses in flight.
    private mutating func sendUntakenAgain() {
        let taken = self.taken
        changeEachSent { _, one in if one.place > taken { one.write = nil } }
    }

    // MARK: - From one connection to the next

    /// The hardware ID is known, and with it what the last connection with this
    /// board left open.
    private(set) var isIdentified = false

    /// The board's hardware ID arrived. What the last connection `left` open
    /// goes on here: acknowledged, and not taken.
    mutating func identify(_ left: LeftOpen?) {
        isIdentified = true
        guard let left else { return }
        writes += left.writes
        acknowledged += left.writes
        sent = left.sent.mapValues { Sent(settings: $0) }
    }

    /// What this connection leaves open when it ends now. nil: nothing.
    var leftOpen: LeftOpen? {
        let left = LeftOpen(writes: min(writes - taken, Self.mostLeftOpen),
                            sent: sent.filter { !$0.value.confirmed }.mapValues(\.settings))
        return left.writes > 0 || !left.sent.isEmpty ? left : nil
    }

    // MARK: - The board's time

    /// What the flight computer can do with settings, by the board's telemetry.
    enum Power: Equatable {
        case unknown     // no telemetry yet
        case off         // the flight computer is off or starting
        case inFlight    // it refuses settings, though the out computer acknowledges them
        case on

        fileprivate init(_ telemetry: TelemetryData) {
            let access = SettingsAccess.evaluate(isConnected: true, isBaseStation: false, hasReceivedTelemetry: true,
                                                 pwrPinOn: telemetry.pwr_pin_on, state: telemetry.state,
                                                 bootStepReported: telemetry.fc_boot_step != nil)
            self = !access.allowsFlightComputerSettings ? .off : telemetry.state == "INFLIGHT" ? .inFlight : .on
        }
    }

    /// What the last telemetry frame showed.
    private(set) var power: Power = .unknown

    /// What the app waits for. Nothing is given up when a wait is over: it only
    /// changes what is known.
    enum Wait: CaseIterable {
        /// The flight computer's answer.
        case answer
        /// The limits of a channel that fires on the way up.
        case limits
        /// The flight computer to take the next write.
        case taken
        /// Before the board is asked for its readback again.
        case ask
        /// The flight computer has had time to take the pyro config, and goes on
        /// reporting another one. The config may only be late: the out computer
        /// has room for 18 commands, and hands them on in less time than this.
        case late

        var seconds: TimeInterval {
            switch self {
            case .answer, .limits: return 3
            case .taken: return 1.25
            case .ask: return 5
            case .late: return 30
            }
        }
    }

    private struct Waiting {
        /// How much of the board's time has passed, up to `counted`.
        var heard: TimeInterval = 0
        var counted: Date
    }

    private var waits: [Wait: Waiting] = [:]
    /// The last telemetry frame, if it showed that with live data.
    private var lastGoodFrame: Date?
    /// The most that passes from one of those to the next.
    private static let longestStep: TimeInterval = 1.25

    /// A telemetry frame of the board, as it arrives. Only these make the waits
    /// go on, by the time from one good one to the next: a phone's clock would
    /// count a setting as taken by a board that is already dead. A good one
    /// shows, with live data, a flight computer that takes settings.
    mutating func noteTelemetry(_ telemetry: TelemetryData, downloading: Bool, at now: Date) {
        power = Power(telemetry)
        if power == .inFlight && telemetry.sim_active { sendUntakenAgain() }
        if power != .on || downloading { dropWaits() }
        guard power == .on, telemetry.data_status == .live else {
            lastGoodFrame = nil
            return
        }
        for (wait, waiting) in waits {
            if let lastGoodFrame {
                let passed = now.timeIntervalSince(max(lastGoodFrame, waiting.counted))
                waits[wait]?.heard += min(max(passed, 0), Self.longestStep)
            }
            waits[wait]?.counted = now
        }
        lastGoodFrame = now
    }

    /// The wait for `wait` begins now, if it does not run yet; with nothing
    /// `missing` it is dropped.
    mutating func wait(for wait: Wait, while missing: Bool, from now: Date) {
        if !missing {
            waits[wait] = nil
        } else if waits[wait] == nil {
            waits[wait] = Waiting(counted: now)
        }
    }

    func isOver(_ wait: Wait) -> Bool { (waits[wait]?.heard ?? 0) >= wait.seconds }

    /// Whatever is still missing is waited for anew.
    mutating func dropWaits() { waits = [:] }
}

/// What each board's last connection left open, by hardware ID: in memory, until
/// the app closes. The fleet has the one its devices share, because a reconnect
/// makes a new BLEDevice.
@MainActor
final class LeftOpenSettings {
    // The swiftlang/swift#87316 workaround the other main-actor classes carry.
    nonisolated deinit {}

    private var boards: [String: SettingsLink.LeftOpen] = [:]

    func keep(_ left: SettingsLink.LeftOpen?, of unitID: String) { boards[unitID] = left }

    func take(of unitID: String) -> SettingsLink.LeftOpen? { boards.removeValue(forKey: unitID) }
}

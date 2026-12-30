//
//  BoardText.swift
//  TinkerRocketApp
//
//  What the app says about boards and the rockets they fly in: every text that
//  depends on something, so that the screens and both apps say it the same way.
//  Android twin: BoardText.kt. Both run the cases of
//  tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json; the rules are
//  in docs/plans/rockets-and-devices.md, Screens.
//

import Foundation

nonisolated enum BoardText {

    // MARK: - A board

    /// What kind of board it is.
    static func boardLabel(family: BoardFamily?) -> String {
        family?.displayName ?? "Flight computer"
    }

    /// Its name, or the end of its hardware ID when it has none.
    static func boardName(name: String, hardwareID: String) -> String {
        name.isEmpty ? "Board \(hardwareID.suffix(4))" : name
    }

    /// What a pre-flight checklist is called in a sentence and in a list of
    /// them: its rocket, and its board where the rocket has another checklist
    /// too (`others`). `board` nil: the rocket's own, from before a board was
    /// put in it.
    static func checklistName(rocket: String, board: String?, others: Bool) -> String {
        guard others else { return rocket }
        return board.map { "\(rocket) · \($0)" } ?? "\(rocket) (no board)"
    }

    /// The line under its name in My Devices. A Board ID of 0 is not set.
    static func boardLine(family: BoardFamily?, boardID: UInt8, hardwareID: String) -> String {
        [boardLabel(family: family), boardID > 0 ? "Board ID \(boardID)" : nil, hardwareID]
            .compactMap { $0 }.joined(separator: " · ")
    }

    static let unassigned = "Unassigned"

    static func currentRocket(rocket: String?) -> String {
        "Current Rocket: \(rocket ?? unassigned)"
    }

    /// A board heard through a base station, by the name it sends. Until that
    /// is heard, by the name of its record in My Devices, which can be empty;
    /// `record` is nil when it is not one board's for sure
    /// (`KnownDeviceStore.heardName`).
    static func heardName(name: String, record: String?, boardID: UInt8) -> String {
        [name, record ?? ""].first { !$0.isEmpty } ?? "Board ID \(boardID)"
    }

    static func setupTitle(family: BoardFamily?) -> String {
        "New \(family?.displayName ?? "Flight Computer")"
    }

    // MARK: - The scan list

    /// A device the app has a record of.
    struct ScanRecord: Equatable {
        let name: String
        let type: BLEDeviceType
        /// A flight computer's, when it has said so.
        let family: BoardFamily?
        /// The name of the rocket a flight computer flies in.
        let rocket: String?
    }

    struct ScanRow: Equatable {
        let type: BLEDeviceType
        let label: String
        /// Only for the one flight computer it can be.
        let rocketLine: String?
    }

    /// A device in the scan list. Before it connects, nothing but the name it
    /// advertises ties it to a record: of two records with that name only what
    /// both are is said, and a name no record has says what its prefix does.
    static func scanRow(name: String, records: [ScanRecord]) -> ScanRow {
        let known = records.filter { !name.isEmpty && $0.name == name && $0.type != .unknown }
        let type = known.count == 1 || Set(known.map(\.type)) == [.rocket]
            ? known[0].type : BLEDeviceType.from(name: name)
        let board = known.count == 1 && type == .rocket ? known[0] : nil
        let label: String
        switch type {
        case .rocket: label = boardLabel(family: board?.family)
        case .baseStation: label = "Base Station"
        case .unknown: label = "TinkerRocket device"
        }
        return ScanRow(type: type, label: label, rocketLine: board.map { currentRocket(rocket: $0.rocket) })
    }

    // MARK: - Putting a board in a rocket

    static func moveTitle(board: String, rocket: String) -> String { "Fly \(board) in \(rocket)?" }

    /// The rocket of a move message when it is made for the board. Not by the
    /// name being typed for it: that starts as the board's.
    static let newRocket = "the new rocket"

    /// What putting the board in the rocket does (BoardMove), for every prompt
    /// that asks.
    /// - Parameters:
    ///   - pyro: the rocket's channels 1 to 4.
    ///   - notSent: what the rocket would refuse of what it owns, and why
    ///     (`SettingsLimits.notSent`).
    ///   - connected: directly.
    ///   - canTake: the syncer's `canTakeSettings`.
    ///   - otherBoards: whether another board flies in the rocket.
    ///   - calibratedElsewhere: the board's magnetometer calibration is not
    ///     known to be from this rocket (`RocketProfileStore.magCalElsewhere`).
    ///   - calibratedIn: the rocket it is from, when that is known.
    static func moveMessage(rocket: String, owned: Set<ConfigGroup>, family: BoardFamily?, pyro: [PyroChannelConfig],
                            notSent: [SettingsLimits.NotSent], connected: Bool, canTake: Bool, otherBoards: Bool,
                            calibratedElsewhere: Bool, calibratedIn: String?, units: UnitSystem) -> String {
        let move = BoardMove(owned: owned, family: family)
        let refused = notSent.filter { move.sends.contains($0.group) }
        let sends = move.sends.subtracting(refused.map(\.group))
        let readsPyro = move.reads.contains(.pyro)
        let when = connected && canTake ? "now" : "the next time it is connected and powered on"
        var says: [String] = []
        if move.sends.isEmpty {
            says.append("The board's settings, pyro channels included, are read into \(rocket) \(when).")
        } else {
            if !sends.isEmpty {
                says.append("\(rocket)'s settings are sent to the board \(when): \(names(sends)).")
                if sends.contains(.pyro) { says.append(pyroChannels(pyro, units: units)) }
            }
            if !refused.isEmpty {
                says += refused.map(\.why)
                says.append("Until then the board keeps its own"
                            + (refused.contains { $0.group == .pyro } ? ", pyro channels included." : "."))
            }
            // When, only where no sentence before this one says it.
            let read = "read from the board" + (sends.isEmpty ? " \(when)." : ".")
            if readsPyro {
                says.append("Pyro channels, and anything else not set on \(rocket), are \(read)")
            } else if !move.reads.isEmpty {
                says.append("Anything not set on \(rocket) is \(read)")
            }
        }
        if !move.reads.isEmpty, !connected, otherBoards {
            says.append("\(rocket) already has a board. The first one to connect sets what is not set yet, "
                        + (readsPyro ? "pyro channels included, " : "") + "and the others are sent it.")
        }
        if calibratedElsewhere {
            says.append(calibratedIn.map {
                "The board's magnetometer was calibrated in \($0): calibrate it again in \(rocket)."
            } ?? "Calibrate the board's magnetometer again in \(rocket).")
        }
        return says.joined(separator: " ")
    }

    /// On a rocket's page, in place of its four channels: "Rocket Settings"
    /// above it says where they come from.
    static let pyroNotSet = "Not set yet."

    /// The channels that are on, for the header's one line.
    static func pyroEnabled(_ channels: [PyroChannelConfig]) -> String {
        let on = channels.indices.filter { channels[$0].enabled }.map { PyroChannelText.title($0 + 1) }
        return "Pyro: " + (on.isEmpty ? "None Enabled" : on.joined(separator: ", "))
    }

    /// Each channel in the words of the dashboard's pyro tiles.
    private static func pyroChannels(_ channels: [PyroChannelConfig], units: UnitSystem) -> String {
        guard channels.contains(where: { $0.enabled }) else { return "Pyro: all channels off." }
        let each = channels.enumerated().map { index, channel in
            "CH\(index + 1) " + (channel.enabled
                ? PyroTriggerRule.triggerDescription(mode: channel.mode, value: channel.value, unitSystem: units)
                : "off")
        }
        return "Pyro: \(each.joined(separator: ", "))."
    }

    /// The rocket picked is the one it is in.
    static func alreadyIn(board: String) -> String { "\(board) flies in this rocket now." }

    // MARK: - Pyro settings the phone has not seen

    /// The question the sync asks before it sends a pyro change over settings
    /// on the board that this phone neither sent nor read
    /// (`ActiveRocketSyncer.PyroQuestion`).
    static func pyroQuestionTitle(board: String) -> String { "\(board) has other pyro settings" }

    static func pyroQuestionMessage(rocket: String) -> String {
        "This phone did not send them or read them, so another phone may have set them. "
            + "\(rocket) has a pyro change waiting for this board. Nothing is sent until you choose."
    }

    /// The head of the board's side; the rocket's is its name.
    static let pyroOnBoard = "On the board"

    /// A channel that is the same on the board and in the rocket, on one line.
    static func pyroOnBoth(_ words: String) -> String { "\(words) on both" }

    static func pyroSendRockets(rocket: String) -> String { "Send \(rocket)'s" }
    static let pyroKeepBoards = "Keep the Board's"

    static func pyroKeepNote(rocket: String) -> String {
        "Keeping the board's puts them in \(rocket), and drops the change that was waiting."
    }

    /// One channel of the question, on both sides.
    struct PyroRow: Equatable {
        let channel: String
        let onBoard: String
        let ofRocket: String
        let differs: Bool
    }

    /// Each channel as the board has it and as the rocket would send it. When
    /// no channel reads differently, the difference is in what the short words
    /// leave out: then a channel that is off shows its trigger too, and heights
    /// and rates have a decimal.
    static func pyroQuestionRows(onBoard: [PyroChannelConfig], ofRocket: [PyroChannelConfig],
                                 units: UnitSystem) -> [PyroRow] {
        func rows(detail: Bool) -> [PyroRow] {
            zip(onBoard, ofRocket).enumerated().map { index, pair in
                let board = pyroChannel(pair.0, units: units, detail: detail)
                let rocket = pyroChannel(pair.1, units: units, detail: detail)
                return PyroRow(channel: "CH\(index + 1)", onBoard: board, ofRocket: rocket, differs: board != rocket)
            }
        }
        let short = rows(detail: false)
        return short.contains(where: \.differs) ? short : rows(detail: true)
    }

    /// One channel in full: its trigger, and an ascent channel's limits.
    private static func pyroChannel(_ ch: PyroChannelConfig, units: UnitSystem, detail: Bool) -> String {
        func shown(_ meters: Float) -> String {
            String(format: detail ? "%.1f" : "%.0f", UnitFormatter.metersToDisplay(Double(meters), system: units))
        }
        let trigger = detail && ch.mode == PyroTriggerRule.modeAltitudeOnDescent
            ? "\(shown(ch.value))\(UnitFormatter.altitudeUnit(units)) AGL on descent"
            : PyroTriggerRule.triggerDescription(mode: ch.mode, value: ch.value, unitSystem: units)
        guard ch.enabled else { return detail ? "Off (\(trigger))" : "Off" }
        guard PyroTriggerRule.isAscent(ch.mode) else { return trigger }
        var parts = [trigger, "max tilt \(ch.maxTiltDeg)\u{00B0} (\(ch.maxTiltEverDeg)\u{00B0} since launch)",
                     "min height \(shown(ch.minHeightM))\(UnitFormatter.altitudeUnit(units)) AGL",
                     "min climb \(shown(ch.minClimbMps))\(UnitFormatter.speedUnit(units))"]
        if ch.untilOn {
            parts.append("delay until tilt \(ch.untilTiltDeg)\u{00B0} or \(PyroTriggerRule.delayText(ch.untilMaxDelayS))s")
        }
        return parts.joined(separator: ", ")
    }

    // MARK: - Taking it out

    static func unassignTitle(board: String, rocket: String) -> String { "Take \(board) out of \(rocket)?" }

    static func unassignMessage(rocket: String) -> String {
        "The board keeps the settings it has now, pyro channels included. No settings are read or sent until it is "
            + "in a rocket again. \(rocket) keeps its settings."
    }

    static func forgetMessage(rocket: String?) -> String {
        (rocket.map { "It leaves \($0), which keeps its settings. " } ?? "")
            + "The board is set up as new at its next connect."
    }

    // MARK: - A board in no rocket

    /// What that means for it.
    static let noRocket = "No settings are read from or sent to this board until it is in a rocket. "
        + "It keeps the ones it has now, pyro channels included."

    static func lastIn(rocket: String) -> String {
        "Last in \(rocket). Put it back to use \(rocket)'s settings, or in a new rocket to keep the ones on the board."
    }

    /// The app took it out of its rocket: `rocket`, or nil when that is gone.
    static func erased(rocket: String?) -> String {
        "This board's flight computer has no stored settings: it was erased or replaced."
            + (rocket.map { " Put it back in \($0) to send it \($0)'s settings." } ?? "")
    }

    /// Under the list of boards that a scan found: a board takes one phone at a
    /// time and is silent meanwhile.
    static let scanListNote = "A board connected to another phone does not appear."

    /// The front page's line for a board whose settings were not its rocket's
    /// when an older build's store became one set of settings per rocket.
    static func leftRocket(board: String, rocket: String) -> String {
        "\(board) is no longer in \(rocket): a rocket now has one set of settings, and this board's were different. "
            + "Pick its rocket in My Devices."
    }

    /// Under the rocket a board's page shows.
    static func rocketCaption(rocket: String?) -> String {
        rocket == nil
            ? "Pick the rocket this board flies in. Until then it keeps the settings it has now."
            : "The rocket this board flies in now. Its settings come from the rocket and are edited on the rocket's page."
    }

    /// What a board is yet to be sent. The groups of `notSent`
    /// (`SettingsLimits.notSent`) are waiting for the user, not for the board:
    /// each says why instead.
    static func waitingToSend(_ groups: Set<ConfigGroup>, notSent: [SettingsLimits.NotSent]) -> String {
        let refused = notSent.filter { groups.contains($0.group) }
        let goes = groups.subtracting(refused.map(\.group))
        return ((goes.isEmpty ? [] : ["Waiting to send: \(names(goes))."]) + refused.map(\.why))
            .joined(separator: " ")
    }

    // MARK: - A rocket's settings

    /// In red at the top of a rocket's page, of its settings and of a connected
    /// board's, while a change is only in memory
    /// (`RocketProfileStore.changesUnsaved`).
    static let changesUnsaved = "The last change is not saved on this phone. Check its free storage."

    /// Under Rocket Settings on the rocket's page. `families`: its boards'.
    static func settingsCaption(owned: Set<ConfigGroup>, edition: AppEdition = .current,
                                families: [BoardFamily?]) -> String {
        let shown = AppFeatures(edition: edition, families: families).shownGroups
        guard !shown.isDisjoint(with: owned) else {
            return "Not set yet. They are read from the next board that connects in this rocket."
        }
        let missing = shown.subtracting(owned)
        return "What a board in this rocket is sent." + (missing.isEmpty ? "" : " Not set yet: \(names(missing)).")
    }

    /// A board that flies in the rocket.
    struct RocketBoard: Equatable {
        let name: String
        /// Directly.
        let connected: Bool
        /// The syncer is attached to it: one board is synced at a time.
        let synced: Bool
        /// The syncer's `canTakeSettings`: never of a board that is not synced.
        let canTake: Bool
    }

    /// What becomes of a change, at the top of Rocket Settings: of each board
    /// that is connected, the synced one first.
    static func settingsNote(boards: [RocketBoard]) -> String {
        let connected = boards.filter(\.connected)
        guard !connected.isEmpty else {
            return boards.isEmpty
                ? "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you put in it."
                : "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on."
        }
        let synced = connected.filter(\.synced).map {
            $0.canTake ? "\($0.name) is connected: changes are sent to it now."
                : "\($0.name) is connected but can't take changes yet. They are sent as soon as it can."
        }
        let others = connected.filter { !$0.synced }.map {
            "\($0.name) is connected but not synced: changes are sent to it once you tap its rocket on the dashboard."
        }
        return (synced + others).joined(separator: " ")
    }

    /// The settings on that screen the rocket does not have yet. nil: it has
    /// them all.
    static func notSetNote(owned: Set<ConfigGroup>, edition: AppEdition = .current,
                           families: [BoardFamily?]) -> String? {
        let missing = AppFeatures(edition: edition, families: families).shownGroups.subtracting(owned)
        guard !missing.isEmpty else { return nil }
        return "Not set yet: \(names(missing)). They are read from the next board that connects in this rocket."
    }

    static func boardWaiting(board: String, _ groups: Set<ConfigGroup>) -> String {
        "\(board): waiting to send \(names(groups))."
    }

    /// What a board is yet to be sent.
    struct Owed: Equatable {
        /// Its name.
        let board: String
        let groups: Set<ConfigGroup>
    }

    /// What the boards of a rocket are yet to be sent, a line each, and then
    /// why each group that the rocket would refuse is not sent
    /// (`SettingsLimits.notSent`): once, for all of them.
    static func boardsWaiting(_ owed: [Owed], notSent: [SettingsLimits.NotSent]) -> [String] {
        let refused = notSent.filter { one in owed.contains { $0.groups.contains(one.group) } }
        let boards = owed.compactMap { one -> String? in
            let goes = one.groups.subtracting(refused.map(\.group))
            return goes.isEmpty ? nil : boardWaiting(board: one.board, goes)
        }
        return boards + refused.map(\.why)
    }

    /// After a change on a connected board's settings screen.
    /// - Parameters:
    ///   - others: the other boards in its rocket that are not connected.
    ///   - othersConnected: those that are. One board is synced at a time, so
    ///     the change does not go to them by itself.
    static func savedNote(rocket: String, others: [String], othersConnected: [String]) -> String? {
        var says: [String] = []
        if !othersConnected.isEmpty {
            says.append("Also sent to \(listed(othersConnected)) once you tap "
                        + (othersConnected.count == 1 ? "its rocket" : "each one's rocket") + " on the dashboard.")
        }
        if !others.isEmpty {
            says.append("Also sent to \(listed(others)) when "
                        + (others.count == 1 ? "it next connects." : "they next connect."))
        }
        return says.isEmpty ? nil : (["Saved to \(rocket)."] + says).joined(separator: " ")
    }

    /// The state of a connected flight computer while `board` is the one that
    /// is synced.
    static func notSynced(board: String) -> String {
        "Not synced while \(board) is. Tap this board's rocket on the dashboard to sync it."
    }

    // MARK: - The dashboard's card

    /// A board says which one it is about a second after it connects.
    static let identifying = "Identifying board…"

    struct Card: Equatable {
        let rocket: String
        /// What to do about it.
        let hint: String?
        let board: String?
    }

    /// A direct link's rocket, and under it the board. `identified`: the board
    /// has said which one it is.
    static func card(identified: Bool, board: String, hardwareID: String, family: BoardFamily?,
                     rocket: String?) -> Card {
        guard identified else { return Card(rocket: identifying, hint: nil, board: nil) }
        return Card(rocket: rocket ?? unassigned,
                    hint: rocket == nil ? "Choose the rocket this board flies in." : nil,
                    board: "\(boardName(name: board, hardwareID: hardwareID)) · \(boardLabel(family: family))")
    }

    private static func names(_ groups: Set<ConfigGroup>) -> String { ConfigGroup.names(ConfigGroup.ordered(groups)) }

    /// "A", "A and B", "A, B and C".
    static func listed(_ names: [String]) -> String {
        guard names.count > 1, let last = names.last else { return names.first ?? "" }
        return "\(names.dropLast().joined(separator: ", ")) and \(last)"
    }
}

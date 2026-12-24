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

    /// The line under its name in My Devices. A Board ID of 0 is not set.
    static func boardLine(family: BoardFamily?, boardID: UInt8, hardwareID: String) -> String {
        [boardLabel(family: family), boardID > 0 ? "Board ID \(boardID)" : nil, hardwareID]
            .compactMap { $0 }.joined(separator: " · ")
    }

    static let unassigned = "Unassigned"

    static func currentRocket(rocket: String?) -> String {
        "Current Rocket: \(rocket ?? unassigned)"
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
    ///   - connected: directly.
    ///   - canTake: the syncer's `canTakeSettings`.
    ///   - otherBoards: whether another board flies in the rocket.
    static func moveMessage(rocket: String, owned: Set<ConfigGroup>, family: BoardFamily?, pyro: [PyroChannelConfig],
                            connected: Bool, canTake: Bool, otherBoards: Bool, units: UnitSystem) -> String {
        let move = BoardMove(owned: owned, family: family)
        let readsPyro = move.reads.contains(.pyro)
        let when = connected && canTake ? "now" : "the next time it is connected and powered on"
        var says: [String] = []
        if move.sends.isEmpty {
            says.append("The board's settings, pyro channels included, are read into \(rocket) \(when).")
        } else {
            says.append("\(rocket)'s settings are sent to the board \(when): \(names(move.sends)).")
            if move.sends.contains(.pyro) { says.append(pyroChannels(pyro, units: units)) }
            if readsPyro {
                says.append("Pyro channels, and anything else not set on \(rocket), are read from the board.")
            } else if !move.reads.isEmpty {
                says.append("Anything not set on \(rocket) is read from the board.")
            }
        }
        if !move.reads.isEmpty, !connected, otherBoards {
            says.append("\(rocket) already has a board. The first one to connect sets what is not set yet, "
                        + (readsPyro ? "pyro channels included, " : "") + "and the others are sent it.")
        }
        return says.joined(separator: " ")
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

    static func waitingToSend(_ groups: Set<ConfigGroup>) -> String { "Waiting to send: \(names(groups))." }

    // MARK: - A rocket's settings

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
        /// The syncer's `canTakeSettings`.
        let canTake: Bool
    }

    /// What becomes of a change, at the top of Rocket Settings.
    static func settingsNote(boards: [RocketBoard]) -> String {
        let connected = boards.filter(\.connected)
        if let board = connected.first(where: \.canTake) {
            return "\(board.name) is connected: changes are sent to it now."
        }
        if let board = connected.first {
            return "\(board.name) is connected but can't take changes yet. They are sent as soon as it can."
        }
        return boards.isEmpty
            ? "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you put in it."
            : "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on."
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

    /// After a change on a connected board's settings screen. `others`: the
    /// other boards in its rocket.
    static func savedNote(rocket: String, others: [String]) -> String? {
        guard let last = others.last else { return nil }
        guard others.count > 1 else { return "Saved to \(rocket). Also sent to \(last) when it next connects." }
        return "Saved to \(rocket). Also sent to \(others.dropLast().joined(separator: ", ")) and \(last) "
            + "when they next connect."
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
}

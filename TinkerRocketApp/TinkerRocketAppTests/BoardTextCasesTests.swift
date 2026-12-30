import XCTest
@testable import TinkerRocketApp

/// The words about boards and rockets, against the cases both apps share
/// (tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json; the Android
/// suite runs the same file, BoardTextCasesTest.kt). The file's own `_comment`
/// describes the cases.
@MainActor
final class BoardTextCasesTests: XCTestCase {

    private struct File: Decodable {
        let cases: [Case]
    }

    private struct Case: Decodable {
        let name: String
        let fn: String
        let input: Input
        let out: Out

        private enum CodingKeys: String, CodingKey { case name, fn, input = "in", out }
    }

    /// Every value a case can give. A function reads the ones it takes, and a
    /// missing one fails the case.
    private struct Input: Decodable {
        struct Record: Decodable { let name: String, type: String, family: String?, rocket: String? }
        struct Channel: Decodable {
            let on: Bool, mode: UInt8, value: Float
            let tilt, tiltEver, untilTilt: UInt8?
            let height, climb, untilMax: Float?
            let until: Bool?

            var config: PyroChannelConfig {
                (on, mode, value, tilt ?? 0, tiltEver ?? 0, height ?? 0, climb ?? 0, until ?? false, untilTilt ?? 0,
                 untilMax ?? 0)
            }
        }
        struct Board: Decodable { let name: String, connected: Bool, synced: Bool?, canTake: Bool }
        struct NotSent: Decodable { let group: String, why: String }
        struct Owed: Decodable { let board: String, gs: [String] }

        let family, name, hardwareID, rocket, units, board, edition, record, calibratedIn: String?
        let boardID: UInt8?
        let records: [Record]?
        let owned, gs, others, othersConnected: [String]?
        let families: [String?]?
        let pyro, onBoard, ofRocket: [Channel]?
        let connected, canTake, otherBoards, identified, calibratedElsewhere, another: Bool?
        let boards: [Board]?
        let notSent: [NotSent]?
        let owed: [Owed]?
    }

    /// A text, null, or an object of parts that are each a text or null.
    private enum Out: Decodable, Equatable {
        case text(String?)
        case parts([String: String?])

        init(from decoder: Decoder) throws {
            let value = try decoder.singleValueContainer()
            if value.decodeNil() {
                self = .text(nil)
            } else if let text = try? value.decode(String.self) {
                self = .text(text)
            } else {
                self = .parts(try value.decode([String: String?].self))
            }
        }
    }

    private static let file: URL = {
        var url = URL(fileURLWithPath: #filePath)
        for _ in 0..<3 { url.deleteLastPathComponent() }   // this file, TinkerRocketAppTests, TinkerRocketApp
        return url.appendingPathComponent("tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json")
    }()

    func testTheSharedCases() throws {
        let cases = try JSONDecoder().decode(File.self, from: Data(contentsOf: Self.file)).cases
        XCTAssertGreaterThanOrEqual(cases.count, 99, "the file lost its cases")
        for one in cases {
            XCTAssertEqual(try words(one.fn, one.input), one.out, one.name)
        }
    }

    private func words(_ fn: String, _ i: Input) throws -> Out {
        switch fn {
        case "boardLabel":
            return .text(BoardText.boardLabel(family: try family(i.family)))
        case "boardName":
            return .text(BoardText.boardName(name: try XCTUnwrap(i.name), hardwareID: try XCTUnwrap(i.hardwareID)))
        case "boardLine":
            return .text(BoardText.boardLine(family: try family(i.family), boardID: try XCTUnwrap(i.boardID),
                                             hardwareID: try XCTUnwrap(i.hardwareID)))
        case "currentRocket":
            return .text(BoardText.currentRocket(rocket: i.rocket))
        case "heardName":
            return .text(BoardText.heardName(name: try XCTUnwrap(i.name), record: i.record,
                                             boardID: try XCTUnwrap(i.boardID)))
        case "checklistName":
            return .text(BoardText.checklistName(rocket: try XCTUnwrap(i.rocket), board: i.board,
                                                 others: try XCTUnwrap(i.another)))
        case "setupTitle":
            return .text(BoardText.setupTitle(family: try family(i.family)))
        case "scanRow":
            let row = BoardText.scanRow(name: try XCTUnwrap(i.name), records: try XCTUnwrap(i.records).map {
                BoardText.ScanRecord(name: $0.name, type: try type($0.type), family: try family($0.family),
                                     rocket: $0.rocket)
            })
            let icons: [BLEDeviceType: String] = [.rocket: "board", .baseStation: "baseStation", .unknown: "unknown"]
            return .parts(["icon": icons[row.type], "label": row.label, "rocketLine": row.rocketLine])
        case "moveMessage":
            return .text(BoardText.moveMessage(
                rocket: try XCTUnwrap(i.rocket), owned: try groups(i.owned), family: try family(i.family),
                pyro: try XCTUnwrap(i.pyro).map { ($0.on, $0.mode, $0.value, 0, 0, 0, 0, false, 0, 0) },
                notSent: try notSent(i.notSent),
                connected: try XCTUnwrap(i.connected), canTake: try XCTUnwrap(i.canTake),
                otherBoards: try XCTUnwrap(i.otherBoards),
                calibratedElsewhere: i.calibratedElsewhere ?? false, calibratedIn: i.calibratedIn,
                units: try XCTUnwrap(UnitSystem(rawValue: try XCTUnwrap(i.units)))))
        case "moveTitle":
            return .text(BoardText.moveTitle(board: try XCTUnwrap(i.board), rocket: try XCTUnwrap(i.rocket)))
        case "alreadyIn":
            return .text(BoardText.alreadyIn(board: try XCTUnwrap(i.board)))
        case "pyroQuestion":
            let rocket = try XCTUnwrap(i.rocket)
            let rows = BoardText.pyroQuestionRows(
                onBoard: try XCTUnwrap(i.onBoard).map(\.config), ofRocket: try XCTUnwrap(i.ofRocket).map(\.config),
                units: try XCTUnwrap(UnitSystem(rawValue: try XCTUnwrap(i.units))))
            return .parts([
                "title": BoardText.pyroQuestionTitle(board: try XCTUnwrap(i.board)),
                "message": BoardText.pyroQuestionMessage(rocket: rocket),
                "send": BoardText.pyroSendRockets(rocket: rocket), "keep": BoardText.pyroKeepBoards,
                "keepNote": BoardText.pyroKeepNote(rocket: rocket), "same": BoardText.pyroOnBoth("Off"),
                "rows": rows.map { "\($0.channel): \($0.onBoard) | \($0.ofRocket)" + ($0.differs ? " *" : "") }
                    .joined(separator: "\n"),
            ])
        case "unassignTitle":
            return .text(BoardText.unassignTitle(board: try XCTUnwrap(i.board), rocket: try XCTUnwrap(i.rocket)))
        case "unassignMessage":
            return .text(BoardText.unassignMessage(rocket: try XCTUnwrap(i.rocket)))
        case "forgetMessage":
            return .text(BoardText.forgetMessage(rocket: i.rocket))
        case "lastIn":
            return .text(BoardText.lastIn(rocket: try XCTUnwrap(i.rocket)))
        case "erased":
            return .text(BoardText.erased(rocket: i.rocket))
        case "scanListNote":
            return .text(BoardText.scanListNote)
        case "leftRocket":
            return .text(BoardText.leftRocket(board: try XCTUnwrap(i.board), rocket: try XCTUnwrap(i.rocket)))
        case "rocketCaption":
            return .text(BoardText.rocketCaption(rocket: i.rocket))
        case "waitingToSend":
            return .text(BoardText.waitingToSend(try groups(i.gs), notSent: try notSent(i.notSent)))
        case "settingsCaption":
            return .text(BoardText.settingsCaption(owned: try groups(i.owned), edition: try edition(i.edition),
                                                   families: try XCTUnwrap(i.families).map(family)))
        case "settingsNote":
            return .text(BoardText.settingsNote(boards: try XCTUnwrap(i.boards).map {
                BoardText.RocketBoard(name: $0.name, connected: $0.connected, synced: $0.synced ?? $0.connected,
                                      canTake: $0.canTake)
            }))
        case "notSetNote":
            return .text(BoardText.notSetNote(owned: try groups(i.owned), edition: try edition(i.edition),
                                              families: try XCTUnwrap(i.families).map(family)))
        case "boardWaiting":
            return .text(BoardText.boardWaiting(board: try XCTUnwrap(i.board), try groups(i.gs)))
        case "boardsWaiting":
            let lines = BoardText.boardsWaiting(
                try XCTUnwrap(i.owed).map { BoardText.Owed(board: $0.board, groups: try groups($0.gs)) },
                notSent: try notSent(i.notSent))
            return .text(lines.isEmpty ? nil : lines.joined(separator: "\n"))
        case "savedNote":
            return .text(BoardText.savedNote(rocket: try XCTUnwrap(i.rocket), others: try XCTUnwrap(i.others),
                                             othersConnected: i.othersConnected ?? []))
        case "notSynced":
            return .text(BoardText.notSynced(board: try XCTUnwrap(i.board)))
        case "card":
            let card = BoardText.card(identified: try XCTUnwrap(i.identified), board: try XCTUnwrap(i.board),
                                      hardwareID: try XCTUnwrap(i.hardwareID), family: try family(i.family),
                                      rocket: i.rocket)
            return .parts(["rocket": card.rocket, "hint": card.hint, "board": card.board])
        default:
            throw Unknown(what: fn)
        }
    }

    private struct Unknown: Error { let what: String }

    private func family(_ name: String?) throws -> BoardFamily? {
        switch name {
        case nil: return nil
        case "beetle": return .beetle
        case "mantis": return .mantis
        case let other?: throw Unknown(what: other)
        }
    }

    private func type(_ name: String) throws -> BLEDeviceType {
        switch name {
        case "flightComputer": return .rocket
        case "baseStation": return .baseStation
        case "unknown": return .unknown
        default: throw Unknown(what: name)
        }
    }

    private func edition(_ name: String?) throws -> AppEdition {
        switch name {
        case "dev": return .dev
        case "store": return .store
        default: throw Unknown(what: name ?? "no edition")
        }
    }

    private func groups(_ raw: [String]?) throws -> Set<ConfigGroup> {
        Set(try XCTUnwrap(raw).map { name in try XCTUnwrap(ConfigGroup(rawValue: name), name) })
    }

    /// None where a case leaves them out.
    private func notSent(_ given: [Input.NotSent]?) throws -> [SettingsLimits.NotSent] {
        try (given ?? []).map {
            SettingsLimits.NotSent(group: try XCTUnwrap(ConfigGroup(rawValue: $0.group), $0.group), why: $0.why)
        }
    }
}

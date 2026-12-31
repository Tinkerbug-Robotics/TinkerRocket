//
//  RestoredFlight.swift
//  TinkerRocketApp
//
//  A board that switched its flight computer on by itself because the last
//  flight never ended cleanly, and the flight it took up again (#2157 T03-S8).
//  Over Bluetooth only: the board says neither over the radio, and takes the
//  command that ends such a flight from nearby alone.
//
//  Android twin: RestoredFlight.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
//

import Foundation

nonisolated enum RestoredFlight {

    /// The command, and the marker of its answer.
    static let command: UInt8 = 69
    static let answerMarker: UInt8 = 0xCF

    // MARK: - On the ground

    /// As a reason of the verdict (`PadVerdict`), and elsewhere as a line of
    /// the Attention list (`PadNotes`).
    static let short = "switched itself on"
    static let why = "The flight computer switched itself on, because the last flight did not end cleanly."
    static let fix = "Press Power Off, then Power On, before you fly."

    // MARK: - The flight goes on

    /// The card over the others while the board flies a flight it took up
    /// again, nil otherwise.
    static func cardText(_ t: TelemetryData, relayed: Bool) -> String? {
        guard !relayed, t.restoredFlight else { return nil }
        return (t.selfPowered ? why : "The flight computer restarted during the flight.")
            + " It takes the rocket to be still in flight. On the ground? Keep clear of the charges and do not move the rocket."
    }

    static let button = "End Restored Flight"
    static let askTitle = "End the restored flight?"
    static let askText = "Only with the rocket on the ground. The flight computer first checks that it lies still."
    static let confirm = "End Flight"

    /// What came of the button.
    enum Answer: Equatable {
        case asked
        /// The board's own word, by its number (docs/architecture/protocols.md).
        case board(UInt8)
        case silent

        /// Whether more is to come: the board passes the order on (0), and the
        /// flight computer has 5 s to do it.
        var isOpen: Bool { self == .asked || self == .board(0) }
    }

    /// The board answers within 5 s of passing it on.
    static let waitSec: TimeInterval = 8

    /// Under the button; nil once the flight has ended.
    static func line(_ answer: Answer) -> RelayOrder.Line? {
        switch answer {
        case .asked, .board(0): return .init(text: "Asking the flight computer…", level: .neutral)
        case .board(1): return .init(text: "Not ended: the flight computer does not answer. Try again.", level: .caution)
        case .board(2): return .init(text: "Not ended: the board is not in a restored flight now.", level: .caution)
        case .board(3): return nil
        case .board(4):
            return .init(text: "Not ended. The rocket must lie still for 5 seconds first. If it is refused again, the board "
                         + "has seen signs of a flight: keep clear, it ends the flight by itself.", level: .caution)
        case .board(let code): return .init(text: "Not ended (answer \(code)).", level: .caution)
        case .silent: return .init(text: "No answer from the board. Try again.", level: .caution)
        }
    }
}

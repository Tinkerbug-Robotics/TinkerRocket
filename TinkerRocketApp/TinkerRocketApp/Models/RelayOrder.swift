//
//  RelayOrder.swift
//  TinkerRocketApp
//
//  An order to a rocket that went out through a base station, and whether the
//  rocket took it (#2157 T11-S5).  The radio brings no answer to a command, so
//  the answer is what the rocket reports of itself afterwards.
//
//  Android twin: RelayOrder.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/relay_commands.json, words included.
//

import Foundation

nonisolated struct RelayOrder: Equatable {

    enum Kind: String, CaseIterable { case rocketLog, camera, simulation }

    enum Outcome: Equatable {
        case waiting
        case done
        /// The rocket is heard and has not done it.
        case notDone
        case noAnswer
    }

    /// One that is not done yet, or was not done.
    struct Open: Equatable {
        let order: RelayOrder
        var outcome: Outcome = .waiting
        var line: Line? { order.line(outcome) }
    }

    let kind: Kind
    /// What was asked for: running or not.
    let on: Bool
    let rocketID: UInt8
    let sentAt: Date
    /// Between the rocket's frames, ms (`LoraPadPacing.relayGapMs`).
    let gapMs: Int

    /// For how long nothing is said.  A frame can get lost, so it is two of
    /// them, and never so short that the base station's own retries count as
    /// silence.
    static func waitSec(gapMs: Int) -> Double { max(8, Double(2 * gapMs) / 1000 + 3) }

    /// `says`: whether the rocket's last frame has it running.  `heardAt`: when
    /// that frame came.  The base station repeats it for 3 s, so one from right
    /// after the order may be older than the order.
    func outcome(says: Bool, heardAt: Date?, now: Date) -> Outcome {
        if says == on { return .done }
        if now.timeIntervalSince(sentAt) < Self.waitSec(gapMs: gapMs) { return .waiting }
        let since = heardAt.map { $0.timeIntervalSince(sentAt) } ?? 0
        return since >= Double(LoraPadPacing.usualStaleMs) / 1000 ? .notDone : .noAnswer
    }

    /// Whether a frame has what the order is about running.
    static func says(_ kind: Kind, _ t: TelemetryData) -> Bool {
        switch kind {
        case .rocketLog: return t.rocketLoggingActive
        case .camera: return t.camera_recording
        case .simulation: return t.sim_active
        }
    }

    struct Line: Equatable {
        let text: String
        let level: StatusLevel
    }

    /// The simulation banner's title until the rocket says that it runs one.
    static let simSent = "SIM SENT"

    /// Under the order's button; nil once it is done.
    func line(_ outcome: Outcome) -> Line? {
        switch outcome {
        case .done:
            return nil
        case .waiting:
            let paced = LoraPadPacing.isPaced(gapMs: gapMs)
                ? ", which sends every \(LoraPadPacing.gapText(ms: gapMs))" : ""
            return Line(text: "Sent. Waiting for the rocket\(paced).", level: .neutral)
        case .noAnswer:
            if kind != .simulation { return Line(text: "No answer from the rocket. Tap to send again.", level: .caution) }
            return Line(text: on ? "The simulation did not start: no answer from the rocket."
                               : "No answer from the rocket. Press Stop again.", level: .caution)
        case .notDone:
            let done = on ? "started" : "stopped"
            switch kind {
            case .rocketLog:
                return Line(text: "The rocket answers, but its log has not \(done). Tap to send again.", level: .caution)
            case .camera:
                return Line(text: "The rocket answers, but its camera has not \(done). Tap to send again.", level: .caution)
            case .simulation:
                return Line(text: on ? "The simulation did not start: the rocket answers, but has not taken it."
                                   : "The rocket answers, but the simulation still runs. Press Stop again.",
                            level: .caution)
            }
        }
    }
}

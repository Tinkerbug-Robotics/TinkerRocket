//
//  BoardFirmware.swift
//  TinkerRocketApp
//
//  Whether a board's two computers run one firmware.  They do not after an
//  update that stopped half-way, and such a board is not ready to fly: the
//  verdict says so, the Attention list says so where the verdict gives no
//  reasons, and the checklist's settings step stays open (#2157 GAP-U6).
//
//  On any phone (user, 2026-12-29): one that did not run the update sees two
//  different commits and says the same of them.  A board paired from two
//  commits on purpose reads "Not ready" as well.
//
//  Android twin: BoardFirmware.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
//

import Foundation

nonisolated enum BoardFirmware: String, Equatable {
    /// An update this phone started has yet to reach both computers.
    case unfinished
    /// They run different firmware, and this phone started no update of it.
    case differs

    /// - Parameters:
    ///   - held: an update from this phone is running on the board or was
    ///     left unfinished (`ActiveRocketSyncer.settingsHold`).
    ///   - runningOC, runningFC: what the two computers say they run; "" or
    ///     "unknown" while one has not said, and then nobody can tell.
    static func of(held: Bool, runningOC: String, runningFC: String) -> BoardFirmware? {
        if held { return .unfinished }
        return computersDiffer(runningOC: runningOC, runningFC: runningFC) ? .differs : nil
    }

    /// Whether the two computers say they run different commits, whatever an
    /// update from this phone says of the board: false while one has not said.
    /// An unfinished update that has reached one of them and one that has
    /// reached neither are both `unfinished`; only this tells them apart
    /// (`PadNotes.Known.computersDiffer`).
    static func computersDiffer(runningOC: String, runningFC: String) -> Bool {
        // By the commit alone, as the dashboard's "Firmware versions differ" line: a
        // board suffix or a build time does not say which source it is.
        guard let oc = RocketUpdatePlan.commit(of: runningOC),
              let fc = RocketUpdatePlan.commit(of: runningFC) else { return false }
        return oc != fc
    }

    /// The verdict's short form.
    var short: String {
        switch self {
        case .unfinished: return "update not finished"
        case .differs:    return "firmware does not match"
        }
    }

    var why: String {
        switch self {
        case .unfinished:
            return "A firmware update from this phone is not finished, so the board's two computers may not match."
        case .differs:
            return "The board's out computer and flight computer run different firmware, as after an update that"
                + " did not finish."
        }
    }

    var fix: String {
        switch self {
        case .unfinished: return "Finish it in Settings › Firmware."
        case .differs:    return "Update the board in Settings › Firmware."
        }
    }

    /// The whole of it: the Attention list's line, and what the checklist's
    /// settings step says.
    var text: String { why + " " + fix }
}

extension ActiveRocketSyncer {
    /// Whether `device`'s two computers run one firmware; nil while they do,
    /// or one has not said what it runs.
    func firmware(of device: BLEDevice) -> BoardFirmware? {
        BoardFirmware.of(held: settingsHold(device), runningOC: device.firmwareVersion,
                         runningFC: device.fcFirmwareVersion)
    }
}

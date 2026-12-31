//
//  UpdateFailure.swift
//  TinkerRocketApp
//
//  What a failed update of one computer says, and the one-computer update's
//  other words (#2157, GAP-U7 and GAP-U8).  Android twin: UpdateFailure.kt in
//  core/session.  Both are pinned, word for word, by
//  tests_cpp/fixtures/app_behavior/update_failures.json.
//
//  `message` is for the person holding the phone: what the unit runs now, and
//  what to do next.  `detail` is the unit's own word and the byte counts, shown
//  small under it for whoever is asked to help.  Before this the screen printed
//  the detail alone ("Device refused OTA_BEGIN: bad_target"), which says
//  neither.
//
//  The sentences say what THIS unit kept, never "nothing was installed": in an
//  update of the whole board the out computer may already have its new firmware
//  when the flight computer's transfer stops.
//

import Foundation

nonisolated struct UpdateFailure: Equatable {
    let message: String
    let detail: String?

    init(_ message: String, _ detail: String? = nil) {
        self.message = message
        self.detail = detail
    }
}

/// The unit an update is for. It names the unit in every sentence.
nonisolated enum UpdateUnit: String, CaseIterable {
    case outComputer
    case flightComputer
    case baseStation

    var label: String {
        switch self {
        case .outComputer:    return "out computer"
        case .flightComputer: return "flight computer"
        case .baseStation:    return "base station"
        }
    }

    /// What the phone connects to.
    var board: String { self == .baseStation ? "base station" : "board" }

    /// What the phone has to stay next to.
    var near: String { self == .baseStation ? "base station" : "rocket" }

    /// A base station has one computer, so `targetIsFC` is never true for it.
    static func of(targetIsFC: Bool, isBaseStation: Bool) -> UpdateUnit {
        if isBaseStation { return .baseStation }
        return targetIsFC ? .flightComputer : .outComputer
    }
}

nonisolated enum UpdateFailureText {
    private static func the(_ unit: UpdateUnit) -> String { "the \(unit.label)" }
    private static func The(_ unit: UpdateUnit) -> String { "The \(unit.label)" }
    private static func kept(_ unit: UpdateUnit) -> String { "\(The(unit)) keeps the firmware it had." }
    private static func stayNear(_ unit: UpdateUnit) -> String {
        "Keep the phone next to the \(unit.near) and try again."
    }

    /// The flight computer's words arrive through the out computer with `fc_` in front.
    private static func bare(_ err: String?) -> String {
        let e = err ?? ""
        return e.hasPrefix("fc_") ? String(e.dropFirst(3)) : e
    }

    private static func refusal(_ unit: UpdateUnit, _ err: String?) -> UpdateFailure? {
        RocketUpdateText.boardRefusal(err: err, isBaseStation: unit == .baseStation).map { UpdateFailure($0) }
    }

    /// The user stopped it. While the unit was checking the file it may have
    /// finished first, so only its own version settles which it runs.
    static func cancelled(_ unit: UpdateUnit, whileChecking: Bool) -> UpdateFailure {
        UpdateFailure(whileChecking
            ? "Update cancelled, but \(the(unit)) already had the whole file and may still switch "
                + "to it. Look at the firmware version it reports."
            : "Update cancelled. \(kept(unit))")
    }

    static func fileTooSmall(_ unit: UpdateUnit, bytes: Int) -> UpdateFailure {
        UpdateFailure("This file is too small to be firmware. \(kept(unit)) Choose the firmware file again.",
                      "\(bytes) bytes")
    }

    /// The phone could not read the picked file; `error` is the phone's word.
    /// iPhone only: Android has read the bytes before the update starts.
    static func fileUnreadable(_ unit: UpdateUnit, error: String) -> UpdateFailure {
        UpdateFailure("The app could not read this file. \(kept(unit)) Choose the file again.", error)
    }

    /// The file read differently after the transfer than before it. iPhone
    /// only: a file kept in iCloud can be swapped out under a long transfer.
    static func fileChanged(_ unit: UpdateUnit, before: String, after: String) -> UpdateFailure {
        UpdateFailure("The file changed while it was being sent, so the update was stopped. "
                      + "\(kept(unit)) Copy the file onto this phone (not iCloud Drive), then choose it again.",
                      "Hash \(before) before, \(after) after")
    }

    /// The phone was not connected when the update was to start.
    static func notConnected(_ unit: UpdateUnit) -> UpdateFailure {
        UpdateFailure("The phone is not connected to the \(unit.board), so the update did not start. \(kept(unit))")
    }

    /// The unit answered the start with a refusal; `err` is its word.
    static func startRefused(_ unit: UpdateUnit, err: String?) -> UpdateFailure {
        refusal(unit, err) ?? UpdateFailure(
            "\(The(unit)) did not start the update, and keeps the firmware it had. Try again.",
            "Start refused: \(err ?? "unknown")")
    }

    /// The unit did not answer the start in time. The flight computer's own
    /// sentence says when it can answer at all (`OTABeginFailure`).
    static func startNotAnswered(_ unit: UpdateUnit, timeoutS: Int) -> UpdateFailure {
        UpdateFailure(unit == .flightComputer
            ? OTABeginFailure.flightComputer(timeoutS: timeoutS)
            : "\(The(unit)) did not answer within \(timeoutS) s, so the update did not start. "
                + "It keeps the firmware it had. Try again.")
    }

    /// The unit refused a part of the file during the transfer.
    static func transferRefused(_ unit: UpdateUnit, err: String?, took: Int, total: Int) -> UpdateFailure {
        if let r = refusal(unit, err) { return r }
        let detail = "Transfer refused: \(err ?? "unknown"), \(took) of \(total) B taken"
        if bare(err) == wrongFileWord { return wrongFile(unit, detail) }
        return UpdateFailure("The transfer stopped part-way. \(kept(unit)) \(stayNear(unit))", detail)
    }

    /// The phone lost the unit during the transfer.
    static func linkLost(_ unit: UpdateUnit, sent: Int, total: Int) -> UpdateFailure {
        UpdateFailure("The phone lost its connection during the transfer. \(kept(unit)) \(stayNear(unit))",
                      "Connection lost at \(sent) of \(total) B")
    }

    /// The phone's own write failed; `error` is the phone's word, when it gives one.
    static func writeFailed(_ unit: UpdateUnit, sent: Int, total: Int, error: String? = nil) -> UpdateFailure {
        UpdateFailure("The phone could not send part of the file. \(kept(unit)) \(stayNear(unit))",
                      "Write failed at \(sent) of \(total) B" + (error.map { ": \($0)" } ?? ""))
    }

    /// The unit took the file and then refused it.
    static func checkFailed(_ unit: UpdateUnit, err: String?, took: Int, total: Int) -> UpdateFailure {
        if let r = refusal(unit, err) { return r }
        let detail = "Check failed: \(err ?? "unknown"), \(took) of \(total) B taken"
        switch bare(err) {
        case wrongFileWord:
            return wrongFile(unit, detail)
        case "sha_mismatch", "size_mismatch":
            return UpdateFailure("The file did not arrive whole, so \(the(unit)) discarded it and keeps the "
                                 + "firmware it had. \(stayNear(unit))", detail)
        default:
            return UpdateFailure(
                "\(The(unit)) could not finish the update, and keeps the firmware it had. Try again.", detail)
        }
    }

    /// The unit said it was checking the file and then said nothing more.
    static func checkStalled(_ unit: UpdateUnit, timeoutS: Int) -> UpdateFailure {
        UpdateFailure("\(The(unit)) began checking the file and then stopped answering for \(timeoutS) s. "
                      + "Leave it on, and look at the firmware version it reports: if it is still the "
                      + "old one, try again.")
    }

    /// The unit never said it had the file.
    static func checkSilent(_ unit: UpdateUnit, timeoutS: Int) -> UpdateFailure {
        UpdateFailure("\(The(unit)) did not confirm the file within \(timeoutS) s. Look at the firmware "
                      + "version it reports: if it is still the old one, try again.")
    }

    /// The unit took the update and restarted, and the phone did not find it
    /// again. Never the flight computer: the phone's link is to the out
    /// computer, which stays up.
    static func notBack(_ unit: UpdateUnit, timeoutS: Int) -> UpdateFailure {
        UpdateFailure("\(The(unit)) took the update and restarted, but the phone did not find it again "
                      + "within \(timeoutS) s. Once it is connected again, check the firmware version it "
                      + "reports. If the \(unit.board) does not show up, "
                      + (unit == .baseStation ? "switch it off and on again."
                                              : "disconnect the battery, wait 10 seconds, and connect it again."))
    }

    /// How an update of the whole board reports a computer that failed: the
    /// computer first, since some sentences name only the phone or the file.
    static func inBoardUpdate(computer: String, _ failure: UpdateFailure) -> String {
        "Updating the \(computer) stopped. \(failure.message)" + (failure.detail.map { " (\($0))" } ?? "")
    }

    private static func wrongFile(_ unit: UpdateUnit, _ detail: String) -> UpdateFailure {
        UpdateFailure("\(The(unit)) refused this file: it is firmware for something else. It keeps the "
                      + "firmware it had. Choose the file made for it.", detail)
    }

    private static let wrongFileWord = "image_identity_mismatch"
}

/// What the one-computer update says while it runs and when it ends, and what
/// its button reads (#2157, GAP-U7 and GAP-U8). Before this the two apps had
/// different buttons after a run, different advice about keeping the phone
/// near, and lines such as "Verifying SHA on device…".
nonisolated enum UpdateScreenText {
    private static func The(_ unit: UpdateUnit) -> String { "The \(unit.label)" }

    static let reading = "Reading the file…"
    static let sending = "Sending the file…"

    static func checking(_ unit: UpdateUnit) -> String { "\(The(unit)) is checking the file…" }

    /// The unit restarts into the new firmware. Only the phone's own link
    /// drops: the flight computer restarts behind the out computer, which
    /// stays up.
    static func restarting(_ unit: UpdateUnit, reconnectS: Int) -> String {
        unit == .flightComputer
            ? "The flight computer is restarting. Waiting for it to report its firmware version…"
            : "\(The(unit)) is restarting. Waiting up to \(reconnectS) s for it to connect again…"
    }

    static let updated = "Updated"
    static let wentBackTitle = "Not Updated"
    static let notReportedTitle = "Version Not Reported"
    static let failed = "Update Failed"

    /// The row labels under `updated`.
    static let previous = "Previous"
    static let nowRunning = "Now Running"

    static func wentBack(_ unit: UpdateUnit, version: String) -> String {
        "\(The(unit)) is back on the firmware it had (\(version)): the new firmware did not "
            + "start. If that happens again, this file is the problem. Choose a file to try again."
    }

    static func notReported(_ unit: UpdateUnit) -> String {
        "\(The(unit)) took the whole file and restarted, but has not reported which firmware "
            + "it runs, so the update cannot be confirmed."
    }

    /// Shown until the run has ended.
    static func keepNear(_ unit: UpdateUnit) -> String {
        "Keep the phone next to the \(unit.near) and this app open until the update finishes. "
            + "If the new firmware does not start, the \(unit.label) goes back to the firmware it had."
    }

    /// The button that starts the update. After a failure it starts the same
    /// file again; after a run that reached the unit it is off, and choosing
    /// a file is the way to the next one.
    static func flash(failed: Bool, targetIsFC: Bool, name: String) -> String {
        if failed { return "Try again" }
        return targetIsFC ? "Flash Flight Computer" : "Flash \(name)"
    }

    /// The Device box: which firmware a row is, and what it reads before the
    /// unit has said.
    static func firmwareLabel(_ unit: UpdateUnit) -> String {
        switch unit {
        case .outComputer:    return "Out Computer"
        case .flightComputer: return "Flight Computer"
        case .baseStation:    return "Firmware"
        }
    }

    static let versionNotReported = "Not Reported"
}

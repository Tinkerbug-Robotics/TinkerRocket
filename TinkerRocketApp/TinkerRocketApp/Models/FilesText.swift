//
//  FilesText.swift
//  TinkerRocketApp
//
//  The words of the Flights / LoRa Logs screen (#2157, T08-S1 to T08-S5).
//  Android twin: FilesText.kt. Both suites run
//  tests_cpp/fixtures/app_behavior/files_text.json.
//

import Combine
import Foundation

/// Why a download did not end with a saved file.
nonisolated enum DownloadFailure: String, CaseIterable {
    /// The Bluetooth connection dropped while the file came.
    case dropped
    /// The board ended it itself: flight computer off, in flight, or a read error.
    case stopped
    /// Pieces are missing, or it went quiet.
    case incomplete
    /// Nothing came at all.
    case noAnswer
    /// The board was still sending an earlier file.
    case busy
    /// The request did not get to the board.
    case notConnected
    /// It arrived, and this phone could not store it.
    case phone
}

nonisolated enum FilesText {

    // MARK: The list

    /// What stands where the list of flights would be.
    enum EmptyState: String { case checking, off, empty }

    /// A rocket's flights can only be listed while its flight computer is on.
    /// `railOn` is always false on a rocket heard through a base station, so a
    /// base station's own list never counts as off.
    static func emptyState(baseStation: Bool, hasReceivedTelemetry: Bool, railOn: Bool) -> EmptyState {
        if baseStation { return .empty }
        if !hasReceivedTelemetry { return .checking }
        return railOn ? .empty : .off
    }

    static func emptyTitle(_ state: EmptyState, baseStation: Bool) -> String {
        switch state {
        case .checking: return "Checking the board…"
        case .off: return "The flight computer is off"
        case .empty: return baseStation ? "No LoRa logs found" : "No flights found"
        }
    }

    static func emptyText(_ state: EmptyState) -> String? {
        switch state {
        case .checking: return nil
        case .off:
            return "Flights can be listed and downloaded only while it is on. Disconnect any unfired charges, "
                + "then tap Power On on the dashboard. The list then appears here."
        case .empty: return "Tap Refresh to load files."
        }
    }

    // MARK: A failed download

    /// What happened, whether anything was saved, and what to do. The rest is
    /// the newest telemetry: it says why the board stopped the transfer.
    static func failure(_ reason: DownloadFailure, baseStation: Bool, hasReceivedTelemetry: Bool,
                        railOn: Bool, state: String) -> String {
        let board = baseStation ? "base station" : "board"
        switch reason {
        case .dropped:
            return "The Bluetooth connection dropped. Nothing was saved. "
                + "Reconnect, stay within a few steps of the \(board), and download again."
        case .stopped:
            if baseStation {
                return "The base station stopped the transfer. Nothing was saved. Download again. "
                    + "If it stops again, switch the base station off and on first."
            }
            if hasReceivedTelemetry && !railOn {
                return "The flight computer is off, so the board can't send flights. Nothing was saved. "
                    + "Disconnect any unfired charges, tap Power On on the dashboard, then download again."
            }
            if hasReceivedTelemetry && state == "INFLIGHT" {
                return "The rocket is in flight. Nothing was saved. Download again after it has landed."
            }
            return "The board stopped the transfer. Nothing was saved. Download again. "
                + "If it stops again, restart the flight computer first."
        case .incomplete:
            return "Part of the file did not arrive. Nothing was saved. "
                + "Stay close, keep the app open, and download again."
        case .noAnswer:
            return "The \(board) did not answer. Nothing was saved. "
                + "Check that it is still connected, then download again."
        case .busy:
            return "The \(board) is still sending the last file. Wait until it is done, then download again."
        case .notConnected:
            return "Not connected to the \(board). Reconnect, then download again."
        case .phone:
            return "This phone could not save the file. Free up some space on it, then download again."
        }
    }

    // MARK: Deleting from the board

    /// Under the question whether to delete. `saved`: for each flight, whether
    /// this phone has it; one that the app cannot tell counts as not saved.
    /// `title` is that of the flight when there is only one.
    static func delete(title: String, saved: [Bool], baseStation: Bool) -> String {
        let board = baseStation ? "base station" : "board"
        let noun = baseStation ? "logs" : "flights"
        let n = saved.count
        let missing = saved.filter { !$0 }.count
        if n == 1 {
            return "Removes \"\(title)\" from the \(board). "
                + (missing == 0 ? "A copy is saved on this phone. This can't be undone."
                                : "It is not saved on this phone, so it will be gone for good.")
        }
        let copies: String
        switch missing {
        case 0: copies = (n == 2 ? "Both" : "All \(n)") + " are saved on this phone. This can't be undone."
        case n: copies = "None of them is saved on this phone, so they will be gone for good."
        case 1: copies = "1 is not saved on this phone and will be gone for good."
        default: copies = "\(missing) are not saved on this phone and will be gone for good."
        }
        return "Removes \(n) \(noun) from the \(board). " + copies
    }

    // MARK: Size and time

    /// "820 KB", "12.6 MB": 1024-based, as the boards' own storage is.
    static func size(_ bytes: Int) -> String {
        inKB(bytes) ? "\(kb(bytes)) KB" : "\(mb(bytes)) MB"
    }

    private static func kb(_ bytes: Int) -> Int { Int((Double(bytes) / 1024 + 0.5).rounded(.down)) }
    private static func mb(_ bytes: Int) -> String {
        String(format: "%.1f", locale: Locale(identifier: "en_US_POSIX"), Double(bytes) / 1_048_576)
    }
    private static func inKB(_ bytes: Int) -> Bool { kb(bytes) < 1024 }

    /// What a board sends over Bluetooth in a second, before it is measured.
    private static let nominalBytesPerSecond = 30_000.0

    /// How long a download of so many bytes takes; nil for a size the board
    /// did not give.
    static func estimate(_ bytes: Int) -> String? {
        bytes <= 0 ? nil : duration(Double(bytes) / nominalBytesPerSecond)
    }

    private static func duration(_ seconds: Double) -> String {
        seconds < 60 ? "under a minute" : "about \(Int((seconds / 60 + 0.5).rounded(.down))) min"
    }

    /// "4.2 of 12.6 MB · about 4 min left". `total` 0: the board gave no size.
    static func progress(received: Int, total: Int, secondsLeft: Double?) -> String {
        if total <= 0 { return size(received) }
        // A log can grow while it is sent.
        let got = min(received, total)
        let sizes = inKB(total) ? "\(kb(got)) of \(kb(total)) KB" : "\(mb(got)) of \(mb(total)) MB"
        guard let secondsLeft else { return sizes }
        return "\(sizes) · \(duration(secondsLeft)) left"
    }

    /// The way from the board's files to the phone's, which work without one.
    static let savedOnPhone = "Flights Saved on This Phone"

    /// Whose files these are: with a rocket and a base station both connected,
    /// either one's screen may be open.
    static func on(_ unitName: String) -> String? {
        unitName.isEmpty ? nil : "On \(unitName)"
    }

    /// That a download cannot be stopped, before one is started and while one runs.
    static func cannotStop(baseStation: Bool, started: Bool) -> String {
        if !started { return "A download can't be stopped once it has started." }
        if baseStation { return "Stay close and keep the app open. A download can't be stopped." }
        return "Stay close and keep the app open. A download can't be stopped, and the board takes "
            + "no commands until it is done, Power Off included."
    }

    // MARK: The storage card

    static let storageRule =
        "The board keeps your most recent flights. If it needs room for the next one, it deletes "
        + "the oldest when it gets ready to fly. Download the flights you want to keep."

    static let storageDeleted =
        "The board deleted its oldest flights to make room. Any that were not downloaded are gone."
}

/// How fast a file comes, by its last ten seconds.
nonisolated struct TransferRate {
    private var samples: [(at: TimeInterval, received: Int)] = []
    private var start: TimeInterval = 0

    private static let window: TimeInterval = 10
    private static let settle: TimeInterval = 5

    /// `received` bytes are here at `seconds`, on any clock that only goes
    /// forward.
    mutating func note(_ seconds: TimeInterval, received: Int) {
        // Another file, or the same one again.
        if let last = samples.last, last.received > received || last.at > seconds { samples = [] }
        if samples.isEmpty { start = seconds }
        samples.append((seconds, received))
        while samples.count > 2, samples[1].at <= seconds - Self.window { samples.removeFirst() }
    }

    /// Seconds until `total` bytes are here; nil while that cannot be said.
    func secondsLeft(total: Int) -> Double? {
        guard let first = samples.first, let last = samples.last,
              last.at - start >= Self.settle, last.received > first.received, last.received < total
        else { return nil }
        return Double(total - last.received) * (last.at - first.at) / Double(last.received - first.received)
    }
}

/// The downloads that failed since the app started, by the name the flight is
/// cached under on this phone. Kept apart from the board's own object: a
/// dropped connection ends that, and the reason has to be there after the
/// flyer has reconnected. Gone when the flight is downloaded or tried again.
@MainActor
final class DownloadFailures: ObservableObject {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    static let shared = DownloadFailures()

    @Published private(set) var reasons: [String: DownloadFailure] = [:]

    func note(_ reason: DownloadFailure?, of cachedName: String) {
        if reasons[cachedName] != reason { reasons[cachedName] = reason }
    }
}

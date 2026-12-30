//
//  JointDownload.swift
//  TinkerRocketApp
//
//  One download for both logs of a flight (#2210). With a rocket and a base
//  station both connected, Download on a rocket's flight first gets the base
//  station's log of it (seconds), then the flight (minutes). Android twin:
//  JointDownload.kt. Both suites run
//  tests_cpp/fixtures/app_behavior/joint_download.json.
//

import Combine
import Foundation

nonisolated enum JointDownload {

    // MARK: Which log

    /// Which log of a base station's list to get with a rocket's flight.
    enum Pick: Equatable {
        case log(String)
        /// Nothing on this page is old enough, and another page follows.
        case nextPage
        /// The base station has none from the time of this flight.
        case noLog
        /// The flight's name has no time: the rocket's clock was never set.
        case cannotTell
    }

    /// The two clocks are each set by a phone, not always the same one.
    static let clockSlackS = FlightPairing.clockSlackS

    /// A base station starts its log when it first hears a rocket that has not
    /// landed, which can be hours before the launch.
    static let lookBackS: TimeInterval = 12 * 3600

    /// A rocket names its flight at the landing and a base station its log at
    /// the start, so the log is the newest one begun before the flight ended.
    /// `logs`: one page of the base station's list, which is newest first.
    /// Whether the log really is of this flight is FlightPairing's to decide,
    /// once both are on the phone.
    static func pick(flight: String, logs: [String], more: Bool) -> Pick {
        guard let ended = time(inName: flight) else { return .cannotTell }
        var newest: (name: String, began: TimeInterval)?
        var olderSeen = false
        for log in logs where log.hasPrefix("lora_") && log.hasSuffix(".bin") {
            guard let began = time(inName: log) else { continue }
            if began > ended + clockSlackS { continue }
            if began < ended - lookBackS {
                olderSeen = true
            } else if newest.map({ began > $0.began }) ?? true {
                newest = (log, began)
            }
        }
        if let newest { return .log(newest.name) }
        // A log from before the flight's time: the next page is older still.
        return more && !olderSeen && !logs.isEmpty ? .nextPage : .noLog
    }

    /// The time in "flight_20261230_101500.bin" or "lora_20261230_101000.bin",
    /// in seconds since 1970; nil for a name without one. Both boards write UTC.
    static func time(inName name: String) -> TimeInterval? {
        let rest: Substring
        if name.hasPrefix("flight_") {
            rest = name.dropFirst(7)
        } else if name.hasPrefix("lora_") {
            rest = name.dropFirst(5)
        } else {
            return nil
        }
        let c = Array(rest.utf8)
        guard c.count >= 15, c[8] == UInt8(ascii: "_") else { return nil }
        // A longer run of digits is a number, not a time.
        if c.count > 15, (UInt8(ascii: "0")...UInt8(ascii: "9")).contains(c[15]) { return nil }
        func number(_ from: Int, _ count: Int) -> Int? {
            var n = 0
            for byte in c[from..<from + count] {
                guard (UInt8(ascii: "0")...UInt8(ascii: "9")).contains(byte) else { return nil }
                n = n * 10 + Int(byte - UInt8(ascii: "0"))
            }
            return n
        }
        guard let year = number(0, 4), let month = number(4, 2), let day = number(6, 2),
              let hour = number(9, 2), let minute = number(11, 2), let second = number(13, 2),
              hour < 24, minute < 60, second < 60 else { return nil }
        let parts = DateComponents(calendar: utc, timeZone: utc.timeZone, year: year, month: month, day: day,
                                   hour: hour, minute: minute, second: second)
        guard parts.isValidDate else { return nil }
        return parts.date?.timeIntervalSince1970
    }

    private static let utc: Calendar = {
        var calendar = Calendar(identifier: .gregorian)
        calendar.timeZone = TimeZone(identifier: "UTC")!
        return calendar
    }()

    // MARK: What came of it

    enum Outcome: String, CaseIterable {
        /// The log is on this phone now.
        case downloaded
        /// It was here already.
        case saved
        case noLog
        case cannotTell
        /// The base station did not answer, or the log did not arrive whole.
        case failed
    }

    // MARK: The words

    /// Under a rocket's list while a base station is connected too.
    static let before =
        "The base station is connected too, so a download gets its log of the flight first, then the "
        + "flight. Keep the phone near the rocket and the base station until both are saved. "
        + "A download can't be stopped once it has started."

    /// While the base station's log comes.
    static let getting =
        "Getting the base station's log of this flight first. Keep the phone near the rocket and the base station."

    /// Under the flight afterwards; nil when there is nothing to say.
    static func text(_ outcome: Outcome) -> String? {
        switch outcome {
        case .downloaded, .saved:
            return nil
        case .noLog:
            return "The base station has no log from the time of this flight."
        case .cannotTell:
            return "This flight has no time in its name, so the app can't tell which of the base station's "
                + "logs is of it. Download that log from the base station's LoRa Logs."
        case .failed:
            return "The base station's log of this flight was not downloaded. Download it from the base "
                + "station's LoRa Logs: the app then puts the two together."
        }
    }
}

/// Gets the base station's log of a rocket's flight (#2210): asks the base
/// station for its list a page at a time until JointDownload has picked a log
/// or knows there is none, then downloads it. One flight at a time. Whatever
/// comes of it, `then` runs once, and the flight is downloaded after it.
final class BaseLogFetch: ObservableObject {
    // The swiftlang/swift#87316 workaround, see BLEFleet.
    nonisolated deinit {}

    /// The rocket's file whose base station log is on its way.
    @Published private(set) var flight: String?
    /// What came of it, by the rocket's file.
    @Published private(set) var outcomes: [String: JointDownload.Outcome] = [:]

    /// A base station answers a list in under a second.
    var answerWithin: TimeInterval = 5
    /// The log is nearly always on the first page.
    static let maxPages = 8

    private var watch: AnyCancellable?
    private var timeout: DispatchWorkItem?
    private var page = 0
    private weak var base: BLEDevice?
    private var then: (() -> Void)?

    var isBusy: Bool { flight != nil }

    func get(for flight: String, from base: BLEDevice, cache: FileCache = .shared, then: @escaping () -> Void) {
        guard !isBusy else { return }
        outcomes[flight] = nil
        self.flight = flight
        self.base = base
        self.then = then
        page = 0
        guard JointDownload.time(inName: flight) != nil else { return finish(.cannotTell) }
        guard base.isConnected, !base.isBusyWithFile else { return finish(.failed) }
        // `files` is set before the rest of the page is taken in, so the page
        // is looked at a turn later.
        watch = base.$files.dropFirst().receive(on: DispatchQueue.main).sink { [weak self] files in
            self?.listed(files.map(\.name), cache: cache)
        }
        ask()
    }

    private func ask() {
        timeout?.cancel()
        let work = DispatchWorkItem { [weak self] in self?.finish(.failed) }
        timeout = work
        DispatchQueue.main.asyncAfter(deadline: .now() + answerWithin, execute: work)
        base?.requestFileList(page: UInt8(clamping: page))
    }

    private func listed(_ logs: [String], cache: FileCache) {
        guard let flight, let base else { return finish(.failed) }
        let more = base.hasMoreFiles && page + 1 < Self.maxPages
        switch JointDownload.pick(flight: flight, logs: logs, more: more) {
        case .log(let log):
            stopWatching()
            if base.getDownloadState(for: log) == .completed { return finish(.saved) }
            base.downloadAndCacheFlight(log, cache: cache) { [weak self] ok in
                self?.finish(ok ? .downloaded : .failed)
            }
        case .nextPage:
            page += 1
            ask()
        case .noLog:
            finish(.noLog)
        case .cannotTell:
            finish(.cannotTell)
        }
    }

    private func stopWatching() {
        watch = nil
        timeout?.cancel()
        timeout = nil
    }

    private func finish(_ outcome: JointDownload.Outcome) {
        guard let flight else { return }
        stopWatching()
        // The base station's own screen starts at its first page.
        if page != 0, let base, base.isConnected, !base.isBusyWithFile { base.requestFileList(page: 0) }
        outcomes[flight] = outcome
        self.flight = nil
        let then = self.then
        self.then = nil
        then?()
    }
}

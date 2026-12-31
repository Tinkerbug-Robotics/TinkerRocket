//
//  BaseStationLine.swift
//  TinkerRocketApp
//
//  What the base station's line says of the base station itself: its battery,
//  its own log, and under the line in words what is wrong with either (#2157,
//  T11-S6).  Listed only: none of it changes a rocket's verdict (owner,
//  2026-12-28), and the voice does not say it (owner, 2026-12-29).
//
//  Android twin: BaseStationLine.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/base_station_line.json, words included.
//

import Foundation

/// The base station's battery over its frames, whichever rocket they carry. The
/// percentage is worked out from the voltage on a flat stretch of its curve, so
/// a level comes only with the second frame in a row and goes well above where
/// it came. The two levels are a start: no cell has been run down against them.
struct BaseBatteryWatch: Equatable {
    static let lowAt = 20
    static let nearlyEmptyAt = 10
    static let clearsAt = 30
    /// More than this into the cell is charging, not a meter's noise.
    static let chargingMa: Float = 10

    private struct Grade: Equatable {
        /// 0 fine, 1 low, 2 nearly empty.
        var value = 0
        /// What the last frame alone would say.
        var seen = 0

        mutating func note(_ percent: Int) {
            guard percent < BaseBatteryWatch.clearsAt else { self = Grade(); return }
            let now = percent <= BaseBatteryWatch.nearlyEmptyAt ? 2 : percent <= BaseBatteryWatch.lowAt ? 1 : 0
            if value == 2 && percent >= BaseBatteryWatch.lowAt { value = 1 }
            value = max(value, min(now, seen))
            seen = now
        }
    }

    /// The newest reading, as the screens show it.
    private(set) var percent: Int?
    private var warning = Grade()
    /// The first frame of all counts at once: no green before the red.
    private var fill = Grade(seen: 2)

    /// For the warnings: none while it charges.
    var level: StatusLevel { [.neutral, .caution, .stop][warning.value] }

    /// For the Battery card: how full the cell is, charging or not.
    var color: StatusLevel { percent == nil ? .neutral : [.ok, .caution, .stop][fill.value] }

    /// One more frame.
    /// - Parameter trimmed: the base station left values out to fit the link, so
    ///   what it said last stands; from any other, no reading is no gauge.
    mutating func note(soc: Float?, currentMa: Float?, trimmed: Bool = false) {
        guard let soc, soc.isFinite else {
            if !trimmed { self = BaseBatteryWatch() }
            return
        }
        // Whole and rounded down, as shown: orange begins where "20%" does.
        let percent = Int(min(100, max(0, soc)))
        self.percent = percent
        fill.note(percent)
        if (currentMa ?? 0) > Self.chargingMa { warning = Grade() } else { warning.note(percent) }
    }
}

struct BaseStationLine: Equatable {
    struct Note: Equatable {
        let level: StatusLevel
        let text: String
    }

    let battery: PinnedRow.Slot
    let log: PinnedRow.Slot
    /// Under the line, the worst first.
    let notes: [Note]

    /// - Parameter storage: nil while the base station has not said.
    static func of(_ battery: BaseBatteryWatch, logs: Bool, closesInSec: Int?,
                   storage: BaseStationStorageStats?) -> BaseStationLine {
        var notes: [Note] = []
        let percent = battery.percent.map { "\($0)%" } ?? "—"
        if battery.level == .stop {
            notes.append(Note(level: .stop, text: "Base station battery nearly empty, \(percent). "
                + "The radio link ends when it runs out: plug in USB power."))
        }
        if let storage {
            if !storage.mounted {
                notes.append(Note(level: .caution, text: notMounted))
            } else if storage.fallback {
                notes.append(Note(level: .caution, text: fallback))
            }
        }
        if battery.level == .caution {
            notes.append(Note(level: .caution, text: "Base station battery low, \(percent). "
                + "Charge it or plug in USB power."))
        }
        return BaseStationLine(battery: .init(percent, battery.level),
                               log: log(logs: logs, closesInSec: closesInSec, storage: storage), notes: notes)
    }

    /// It opens its log by itself when it hears a rocket, and closes it after
    /// five minutes without one. Only the last of them is counted down here.
    private static func log(logs: Bool, closesInSec: Int?, storage: BaseStationStorageStats?) -> PinnedRow.Slot {
        if storage?.mounted == false { return .init("Won't Record", .caution) }
        guard logs else { return .init("Log Off") }
        guard let left = closesInSec, left <= 60 else { return .init("Log On") }
        return .init(String(format: "Log Ends %d:%02d", left / 60, left % 60), .caution)
    }

    /// The Files page says both too.
    static let notMounted = "The base station's storage is not working, so it records nothing. Restart the base station."
    static let fallback = "The base station's main storage is not working. Its log has about 2 MB instead of 512 MB. "
        + "Restart the base station before you fly."
}

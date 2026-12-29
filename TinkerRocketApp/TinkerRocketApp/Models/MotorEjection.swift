import Foundation

/// A motor's own ejection charge, found in the accelerometer: no flight
/// computer fires it, so nothing in the log flags it. By the flight report's
/// rule (Data_Analysis/flight_report/events.py: _burnout, _ascent_clear,
/// _charge), so that the apps and the report cut the same pressure pulse out of
/// the altitude (BaroApogee). Android's MotorEjection.kt is its twin.
///
/// One thing differs. Where the log lost the launch flag's first records, the
/// report takes the launch from the flight computer's own count; here it is the
/// first flag. Both only say where to look for the thrust.
nonisolated enum MotorEjection {
    /// One IMU sample, in g.
    struct Sample {
        let t: Int64
        /// Toward the nose, by the low-g part.
        let along: Double
        /// The whole acceleration, by the part that didn't saturate.
        let total: Double
    }

    /// _IGNITION_G, looked for from _LAUNCH_SEARCH_BEFORE_S before the launch
    /// flag to _LAUNCH_SEARCH_AFTER_S after it.
    static let ignitionG = 2.0
    static let searchBeforeUs: Int64 = 3_000_000
    static let searchAfterUs: Int64 = 1_000_000
    /// _COAST_HOLD_S: the thrust has ended once the air holds the rocket back
    /// for this long.
    static let coastHoldUs: Int64 = 50_000
    /// _EJECT_MIN_G and _EJECT_MIN_RATIO: a charge is over both, the second
    /// against the median of the coast before it.
    static let minG = 4.0
    static let minRatio = 8.0
    /// _EJECT_PEAK_S: a charge is dated at the largest sample this soon after.
    static let peakUs: Int64 = 50_000
    /// _EJECT_AFTER_BURNOUT_S and _EJECT_BEFORE_LANDING_S.
    static let afterBurnoutUs: Int64 = 200_000
    static let beforeLandingUs: Int64 = 1_000_000

    /// _ASCENT_LIGHT_S, _ASCENT_LIT_G, _ASCENT_LIT_HOLD_S, _ASCENT_SETTLE_S:
    /// how a motor lit by a staging or air-start fire shows, and how long the
    /// jolt of one that lit nothing lasts.
    static let lightUs: Int64 = 2_000_000
    static let litG = 0.5
    static let litHoldUs: Int64 = 100_000
    static let settleUs: Int64 = 500_000
    /// _GAP_S: records further apart than this have a hole between them.
    static let gapUs: Int64 = 10_000

    /// When the first charge after the burn went off, in µs on the flight
    /// computer's clock; nil when the log shows none. `imu` is sorted by time.
    /// `ascentFires`: when each staging or air-start channel fired.
    static func charge(imu: [Sample], launchUs: Int64?, landedUs: Int64?, ascentFires: [Int64] = []) -> Int64? {
        let from = launchUs.map { $0 - searchBeforeUs } ?? .min, to = launchUs.map { $0 + searchAfterUs } ?? .max
        guard let thrust = imu.firstIndex(where: { $0.total > ignitionG && $0.t >= from && $0.t <= to }),
              let last = imu.last,
              let burnout = firstHeld(imu, from: thrust + 1, for: coastHoldUs, where: { $0 < 0 }) else { return nil }
        var coast = imu[burnout].t
        for fired in ascentFires {
            guard let clear = ascentClear(imu, fired: fired) else { return nil }
            coast = max(coast, clear)
        }
        let end = landedUs.map { $0 - beforeLandingUs } ?? last.t
        let window = imu.filter { $0.t > coast + afterBurnoutUs && $0.t < end }
        let g = window.map(\.total)
        guard let first = g.indices.dropFirst().first(where: {
            g[$0] >= minG && isMedian(of: g, before: $0, atMost: g[$0] / minRatio)
        }) else { return nil }
        var peak = first
        for i in first..<window.count where window[i].t <= window[first].t + peakUs && g[i] > g[peak] { peak = i }
        return window[peak].t
    }

    /// When the jolts of a staging or air-start fire are over: once the motor
    /// it lit burned out. nil when the log doesn't hold that.
    private static func ascentClear(_ imu: [Sample], fired: Int64) -> Int64? {
        guard let from = imu.firstIndex(where: { $0.t > fired }),
              let lit = firstHeld(imu, from: from, until: fired + lightUs, for: litHoldUs, where: { $0 > litG })
        else { return fired + settleUs }
        guard let out = firstHeld(imu, from: lit + 1, for: coastHoldUs, where: { $0 < 0 }),
              imu[out].t - imu[out - 1].t <= gapUs else { return nil }
        return imu[out].t
    }

    /// The first sample from `from` (and no later than `until`) whose
    /// acceleration toward the nose starts to pass the test and does for `hold`.
    private static func firstHeld(_ imu: [Sample], from: Int, until: Int64 = .max, for hold: Int64,
                                  where passes: (Double) -> Bool) -> Int? {
        var start: Int?
        for i in from..<imu.count {
            if let start, imu[i].t - imu[start].t > hold { return start }
            if !passes(imu[i].along) {
                start = nil
            } else if start == nil {
                guard imu[i].t <= until else { return nil }
                start = i
            }
        }
        return start
    }

    /// Whether the median of the first `count` values is no more than `limit`,
    /// without sorting them: there can be hundreds of thousands.
    private static func isMedian(of values: [Double], before count: Int, atMost limit: Double) -> Bool {
        var under = 0
        var highestUnder = -Double.infinity, lowestOver = Double.infinity
        for i in 0..<count {
            let v = values[i]
            if v <= limit {
                under += 1
                highestUnder = max(highestUnder, v)
            } else {
                lowestOver = min(lowestOver, v)
            }
        }
        return 2 * under == count ? (highestUnder + lowestOver) / 2 <= limit : 2 * under > count
    }
}

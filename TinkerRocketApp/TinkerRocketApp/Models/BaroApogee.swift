import Foundation

/// The saved flight summary's pad pressure and max altitude, by the flight
/// report's rules (Data_Analysis/flight_report: summary.clean_baro_agl,
/// events.CHARGE_SKIP_S, events.deployment_charges), so the number the app saves at
/// download agrees with the report's Apogee card. Android's BaroApogee.kt is
/// its twin.
///
/// Monarch 2026-12-13 saved 1,233.6 m for a 1,126 m flight, for two reasons:
///
/// - The pad pressure was the mean of the last 100 samples before the launch
///   flag. The motor lighting pulls the bay's pressure down tens of
///   milliseconds before the flight computer calls launch (Monarch: from
///   90 ms before the flag, 6.7 kPa at the deepest), so the reference sat
///   1.3 kPa low and every altitude read 110 m low.
/// - The max was the plain maximum of every sample, and the deployment
///   charge's pressure pulse reads as altitude (+214 m on Monarch).
nonisolated enum BaroApogee {
    /// The pad: samples from 2.5 s to 0.5 s before the launch flag. The
    /// newest 0.5 s is the ignition's; the out computer's live reference
    /// (live_maxima_policy.h) uses the same 0.5 s.
    static let padHoldoffUs: Int64 = 500_000
    static let padSpanUs: Int64 = 2_000_000

    /// events.CHARGE_SKIP_S: the cut around each charge.
    static let chargeCutBeforeUs: Int64 = 300_000
    static let chargeCutAfterUs: Int64 = 1_250_000

    /// The firmware sets a pyro channel's fired bit when its 200 ms pulse ends
    /// (config::PYRO_FIRE_DURATION_MS), so the charge went off this long before.
    static let pyroPulseUs: Int64 = 200_000

    /// summary.BARO_MEDIAN_S: the running median that drops stray samples.
    static let medianWidthS = 0.1

    /// Firmware PyroTriggerMode values for an ascent event (air start, staging):
    /// those fires light a motor rather than deploy, and the report leaves them
    /// out of the charges (events.ASCENT_MODES).
    static let ascentModes: Set<UInt8> = [2, 3]

    /// The pad pressure, in Pa. The mean of the samples from 2.5 s to 0.5 s
    /// before `launchUs`, measured back from the newest sample at least 0.5 s
    /// before it, so a log with a hole near launch still finds its pad. With
    /// nothing that old, the oldest pre-launch samples; with no launch, the
    /// newest samples (a bench recording). Order of `baro` does not matter.
    static func groundPressure(baro: [(time_us: UInt32, pressure: Double)],
                               launchUs: UInt32?) -> Double? {
        guard !baro.isEmpty else { return nil }
        let sorted = baro.sorted { $0.time_us < $1.time_us }
        var picked: [Double]
        if let launch = launchUs.map(Int64.init) {
            let preLaunch = sorted.filter { Int64($0.time_us) < launch }
            let settled = preLaunch.filter { Int64($0.time_us) + padHoldoffUs <= launch }
            if let newest = settled.last.map({ Int64($0.time_us) }) {
                picked = settled.filter { Int64($0.time_us) + padSpanUs >= newest }
                                .map { $0.pressure }
            } else {
                picked = preLaunch.prefix(10).map { $0.pressure }
            }
        } else {
            picked = sorted.suffix(100).map { $0.pressure }
        }
        if picked.isEmpty { picked = sorted.suffix(10).map { $0.pressure } }
        picked = picked.filter { $0.isFinite && $0 > 0 }
        guard !picked.isEmpty else { return nil }
        return picked.reduce(0, +) / Double(picked.count)
    }

    /// When each pyro channel (1-4) that fired did, in µs on the flight
    /// computer's clock: its first fired bit less its pulse.
    static func fires(nonSensor: [(time_us: UInt32, data: NonSensorDataSI)]) -> [Int: Int64] {
        let sorted = nonSensor.sorted { $0.time_us < $1.time_us }
        let bits: [KeyPath<NonSensorDataSI, Bool>] = [\.pyro1_fired, \.pyro2_fired, \.pyro3_fired, \.pyro4_fired]
        var out: [Int: Int64] = [:]
        for (index, bit) in bits.enumerated() {
            if let f = sorted.first(where: { $0.data[keyPath: bit] }) {
                out[index + 1] = Int64(f.time_us) - pyroPulseUs
            }
        }
        return out
    }

    /// The recovery charges, in µs on the flight computer's clock: when the
    /// flight computer first flagged a deployment, each recovery channel's
    /// fire, and the motor's own charge (MotorEjection) if it came before
    /// those fires. Channels set for an ascent event are left out.
    static func charges(nonSensor: [(time_us: UInt32, data: NonSensorDataSI)],
                        ascentChannels: Set<Int>, motorEjection: Int64? = nil) -> [Int64] {
        var out = fires(nonSensor: nonSensor).filter { !ascentChannels.contains($0.key) }.map(\.value)
        if let motorEjection, motorEjection < out.min() ?? .max { out.append(motorEjection) }
        if let d = nonSensor.filter({ $0.data.deployed_flag }).map(\.time_us).min() {
            out.append(Int64(d))
        }
        return out.sorted()
    }

    /// The channels (1-4) the flight's settings put on an ascent event.
    static func ascentChannels(_ settings: FlightSettingsData?) -> Set<Int> {
        guard let s = settings else { return [] }
        var out: Set<Int> = []
        for i in 0..<min(4, s.pyro_enabled.count, s.pyro_trigger_mode.count)
        where s.pyro_enabled[i] && ascentModes.contains(s.pyro_trigger_mode[i]) {
            out.insert(i + 1)
        }
        return out
    }

    /// The max altitude above `groundPressure`, in m: every sample within
    /// -0.3 s..+1.25 s of a charge cut out, then the highest point of a
    /// centred 0.1 s running median. With fewer than three samples left, the
    /// plain maximum, as the report falls back to.
    static func maxAltitude(baro: [(time_us: UInt32, pressure: Double)],
                            groundPressure: Double,
                            charges: [Int64]) -> Double? {
        let sorted = baro.sorted { $0.time_us < $1.time_us }
        var rawMax: Double?
        var times: [Double] = []
        var alts: [Double] = []
        times.reserveCapacity(sorted.count)
        alts.reserveCapacity(sorted.count)
        for s in sorted {
            let alt = altitude(pressure: s.pressure, groundPressure: groundPressure)
            guard alt.isFinite else { continue }
            rawMax = max(rawMax ?? alt, alt)
            let t = Int64(s.time_us)
            if charges.contains(where: { t >= $0 - chargeCutBeforeUs && t <= $0 + chargeCutAfterUs }) {
                continue
            }
            times.append(Double(t) * 1e-6)
            alts.append(alt)
        }
        guard alts.count >= 3 else { return rawMax }
        return runningMedianMax(alts, times: times, widthS: medianWidthS)
    }

    /// The highest value of summary.running_median: a centred median over
    /// `widthS` worth of samples (an odd count, from the median spacing), the
    /// ends padded with their edge values.
    static func runningMedianMax(_ y: [Double], times: [Double], widthS: Double) -> Double? {
        guard !y.isEmpty else { return nil }
        let n = y.count
        guard n >= 3 else { return y.max() }
        var dt = 0.002
        if times.count > 1 {
            var diffs = zip(times.dropFirst(), times).map { $0 - $1 }
            diffs.sort()
            let m = diffs.count
            dt = m % 2 == 1 ? diffs[m / 2] : (diffs[m / 2 - 1] + diffs[m / 2]) / 2
        }
        // Python's round() rounds half to even.
        let k = max(1, Int((widthS / max(dt, 1e-4)).rounded(.toNearestOrEven))) | 1
        guard k > 1, n >= k else { return y.max() }
        let half = k / 2
        var best = -Double.infinity
        var window = [Double](repeating: 0, count: k)
        for i in 0..<n {
            // A window's median is no higher than its highest sample, so a
            // window that cannot beat the best so far is not sorted.
            var top = -Double.infinity
            for j in 0..<k {
                let v = y[min(max(i - half + j, 0), n - 1)]
                window[j] = v
                top = max(top, v)
            }
            guard top > best else { continue }
            window.sort()
            best = max(best, window[half])
        }
        return best
    }

    /// Pressure altitude above `groundPressure` (the international barometric
    /// formula, as CSVGenerator's Pressure Altitude column).
    static func altitude(pressure: Double, groundPressure: Double) -> Double {
        44330.0 * (1.0 - pow(pressure / groundPressure, 1.0 / 5.255))
    }
}

import Foundation

/// Where a flight ended, by its log.
nonisolated struct FlightLanding: Codable, Sendable, Equatable {
    let lat: Double
    let lon: Double
    /// The flight computer saw it land. If not, this is the last position in
    /// the log, and the rocket may be elsewhere.
    let landed: Bool
}

/// A pyro channel that fired.
nonisolated struct FlightPyroEvent: Codable, Sendable, Equatable {
    let ch: Int
    /// Seconds after launch.
    let fired_time_s: Double?
    /// Height above the pad.
    let fired_alt_agl_m: Double?
}

/// The numbers of a saved flight besides its altitude and speed (#2157,
/// T08-S8), by the flight report's rules (Data_Analysis/flight_report), so that
/// the phone and the report agree. Android's FlightNumbers.kt is its twin; the
/// shared cases are tests_cpp/fixtures/app_behavior/flight_numbers.json.
///
/// One thing differs: here every time counts from the flight computer's launch
/// flag, as burnout_time_s and apogee_time_s always have. The report counts
/// from the first motion, 0.05 to 0.2 s earlier.
///
/// What the log can't support is nil, never 0.
nonisolated enum FlightNumbers {
    typealias Pressures = [(time_us: UInt32, pressure: Double)]

    // MARK: Max acceleration

    /// imu.THRUST_HOLD_S, twice: a level counts as the motor's only if the
    /// rocket held it for 10 ms. A shock is over in less.
    static let thrustMedianS = 0.020
    /// The motor pushes before the flight computer calls launch.
    static let beforeLaunchUs: Int64 = 1_000_000

    /// The highest acceleration along the rocket that it held under thrust, in
    /// m/s². `along`: the body X of each IMU sample, sorted by time. Without a
    /// burnout, up to the apogee or the first charge.
    static func maxThrustAccel(along: [(time_us: UInt32, x: Double)], launchUs: UInt32,
                               burnoutUs: UInt32?, apogeeUs: UInt32?, charges: [Int64]) -> Double? {
        let launch = Int64(launchUs)
        let end: Int64
        if let burnoutUs, Int64(burnoutUs) > launch {
            end = Int64(burnoutUs)
        } else {
            let bounds = ([apogeeUs.map(Int64.init)] + charges.map { $0 - BaroApogee.chargeCutBeforeUs })
                .compactMap { $0 }.filter { $0 > launch }
            guard let first = bounds.min() else { return nil }
            end = first
        }
        let burn = along.filter {
            Int64($0.time_us) >= launch - beforeLaunchUs && Int64($0.time_us) <= end && $0.x.isFinite
        }
        guard burn.count >= 3 else { return nil }
        let top = BaroApogee.runningMedianMax(burn.map(\.x), times: burn.map { Double($0.time_us) * 1e-6 },
                                              widthS: thrustMedianS)
        // Never pushed forward: the board does not sit as its settings say.
        return top.flatMap { $0 > 0 ? $0 : nil }
    }

    /// What a log's status record says about reading its IMU along the rocket.
    /// The CSV's columns stay in the board's frame, without the bias.
    struct ThrustAxis {
        /// The firmware takes the high-g part once the low-g one is within
        /// 0.5 g of its full scale on any axis of the chip (#1191).
        private let nearRail: Int
        private let bias: SIMD3<Double>
        /// The board to rocket rotation's first row.
        private let toNose: SIMD3<Double>

        init(_ status: OutStatusQueryData?) {
            let fullScale = status.map { Double($0.ism6_low_g_fs_g) }.flatMap { $0 > 0 ? $0 : nil } ?? 16
            nearRail = Int((fullScale - 0.5) / fullScale * 32_768)
            bias = status?.hg_bias_mps2.map { SIMD3($0) } ?? .zero
            let q = status?.b2r_quat ?? [1, 0, 0, 0]
            let n = q.reduce(0) { $0 + $1 * $1 }.squareRoot()
            if n > 1e-9 {
                let (w, x, y, z) = (q[0] / n, q[1] / n, q[2] / n, q[3] / n)
                toNose = [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)]
            } else {
                toNose = [1, 0, 0]
            }
        }

        /// The low-g part is too close to its full scale to go by.
        func isNearRail(_ raw: ISM6HG256Data) -> Bool {
            [raw.acc_low_x, raw.acc_low_y, raw.acc_low_z].contains { abs(Int($0)) > nearRail }
        }

        /// The acceleration toward the nose, m/s².
        func accel(_ si: ISM6HG256DataSI, highG: Bool) -> Double {
            (vector(si, highG: highG) * toNose).sum()
        }

        /// What MotorEjection reads. `highG`: the low-g part came near its rail
        /// somewhere in the log, so the high-g one gives the total.
        func shock(_ si: ISM6HG256DataSI, highG: Bool) -> MotorEjection.Sample {
            let v = vector(si, highG: highG)
            return MotorEjection.Sample(t: Int64(si.time_us), along: accel(si, highG: false) / 9.80665,
                                        total: (v * v).sum().squareRoot() / 9.80665)
        }

        private func vector(_ si: ISM6HG256DataSI, highG: Bool) -> SIMD3<Double> {
            highG ? SIMD3(si.high_g_acc_x, si.high_g_acc_y, si.high_g_acc_z) - bias
                : SIMD3(si.low_g_acc_x, si.low_g_acc_y, si.low_g_acc_z)
        }
    }

    // MARK: Descent

    /// events._MIN_FLIGHT_ALT_M: under this it was no flight.
    static let minFlightAltM = 20.0
    /// deployment.MAIN_TRANSITION_RATIO: the second half of the descent has to
    /// be this much slower than the first to be a main under which it came down
    /// after a drogue.
    static let mainTransitionRatio = 0.6

    /// How fast it came down, in m/s: under the drogue and under the main, or
    /// with one parachute (or one that opened at once) the whole way in `main`.
    static func descentRates(baro: Pressures, gnss: [(time_us: UInt32, data: GNSSDataSI)] = [], groundPressure: Double,
                             launchUs: UInt32, landedUs: UInt32, charges: [Int64]) -> (drogue: Double?, main: Double?) {
        let heights = baro.map { (t: Int64($0.time_us),
                                  h: BaroApogee.altitude(pressure: $0.pressure, groundPressure: groundPressure)) }
            .filter { $0.h.isFinite }.sorted { $0.t < $1.t }
        guard var apogee = baroPeakUs(heights, launchUs: Int64(launchUs), charges: charges) else { return (nil, nil) }
        if let top = climbEndUs(gnss), abs(top - apogee) <= apogeeAgreeUs { apogee = top }
        let landed = Int64(landedUs)
        guard landed - apogee > 4_000_000 else { return (nil, nil) }
        // The first second is the ejection, the last half second the touchdown.
        let from = apogee + 1_000_000, to = landed - 500_000, middle = apogee + (landed - apogee) / 2
        let early = slope(heights, from, middle), late = slope(heights, middle, to)
        if let early, let late, early < 0, late < 0, abs(late) < abs(early) * mainTransitionRatio {
            return (-early, -late)
        }
        guard let overall = slope(heights, from, to), overall < 0 else { return (nil, nil) }
        return (nil, -overall)
    }

    /// events._APOGEE_AGREE_S: the GNSS times the apogee if it is this close to
    /// the barometer's highest point, which can be the edge of a charge's cut.
    static let apogeeAgreeUs: Int64 = 1_550_000

    /// events.gnss_vertical_zero: when the GNSS's climb rate, by a median of 5,
    /// first crossed zero after the rocket had climbed at more than 10 m/s.
    private static func climbEndUs(_ gnss: [(time_us: UInt32, data: GNSSDataSI)]) -> Int64? {
        guard gnss.count >= 6 else { return nil }
        let climb = gnss.indices.map { i in
            let near = gnss[max(i - 2, 0)...min(i + 2, gnss.count - 1)].map(\.data.vel_u).sorted()
            return near[near.count / 2]
        }
        guard let up = climb.firstIndex(where: { $0 > 10 }),
              let i = climb.indices.dropFirst(up + 1).first(where: { climb[$0 - 1] >= 0 && climb[$0] < 0 })
        else { return nil }
        let before = Double(gnss[i - 1].time_us), after = Double(gnss[i].time_us)
        return Int64(before + climb[i - 1] / (climb[i - 1] - climb[i]) * (after - before))
    }

    /// events._baro_peak: the time of the highest point after launch, the
    /// charges' pulses cut out and a median of 25 samples over the rest.
    private static func baroPeakUs(_ heights: [(t: Int64, h: Double)], launchUs: Int64, charges: [Int64]) -> Int64? {
        let clean = heights.filter { s in !charges.contains { isInPulse(s.t, of: $0) } }
        guard clean.count >= 25 else { return nil }
        let half = 12
        var best = -Double.infinity, at: Int64?
        var window = [Double](repeating: 0, count: 2 * half + 1)
        for i in clean.indices where clean[i].t > launchUs {
            var top = -Double.infinity
            for j in window.indices {
                window[j] = clean[min(max(i - half + j, 0), clean.count - 1)].h
                top = max(top, window[j])
            }
            // A median is no higher than its highest sample.
            guard top > best else { continue }
            window.sort()
            if window[half] > best { (best, at) = (window[half], clean[i].t) }
        }
        return best >= minFlightAltM ? at : nil
    }

    private static func isInPulse(_ t: Int64, of charge: Int64) -> Bool {
        t >= charge - BaroApogee.chargeCutBeforeUs && t <= charge + BaroApogee.chargeCutAfterUs
    }

    /// The least-squares slope from `lo` to `hi`, in m/s.
    private static func slope(_ heights: [(t: Int64, h: Double)], _ lo: Int64, _ hi: Int64) -> Double? {
        let part = heights.filter { $0.t >= lo && $0.t <= hi }
        guard part.count >= 10 else { return nil }
        let n = Double(part.count)
        let times = part.map { Double($0.t - lo) * 1e-6 }
        let meanT = times.reduce(0, +) / n, meanH = part.reduce(0) { $0 + $1.h } / n
        var tt = 0.0, th = 0.0
        for (t, s) in zip(times, part) {
            tt += (t - meanT) * (t - meanT)
            th += (t - meanT) * (s.h - meanH)
        }
        return tt > 0 ? th / tt : nil
    }

    // MARK: Landing

    /// The last position in the log.
    static func landing(gnss: [(time_us: UInt32, data: GNSSDataSI)], landed: Bool) -> FlightLanding? {
        gnss.last {
            $0.data.fix_mode >= 2 && $0.data.lat.isFinite && $0.data.lon.isFinite
                && abs($0.data.lat) <= 90 && abs($0.data.lon) <= 180 && ($0.data.lat != 0 || $0.data.lon != 0)
        }.map { FlightLanding(lat: $0.data.lat, lon: $0.data.lon, landed: landed) }
    }

    // MARK: Pyro channels

    /// Each channel that fired after launch, and how high: the median of the
    /// barometer's last 0.1 s before the charge, whose pressure it reads as
    /// height. Inside the pulse of an earlier charge, the last reading before
    /// that one, up to 3 s back.
    static func pyroEvents(nonSensor: [(time_us: UInt32, data: NonSensorDataSI)], baro: Pressures,
                           groundPressure: Double?, launchUs: UInt32, charges: [Int64]) -> [FlightPyroEvent] {
        let launch = Int64(launchUs)
        let bits: [KeyPath<NonSensorDataSI, Bool>] = [\.pyro1_fired, \.pyro2_fired, \.pyro3_fired, \.pyro4_fired]
        return bits.enumerated().compactMap { index, bit in
            guard let done = nonSensor.first(where: { $0.data[keyPath: bit] }), Int64(done.time_us) > launch
            else { return nil }
            let fired = Int64(done.time_us) - BaroApogee.pyroPulseUs
            let height = groundPressure.flatMap { heightBefore(fired, baro: baro, groundPressure: $0, charges: charges) }
            return FlightPyroEvent(ch: index + 1, fired_time_s: Double(fired - launch) / 1_000_000, fired_alt_agl_m: height)
        }
    }

    private static func heightBefore(_ fired: Int64, baro: Pressures, groundPressure: Double,
                                     charges: [Int64]) -> Double? {
        // What the flight computer flagged at the same moment is this charge.
        let earlier = charges.filter { $0 < fired - BaroApogee.chargeCutBeforeUs }
        let clean = baro.filter { s in
            let t = Int64(s.time_us)
            return t < fired && t >= fired - 3_000_000 && !earlier.contains { isInPulse(t, of: $0) }
        }
        guard let last = clean.map({ Int64($0.time_us) }).max() else { return nil }
        let from = min(last, fired - 100_000)
        let heights = clean.filter { Int64($0.time_us) >= from }
            .map { BaroApogee.altitude(pressure: $0.pressure, groundPressure: groundPressure) }
            .filter(\.isFinite).sorted()
        guard !heights.isEmpty else { return nil }
        let middle = heights.count / 2
        return heights.count % 2 == 1 ? heights[middle] : (heights[middle - 1] + heights[middle]) / 2
    }
}

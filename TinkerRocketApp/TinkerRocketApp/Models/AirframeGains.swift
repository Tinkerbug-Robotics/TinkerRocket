//
//  AirframeGains.swift
//  TinkerRocketApp
//
//  The steering gains of an airframe, worked out from its CFD and bench
//  numbers, with the swing check: one gain set per airframe, for every motor
//  it flies. Pure. The Python original, which says why each rule is what it is,
//  is tinkerrocket-sim control/airframe_gains.py; Android twin:
//  AirframeGains.kt. All three are checked against
//  tests_cpp/fixtures/app_behavior/airframe_gains.json.
//

import Foundation

// MARK: - The numbers

/// A rocket's CFD, bench and motor numbers, as the Airframe page takes them.
/// 0 is a number that is not entered yet. The names are the stored keys, the
/// same in both apps and in the shared cases. Distances are from the nose tip.
nonisolated struct Airframe: Codable, Equatable, Sendable {
    /// The speed of every CFD run, m/s.
    var cfdSpeed = 0.0
    var bodyDiameterMm = 0.0
    var noseLengthMm = 0.0
    // One tab moved: its angle, and the sideways force and where it acts.
    var tabAngleDeg = 0.0
    var tabForceN = 0.0
    var tabStationMm = 0.0
    // The whole rocket tilted: the same.
    var tiltAngleDeg = 0.0
    var tiltForceN = 0.0
    var tiltStationMm = 0.0
    /// From command to movement.
    var servoLagMs = 0.0
    // Only for Max Fin: all three or none.
    var hingeAngleDeg = 0.0
    var hingeTorqueKgcm = 0.0
    var servoStallKgcm = 0.0
    var motors: [Motor] = []

    struct Motor: Codable, Equatable, Identifiable, Sendable {
        /// Tells the page's rows apart. Not stored, and not compared.
        let id = UUID()
        var name = ""
        var massLaunchG = 0.0
        var massBurnoutG = 0.0
        var balanceLaunchMm = 0.0
        var balanceBurnoutMm = 0.0
        /// About the balance point, end over end, kg·m².
        var inertiaLaunch = 0.0
        var inertiaBurnout = 0.0
        /// The average.
        var thrustN = 0.0
        var topSpeed = 0.0

        init() {}

        private enum CodingKeys: String, CodingKey {
            case name, massLaunchG, massBurnoutG, balanceLaunchMm, balanceBurnoutMm
            case inertiaLaunch, inertiaBurnout, thrustN, topSpeed
        }

        init(from decoder: Decoder) throws {
            let c = try decoder.container(keyedBy: CodingKeys.self)
            func number(_ key: CodingKeys) throws -> Double { try c.decodeIfPresent(Double.self, forKey: key) ?? 0 }
            name = try c.decodeIfPresent(String.self, forKey: .name) ?? ""
            massLaunchG = try number(.massLaunchG)
            massBurnoutG = try number(.massBurnoutG)
            balanceLaunchMm = try number(.balanceLaunchMm)
            balanceBurnoutMm = try number(.balanceBurnoutMm)
            inertiaLaunch = try number(.inertiaLaunch)
            inertiaBurnout = try number(.inertiaBurnout)
            thrustN = try number(.thrustN)
            topSpeed = try number(.topSpeed)
        }

        /// Every number of it, all of which the calculation needs.
        var numbers: [Double] {
            [massLaunchG, massBurnoutG, balanceLaunchMm, balanceBurnoutMm, inertiaLaunch, inertiaBurnout, thrustN, topSpeed]
        }

        static func == (a: Motor, b: Motor) -> Bool { a.name == b.name && a.numbers == b.numbers }
    }

    init() {}

    /// Tolerant like Rocket: a missing number reads as not entered.
    init(from decoder: Decoder) throws {
        let c = try decoder.container(keyedBy: CodingKeys.self)
        func number(_ key: CodingKeys) throws -> Double { try c.decodeIfPresent(Double.self, forKey: key) ?? 0 }
        cfdSpeed = try number(.cfdSpeed)
        bodyDiameterMm = try number(.bodyDiameterMm)
        noseLengthMm = try number(.noseLengthMm)
        tabAngleDeg = try number(.tabAngleDeg)
        tabForceN = try number(.tabForceN)
        tabStationMm = try number(.tabStationMm)
        tiltAngleDeg = try number(.tiltAngleDeg)
        tiltForceN = try number(.tiltForceN)
        tiltStationMm = try number(.tiltStationMm)
        servoLagMs = try number(.servoLagMs)
        hingeAngleDeg = try number(.hingeAngleDeg)
        hingeTorqueKgcm = try number(.hingeTorqueKgcm)
        servoStallKgcm = try number(.servoStallKgcm)
        motors = try c.decodeIfPresent([Motor].self, forKey: .motors) ?? []
    }

    /// The numbers the gains need, without the motors'.
    var needed: [Double] {
        [cfdSpeed, bodyDiameterMm, noseLengthMm, tabAngleDeg, tabForceN, tabStationMm,
         tiltAngleDeg, tiltForceN, tiltStationMm, servoLagMs]
    }
}

// MARK: - The calculation

nonisolated enum AirframeGains {

    /// What the check needs of the rocket's settings.
    struct Flight: Equatable, Sendable {
        var posGain: Double
        var velGain: Double
        /// Roll Activation Delay, s, and Speed, m/s.
        var startDelay: Double
        var startSpeed: Double
        var minSpeed: Double
    }

    struct Gains: Equatable, Sendable {
        /// Tab degrees per m/s².
        var accelToFin: Double
        /// m/s: above it, Accel→Fin and the tilt hold fall with speed squared.
        var gainFallSpeed: Double
        /// Tab degrees per rad/s, at 35 m/s.
        var rateDamp: Double
        /// Tab degrees per rad of lean, motor burning.
        var boostTilt: Double
    }

    /// The worst of one motor, over its speeds and `spread`.
    struct MotorCheck: Equatable, Sendable {
        var name: String
        var ok = true
        var damping = 1.0
        var dampingSpeed: Double
        var reserve = reserveCap
        var reserveSpeed: Double
    }

    struct Result: Equatable, Sendable {
        /// Not to be used unless `ok`: then they are the smallest that were tried.
        var gains: Gains
        /// What the usual gains were multiplied with to pass.
        var factor: Double
        /// Degrees; nil without the torque numbers, and the rocket keeps its own.
        var maxFin: Double?
        var motors: [MotorCheck]
        /// Every motor passes.
        var ok: Bool
        /// How far the balance point is ahead of the centre of pressure, in
        /// body diameters, at the least.
        var calibers: Double

        /// One line for each motor.
        var motorLines: [String] { motors.enumerated().map { AirframeGains.motorLine($1, number: $0 + 1) } }
    }

    enum Outcome: Equatable, Sendable {
        /// The numbers cannot be used yet.
        case problem(Message)
        case worked(Result)
    }

    /// What the page says in words, by the shared cases' names.
    enum Message: String, CaseIterable, Sendable {
        case missing
        case noMotor = "no_motor"
        case motorMissing = "motor_missing"
        case massOrder = "mass_order"
        case unstable
        case tabForward = "tab_forward"
        case nonePass = "none_pass"
        case reduced

        var text: String {
            switch self {
            case .missing: return "Fill in every number above, and the gains show here."
            case .noMotor: return "Add a motor, and the gains show here."
            case .motorMissing: return "Fill in every number of each motor, and the gains show here."
            case .massOrder: return "A motor's mass at burnout is more than its mass at launch."
            case .unstable: return "The balance point is behind the centre of pressure. This rocket is not stable."
            case .tabForward:
                return "The tabs push in front of the centre of pressure, so they would steer the wrong way."
            case .nonePass:
                return "No gains pass the check, so there are none to use. The servo is too slow for how fast this "
                    + "rocket swings, or the rocket is barely stable."
            case .reduced: return "Lower than usual, because more would make this rocket swing with this servo lag."
            }
        }
    }

    static func motorName(_ name: String, number: Int) -> String { name.isEmpty ? "Motor \(number)" : name }

    /// One motor's result; `number` counts from 1.
    static func motorLine(_ m: MotorCheck, number: Int) -> String {
        "\(motorName(m.name, number: number)): \(m.ok ? "passes" : "fails"). "
            + String(format: "Damping %.2f, reserve %.1f\u{00D7}.", m.damping, m.reserve)
    }

    // MARK: The constants

    private static let rho = 1.225
    private static let g = 9.81
    private static let usualAccelToFin = 2.5
    /// The gains fall above the speed where the tabs deliver this share of the
    /// sideways acceleration asked for.
    private static let commandShare = 0.6
    /// Rate Damping slows a turn at this rate.
    private static let ratePerS = 9.6
    /// Boost Tilt Hold, as a share of the airframe's own pull into the airflow.
    private static let tiltShare = 0.17
    // As the flight computer has them (rate_tilt_policy.h).
    private static let rateRefMps = 35.0, rateMinMps = 15.0, rateMaxScale = 4.0
    private static let fallRange = (lowest: 20.0, highest: 400.0)
    private static let gainMax = 200.0, maxFinMax = 60.0
    /// To pass, the tabs could be this many times stronger before a swing
    /// grows, and a swing keeps `dampingShare` of the airframe's own damping
    /// ratio, or `dampingEnough` if that is less.
    private static let reserveNeeded = 2.0, reserveCap = 8.0
    private static let dampingShare = 0.75, dampingEnough = 0.3
    private static let reductions = [1.0, 0.85, 0.7, 0.5, 0.35, 0.25]
    /// How wrong the numbers may be: times the tab force, and how many body
    /// diameters closer together balance point and centre of pressure are.
    private static let spread: [(tab: Double, closer: Double)] = [(1.0, 0.0), (1.5, 0.0), (0.8, 0.0), (1.5, 0.5), (0.8, -0.5)]
    /// Of the servo's stall torque, at most, at Max Fin and top speed.
    private static let stallShare = 0.8
    /// Per motor, burning and again coasting.
    private static let speeds = 13
    /// With a Min Speed of 0, m/s.
    private static let slowestMps = 5.0
    /// Of the lag, a first-order lag; the rest is a pure delay.
    private static let lagShare = 0.75
    /// An ogive nose, after Barrowman.
    private static let noseCna = 2.0, noseCp = 0.466
    /// The frequency scan, times the airframe's own swing frequency: from half
    /// of it up, as what is slower is the drift off the launch axis.
    private static let scan: [Double] = (0...240).map { 0.5 * pow(30.0 / 0.5, Double($0) / 240) }

    // MARK: The way through

    static func workOut(_ a: Airframe, _ flight: Flight) -> Outcome {
        if let why = problem(a) { return .problem(why) }
        var factor = 1.0, gains = ruleGains(a, factor: factor), motors: [MotorCheck] = []
        for reduction in reductions {
            factor = reduction
            gains = ruleGains(a, factor: factor)
            motors = check(a, gains, flight)
            if motors.allSatisfy(\.ok) { break }
        }
        let calibers = a.motors.map { (a.tiltStationMm - max($0.balanceLaunchMm, $0.balanceBurnoutMm)) / a.bodyDiameterMm }
        return .worked(Result(gains: gains, factor: factor, maxFin: maxFin(a), motors: motors,
                              ok: motors.allSatisfy(\.ok), calibers: calibers.min() ?? 0))
    }

    /// Why the numbers cannot be used yet.
    static func problem(_ a: Airframe) -> Message? {
        func entered(_ numbers: [Double]) -> Bool { numbers.allSatisfy { $0.isFinite && $0 > 0 } }
        guard entered(a.needed) else { return .missing }
        guard !a.motors.isEmpty else { return .noMotor }
        for m in a.motors {
            guard entered(m.numbers) else { return .motorMissing }
            if m.massBurnoutG > m.massLaunchG { return .massOrder }
            if max(m.balanceLaunchMm, m.balanceBurnoutMm) >= a.tiltStationMm { return .unstable }
        }
        return a.tabStationMm <= a.tiltStationMm ? .tabForward : nil
    }

    /// The gains by rule, times `factor`: from the motor whose burnt-out rocket
    /// answers the tabs most.
    private static func ruleGains(_ a: Airframe, factor: Double) -> Gains {
        var side = 0.0, turn = 0.0, lean = 0.0
        for m in a.motors {
            let p = Plant(a, m, burnt: 1, speed: rateRefMps, thrust: 0, tab: 1, closer: 0)
            side = max(side, p.b * p.h / p.k - p.e)
            turn = max(turn, p.h)
            lean = max(lean, p.h / p.k)
        }
        var accel = usualAccelToFin, fall = rateRefMps * sqrt(commandShare / (usualAccelToFin * side))
        if fall < fallRange.lowest {
            accel = usualAccelToFin * pow(fall / fallRange.lowest, 2)
            fall = fallRange.lowest
        }
        return Gains(accelToFin: max(0.1, rounded(accel * factor * 10) / 10),
                     gainFallSpeed: min(fallRange.highest, rounded(fall)),
                     rateDamp: min(gainMax, nice(factor * ratePerS / turn)),
                     boostTilt: min(gainMax, nice(factor * tiltShare / lean)))
    }

    /// Half goes up, as in the original.
    private static func rounded(_ x: Double) -> Double { (x + 0.5).rounded(.down) }

    private static func nice(_ x: Double) -> Double { x >= 10 ? rounded(x) : rounded(x * 10) / 10 }

    /// The tab angle that takes `stallShare` of the servo's torque at the
    /// highest speed. The torque grows with about the square of the angle.
    private static func maxFin(_ a: Airframe) -> Double? {
        guard a.hingeAngleDeg > 0, a.hingeTorqueKgcm > 0, a.servoStallKgcm > 0,
              let top = a.motors.map(\.topSpeed).max() else { return nil }
        let torque = a.hingeTorqueKgcm * pow(top / a.cfdSpeed, 2)
        let angle = a.hingeAngleDeg * min(1, sqrt(stallShare * a.servoStallKgcm / torque))
        return min(maxFinMax, max(1, (angle + 1e-9).rounded(.down)))
    }

    // MARK: The check

    /// The flight computer does not steer at or below Min Speed.
    private static func lowestSpeed(_ flight: Flight) -> Double { max(flight.minSpeed, slowestMps) }

    /// Where the steering may begin: above Min Speed, at its set speed, or at
    /// the one reached by its set delay.
    private static func startSpeed(_ m: Airframe.Motor, _ flight: Flight) -> Double {
        let reached = (m.thrustN / (m.massLaunchG / 1e3) - g) * flight.startDelay
        return min(m.topSpeed, max(lowestSpeed(flight), flight.startSpeed, reached))
    }

    private static func check(_ a: Airframe, _ gains: Gains, _ flight: Flight) -> [MotorCheck] {
        a.motors.map { m in
            var worst = MotorCheck(name: m.name, dampingSpeed: m.topSpeed, reserveSpeed: m.topSpeed)
            let start = startSpeed(m, flight), top = m.topSpeed, low = min(top, lowestSpeed(flight))
            let steps = (0..<speeds).map { Double($0) / Double(speeds - 1) }
            let points = steps.map { (speed: start * pow(top / start, $0), burning: true) }
                + steps.map { (speed: top * pow(low / top, $0), burning: false) }
            for (tab, closer) in spread {
                for (speed, burning) in points {
                    let burnt = !burning || top <= start ? 1 : (speed - start) / (top - start)
                    let plant = Plant(a, m, burnt: burnt, speed: speed, thrust: burning ? m.thrustN : 0,
                                      tab: tab, closer: closer)
                    let p = point(plant, gains, flight, speed: speed, burning: burning, lag: a.servoLagMs / 1e3)
                    if p.damping < worst.damping { (worst.damping, worst.dampingSpeed) = (p.damping, speed) }
                    if p.reserve < worst.reserve { (worst.reserve, worst.reserveSpeed) = (p.reserve, speed) }
                    // Not a number fails.
                    if !(p.damping >= min(dampingShare * p.own, dampingEnough) && p.reserve >= reserveNeeded) {
                        worst.ok = false
                    }
                }
            }
            return worst
        }
    }

    /// The damping ratio of the least damped swing, the airframe's own, and
    /// the reserve, at one speed.
    private static func point(_ p: Plant, _ gains: Gains, _ flight: Flight, speed: Double, burning: Bool,
                              lag: Double) -> (damping: Double, own: Double, reserve: Double) {
        guard p.k > 0 else { return (-1, 1, 0) }
        let fall = min(1, pow(gains.gainFallSpeed / speed, 2))
        let command = gains.accelToFin * fall
        let rate = gains.rateDamp * min(rateMaxScale, pow(rateRefMps / max(speed, rateMinMps), 2))
        let loop = Loop(p, pos: command * flight.posGain, vel: command * flight.velGain,
                        tilt: burning ? gains.boostTilt * fall : 0, rate: rate, lag: lag)
        let w0 = sqrt(p.k)
        let swings = roots(add(loop.p, loop.q), scale: w0).filter { $0.im > 0.1 * w0 && $0.size > 0.5 * w0 }
        let damping = swings.map { -$0.re / $0.size }.min() ?? 1
        // Its own swing is the pair of roots of a cubic that are not real.
        let own = roots(loop.body, scale: w0).max { $0.im < $1.im }.flatMap { $0.im > 1e-6 * w0 ? -$0.re / $0.size : nil }
        return (damping, own ?? 1, damping > 0 ? reserve(loop, w0: w0) : 0)
    }

    /// The smallest tab strength above 1 that puts a swing on the imaginary
    /// axis, at most `reserveCap`.
    private static func reserve(_ loop: Loop, w0: Double) -> Double {
        /// -P/Q is the strength that has a root at jw, if it is real: its
        /// imaginary part (times |Q|²), and its real part.
        func value(_ w: Double) -> (imaginary: Double, strength: Double) {
            let p = onAxis(loop.p, w), q = onAxis(loop.q, w)
            return (p.re * q.im - p.im * q.re, -(p.re * q.re + p.im * q.im) / max(q.re * q.re + q.im * q.im, 1e-300))
        }
        var best = reserveCap
        var last = (w: 0.0, positive: false)
        for (i, step) in scan.enumerated() {
            let w = w0 * step, positive = value(w).imaginary > 0
            defer { last = (w, positive) }
            guard i > 0, positive != last.positive else { continue }
            var low = last.w, high = w
            for _ in 0..<30 {
                let middle = 0.5 * (low + high)
                if (value(middle).imaginary > 0) == last.positive { low = middle } else { high = middle }
            }
            let strength = value(0.5 * (low + high)).strength
            if strength > 1, strength < best { best = strength }
        }
        return best
    }

    /// The one-plane motion at a frozen speed: sideways speed u and lean th for
    /// a tab pair's angle d in degrees.
    ///
    ///     u' = -a u + b th - e d,   th'' = c u - k th - D th' + h d
    private struct Plant {
        let a, b, c, D, e, h, k: Double

        /// `burnt` is the share of the propellant that is gone, `tab` times the
        /// entered tab force, `closer` as in `spread`.
        init(_ f: Airframe, _ m: Airframe.Motor, burnt: Double, speed v: Double, thrust: Double, tab: Double,
             closer: Double) {
            func mix(_ launch: Double, _ burnout: Double) -> Double { launch + burnt * (burnout - launch) }
            let mass = mix(m.massLaunchG, m.massBurnoutG) / 1e3
            let x = mix(m.balanceLaunchMm, m.balanceBurnoutMm) / 1e3
            let inertia = mix(m.inertiaLaunch, m.inertiaBurnout)
            let area = Double.pi / 4 * pow(f.bodyDiameterMm / 1e3, 2)
            let qCfd = 0.5 * rho * f.cfdSpeed * f.cfdSpeed
            let qs = 0.5 * rho * v * v * area
            let cna = f.tiltForceN / (qCfd * area * (f.tiltAngleDeg * .pi / 180))
            let cp = f.tiltStationMm / 1e3
            let nose = noseCp * f.noseLengthMm / 1e3
            let fins = cna > noseCna ? (cna * cp - noseCna * nose) / (cna - noseCna) : cp
            let damp = noseCna * pow(nose - x, 2) + max(0, cna - noseCna) * pow(fins - x, 2)
            let arm = cp - x - closer * f.bodyDiameterMm / 1e3
            let pair = 2 * tab * f.tabForceN / f.tabAngleDeg * pow(v / f.cfdSpeed, 2)
            let normal = cna * qs
            a = normal / (v * mass)
            b = (normal + thrust) / mass
            c = normal * arm / (v * inertia)
            D = damp * qs / (v * inertia)
            e = pair / mass
            h = pair * (f.tabStationMm / 1e3 - x) / inertia
            k = normal * arm / inertia
        }
    }

    // MARK: Polynomials

    /// The loop's: the roots with the tabs `s` times as strong solve
    /// p + s q = 0, of degree 8. `body` is the airframe's alone. All highest
    /// power first.
    private struct Loop {
        let p, q, body: [Double]

        init(_ m: Plant, pos: Double, vel: Double, tilt: Double, rate: Double, lag: Double) {
            let tau = lagShare * lag, d = (1 - lagShare) * lag
            body = [1, m.a + m.D, m.a * m.D + m.k, m.a * m.k - m.b * m.c]
            // The delay, after Padé, third order.
            let den = [1, 12 / d, 60 / (d * d), 120 / (d * d * d)]
            let num = zip(den, [-1.0, 1, -1, 1]).map(*)
            p = multiply(multiply(multiply(body, [1, 0]), [tau, 1]), den)
            let speed = [-m.e, -m.e * m.D, m.b * m.h - m.e * m.k]
            let lean = [m.h, m.a * m.h - m.c * m.e]
            q = multiply(add(multiply([vel, pos], speed), multiply([rate, tilt, 0], lean)), num)
        }
    }

    private static func multiply(_ a: [Double], _ b: [Double]) -> [Double] {
        var product = [Double](repeating: 0, count: a.count + b.count - 1)
        for i in a.indices {
            for j in b.indices { product[i + j] += a[i] * b[j] }
        }
        return product
    }

    private static func add(_ a: [Double], _ b: [Double]) -> [Double] {
        var sum = a.count >= b.count ? a : b
        let other = a.count >= b.count ? b : a
        for i in other.indices { sum[sum.count - other.count + i] += other[i] }
        return sum
    }

    struct Complex {
        var re: Double, im: Double
        var size: Double { (re * re + im * im).squareRoot() }

        static func + (a: Complex, b: Complex) -> Complex { Complex(re: a.re + b.re, im: a.im + b.im) }
        static func - (a: Complex, b: Complex) -> Complex { Complex(re: a.re - b.re, im: a.im - b.im) }
        static func * (a: Complex, b: Complex) -> Complex {
            Complex(re: a.re * b.re - a.im * b.im, im: a.re * b.im + a.im * b.re)
        }
        static func / (a: Complex, b: Complex) -> Complex {
            let d = b.re * b.re + b.im * b.im
            return Complex(re: (a.re * b.re + a.im * b.im) / d, im: (a.im * b.re - a.re * b.im) / d)
        }
    }

    /// A polynomial's value at jw.
    private static func onAxis(_ p: [Double], _ w: Double) -> Complex {
        var v = Complex(re: 0, im: 0)
        for c in p { v = Complex(re: c - v.im * w, im: v.re * w) }
        return v
    }

    /// The roots of a polynomial, highest power first, by Aberth's method: all
    /// at once, each pushed away by the others. `scale` is about their size:
    /// divided by it, the coefficients are closer together.
    static func roots(_ p: [Double], scale: Double) -> [Complex] {
        let n = p.count - 1
        var c = p, power = p[0]
        for i in c.indices {
            c[i] /= power
            power *= scale
        }
        let radius = (1...n).map { pow(abs(c[$0]), 1 / Double($0)) }.max() ?? 1
        // Off the real axis and not in pairs, or a pair could not become two real roots.
        var z = (0..<n).map { i in
            let angle = 2 * Double.pi * Double(i) / Double(n) + 0.4
            return Complex(re: radius * cos(angle), im: radius * sin(angle))
        }
        for _ in 0..<200 {
            var moving = false
            for i in z.indices {
                var value = Complex(re: 1, im: 0), slope = Complex(re: 0, im: 0)
                for k in 1...n {
                    slope = slope * z[i] + value
                    value = value * z[i]
                    value.re += c[k]
                }
                // Newton's step p/p', less the pull of the other roots. Written
                // so that nothing is divided by p: a root can be 0.
                var others = Complex(re: 0, im: 0)
                for j in z.indices where j != i { others = others + Complex(re: 1, im: 0) / (z[i] - z[j]) }
                let step = value / (slope - value * others)
                z[i] = z[i] - step
                if step.size > 1e-13 * z[i].size { moving = true }
            }
            if !moving { break }
        }
        return z.map { Complex(re: $0.re * scale, im: $0.im * scale) }
    }
}

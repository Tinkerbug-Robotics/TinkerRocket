//
//  RocketUpdatePlan.swift
//  TinkerRocketApp
//
//  The rules of a whole-rocket update: the out computer and the flight
//  computer from one package, in one run (docs/plans/rocket-firmware-bundle.md).
//  Pure decisions only; RocketUpdateSession runs them. Android twin:
//  core/session RocketUpdatePlan.kt. Both suites run the same case table,
//  tests_cpp/fixtures/app_behavior/rocket_update.json, so change the two
//  together.
//
//  Why there is an order at all. The flight computer's image reaches it
//  through the out computer, and the out computer is the end built to
//  tolerate the other being older: its config-report parser accepts every
//  older version because "an OC updated ahead of its FC is the normal OTA
//  order". A new flight computer behind an old out computer refuses the pyro
//  and flight stabilization settings the old one sends. So while the two disagree, the
//  out computer must be the newer one: an upgrade flashes it first, a
//  downgrade flashes the flight computer first.
//

import Foundation

/// One of the rocket's two processors.
nonisolated enum RocketComputer: String, Equatable, Codable, CaseIterable {
    case outComputer = "oc"
    case flightComputer = "fc"

    var name: String {
        switch self {
        case .outComputer:    return "out computer"
        case .flightComputer: return "flight computer"
        }
    }
}

/// The two versions a run is putting on the rocket: each image's own
/// `esp_app_desc_t.version`.
nonisolated struct RocketUpdateTarget: Equatable, Codable {
    let ocVersion: String
    let fcVersion: String

    func version(of computer: RocketComputer) -> String {
        computer == .outComputer ? ocVersion : fcVersion
    }
}

/// Why a run will not start. The raw value is the case table's name for it.
nonisolated enum RocketUpdateRefusal: String, Equatable {
    case notConnected
    case baseStation
    case noTelemetry
    case inFlight
    case pyroArmed
    case lowBattery
    /// A base station only: a rocket it hears is in flight (#2157, GAP-U2).
    case heardInFlight

    /// Written for the person at the rocket.
    func message(soc: Float?, battery: BatteryCode = .percent, volts: Float? = nil) -> String {
        switch self {
        case .notConnected: return "Connect to the board first."
        case .baseStation:  return "A base station has no flight computer to update with it."
        case .noTelemetry:  return "Waiting for the board's first telemetry."
        case .inFlight:     return "The rocket reports that it is in flight."
        // The flight computer raises its arm line only around a firing pulse,
        // and docs/glossary.md has FIRING for that, not "armed".
        case .pyroArmed:    return "A channel is firing now."
        case .heardInFlight: return "A rocket the base station hears is in flight."
        case .lowBattery where battery != .percent:
            // A LiFePO4 pack has no percentage to go by.
            return "The battery is at " + (volts.map { String(format: "%.2f V", $0) } ?? "low")
                + String(format: ". Charge it above %.1f V first.", battery.type.readyVolts)
        case .lowBattery:
            let pct = soc.map { "\(Int($0.rounded())) %" } ?? "low"
            return "The battery is at \(pct). Charge it above "
                + "\(Int(RocketUpdatePlan.minBatteryPercent)) % first."
        }
    }
}

/// Two picked images sorted into the out computer's and the flight
/// computer's, or the reason they are not a pair.
nonisolated enum RocketUpdatePairing: Equatable {
    case pair(oc: Int, fc: Int)          // indices into the images given
    case refuse(RocketUpdatePairRefusal)
}

nonisolated enum RocketUpdatePairRefusal: String, Equatable {
    case notTwo
    case notFirmware
    case noOutComputer
    case noFlightComputer
    case differentCommits

    var message: String {
        switch self {
        case .notTwo:
            return "Choose exactly two files: the out computer's .bin and the flight computer's .bin."
        case .notFirmware:
            return "One of the files is not a firmware file. Choose the .trfw file of a release, "
                + "or its two .bin files."
        case .noOutComputer:
            return "Neither file is the out computer's firmware."
        case .noFlightComputer:
            return "Neither file is the flight computer's firmware."
        case .differentCommits:
            return "The two files are not from the same release. Choose two files from one release."
        }
    }
}

nonisolated enum RocketUpdatePlan {

    /// Below this state of charge a run does not start. A first guess, to be
    /// set on the bench (plan, open question 4). Unknown charge does not block.
    static let minBatteryPercent: Float = 30

    enum Mode: String, Equatable {
        /// The user asked for an update: both computers, always, even one
        /// that already runs its image.
        case full
        /// Finish a run that stopped partway: only the computers not yet on
        /// the target.
        case finish
    }

    // MARK: - Version stamps

    /// The commit a version stamp names: everything before the first `-` or
    /// `+` (`eb631a18-v10+20261209-1141` → `eb631a18`). The same rule as
    /// FirmwareStamp.gitSha. nil for an empty stamp or the out computer's
    /// "unknown" (flight computer unreachable).
    static func commit(of version: String) -> String? {
        let v = version.trimmingCharacters(in: .whitespaces)
        guard isKnown(v) else { return nil }
        let sha = v.prefix { $0 != "-" && $0 != "+" }
        return sha.isEmpty ? nil : String(sha)
    }

    /// The build time a stamp carries, `+yyyymmdd-hhmm` → `yyyymmddhhmm`,
    /// which sorts as time. nil when the stamp has none.
    static func buildStamp(of version: String) -> String? {
        guard let plus = version.firstIndex(of: "+") else { return nil }
        let tail = version[version.index(after: plus)...]
        let digits = tail.filter { $0 != "-" }
        guard digits.count == 12, digits.allSatisfy(\.isNumber) else { return nil }
        return String(digits)
    }

    /// A version a computer actually reported: not empty and not the out
    /// computer's "unknown" placeholder for a flight computer it cannot reach.
    static func isKnown(_ version: String) -> Bool {
        let v = version.trimmingCharacters(in: .whitespaces)
        return !v.isEmpty && v.lowercased() != "unknown"
    }

    // MARK: - Order

    /// Which computers a run flashes, in order.
    ///
    /// The out computer goes first unless this is a downgrade: the out
    /// computer's image is older than what it runs now, by build time. A
    /// flight computer that has not reported a version cannot go first
    /// (it may be off, silent or in rescue mode), so the out computer does.
    static func steps(target: RocketUpdateTarget,
                      runningOC: String,
                      runningFC: String,
                      mode: Mode) -> [RocketComputer] {
        var order: [RocketComputer] = [.outComputer, .flightComputer]
        if isKnown(runningFC),
           let image = buildStamp(of: target.ocVersion),
           let running = buildStamp(of: runningOC),
           image < running {
            order = [.flightComputer, .outComputer]
        }
        guard mode == .finish else { return order }
        return order.filter { c in
            let running = c == .outComputer ? runningOC : runningFC
            return running != target.version(of: c)
        }
    }

    /// The computers still owed their image by a run that was started, or
    /// empty when there is no such run or both are on its versions.
    static func unfinished(pending: RocketUpdateTarget?,
                           runningOC: String,
                           runningFC: String) -> [RocketComputer] {
        guard let pending else { return [] }
        return steps(target: pending, runningOC: runningOC, runningFC: runningFC, mode: .finish)
    }

    // MARK: - Holding settings back

    /// Whether the app must send the rocket no settings now.
    ///
    /// From the moment a run starts until both computers run its versions.
    /// Between the two steps the computers disagree, and a pyro config the
    /// new out computer saves is one the old flight computer refuses. A run
    /// that stopped partway keeps holding until it is finished or discarded.
    /// A mismatch with no run behind it (a bench pairing on purpose) does not
    /// hold: nothing here can tell it from a deliberate one.
    static func holdsSettings(pending: RocketUpdateTarget?,
                              runActive: Bool,
                              runningOC: String,
                              runningFC: String) -> Bool {
        if runActive { return true }
        return !unfinished(pending: pending, runningOC: runningOC, runningFC: runningFC).isEmpty
    }

    // MARK: - Starting

    /// Why a run may not start now, or nil when it may.
    static func startRefusal(isConnected: Bool,
                             isBaseStation: Bool,
                             hasTelemetry: Bool,
                             state: String,
                             pyroArmed: Bool,
                             soc: Float?,
                             battery: BatteryCode = .percent,
                             volts: Float? = nil) -> RocketUpdateRefusal? {
        guard isConnected else { return .notConnected }
        guard !isBaseStation else { return .baseStation }
        guard hasTelemetry else { return .noTelemetry }
        // The firmware refuses an update in flight too (#1106); saying so
        // here keeps a run from starting only to fail at its first step.
        if state == "INFLIGHT" { return .inFlight }
        if pyroArmed { return .pyroArmed }
        if battery != .percent {
            if let volts, volts < battery.type.readyVolts { return .lowBattery }
        } else if let soc, soc < minBatteryPercent { return .lowBattery }
        return nil
    }

    // MARK: - Starting one computer, or a base station

    /// Why a one-computer Flash may not start now, or nil when it may (#2157,
    /// GAP-U2). The cases both apps share are in
    /// tests_cpp/fixtures/app_behavior/update_and_scan_checks.json.
    ///
    /// A rocket's board goes by the whole-board rules above, in flight,
    /// firing and battery, but does not wait for telemetry: this is the way to
    /// repair a board that sends none, and the board refuses by itself what it
    /// must. A base station has no flight or pyro state of its own. It goes by
    /// the rockets it hears (`heardInFlight`, see `HeardFlight`) and by its own
    /// battery (`baseSoc`); the rocket's `state`, `pyroArmed` and `soc` in its
    /// telemetry are the followed rocket's, and say nothing of it.
    static func computerStartRefusal(isConnected: Bool,
                                     isBaseStation: Bool,
                                     state: String,
                                     pyroArmed: Bool,
                                     soc: Float?,
                                     battery: BatteryCode = .percent,
                                     volts: Float? = nil,
                                     heardInFlight: Bool,
                                     baseSoc: Float?) -> RocketUpdateRefusal? {
        guard isBaseStation else {
            return startRefusal(isConnected: isConnected, isBaseStation: false, hasTelemetry: true,
                                state: state, pyroArmed: pyroArmed, soc: soc,
                                battery: battery, volts: volts)
        }
        guard isConnected else { return .notConnected }
        // The base station refuses it too (`bsOtaVeto`): its restart would
        // drop the rocket's packets and its log.
        if heardInFlight { return .heardInFlight }
        if let baseSoc, baseSoc < minBatteryPercent { return .lowBattery }
        return nil
    }

    /// Whether the app asks about connected charges before it flashes. A base
    /// station has no pyro channels.
    static func asksAboutCharges(isBaseStation: Bool) -> Bool { !isBaseStation }

    // MARK: - Pairing two picked files

    /// Sort two images into the out computer's and the flight computer's.
    /// `projects` and `versions` are each image's `esp_app_desc_t` fields,
    /// nil for a file that is not an ESP-IDF image. Whether each image fits
    /// THIS rocket's boards is EspImage.check's job, run on each afterwards.
    static func pair(projects: [String?], versions: [String?]) -> RocketUpdatePairing {
        guard projects.count == 2, versions.count == 2 else { return .refuse(.notTwo) }
        guard projects.allSatisfy({ $0 != nil }) else { return .refuse(.notFirmware) }
        guard let oc = projects.firstIndex(of: EspImage.projectOC) else {
            return .refuse(.noOutComputer)
        }
        guard let fc = projects.firstIndex(of: EspImage.projectFC), fc != oc else {
            return .refuse(.noFlightComputer)
        }
        let ocCommit = versions[oc].flatMap(commit(of:))
        let fcCommit = versions[fc].flatMap(commit(of:))
        guard let a = ocCommit, let b = fcCommit, a == b else {
            return .refuse(.differentCommits)
        }
        return .pair(oc: oc, fc: fc)
    }
}

/// The words of an update that the whole board and one computer share (#2157,
/// GAP-U2). Android twin: RocketUpdateText in RocketUpdatePlan.kt.
nonisolated enum RocketUpdateText {
    /// Asked before the whole board is updated.
    static let boardTitle = "Update the board?"

    /// Asked before one of a rocket's computers is flashed.
    static func title(for computer: RocketComputer) -> String { "Update the \(computer.name)?" }

    static let question = "Keep the rocket on, keep the phone next to the rocket, and don't connect "
        + "any charges."
    static let chargeUnknown = "The battery's charge is not reported. Make sure it is charged."
    static let confirm = "Update"
    static let cancel = "Cancel"

    /// The sentence for a board that refused the update by itself. `err` is
    /// the word in its ota_status frame (`OtaVetoPolicy`, `bsOtaVeto`). nil for
    /// a word this app has no sentence for.
    static func boardRefusal(err: String?, isBaseStation: Bool) -> String? {
        switch err {
        case "inflight_refused" where isBaseStation:
            // The base station holds on to a rocket that restarted in flight
            // too, so this does not say "is in flight".
            return "The base station refused the update: a rocket it heard in flight has not "
                + "reported landing. Nothing was installed. Update it after the rocket has landed."
        case "inflight_refused":
            return "The board refused the update: the rocket is in flight. Nothing was installed. "
                + "Update it after the rocket has landed."
        case "pyro_armed":
            return "The board refused the update: a channel is firing now. Nothing was installed. "
                + "Try again."
        default:
            return nil
        }
    }
}

//
//  LoraDot.swift
//  TinkerRocketApp
//
//  The LoRa dot of the Readiness card, there while a base station is connected
//  (user, 2026-12-28): whether that base station hears the rocket on screen.
//  The one dot that comes from the links and not from the rocket's frame, so it
//  is put between the others here and is none of `sensorHealthRows`.  It never
//  touches the verdict: without the radio the rocket flies all the same.
//
//  Android twin: LoraDot.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json ("lora"), words included.
//

import Foundation

enum LoraDot: Equatable {
    case hears
    case lastHeard(secAgo: TimeInterval)
    case neverHeard
    /// LoRa Telemetry is switched off on the rocket.
    case switchedOff
    /// It reports that it has no LoRa region, and then sends nothing.
    case noRegion
    /// The base station looks for radio noise and hears no rocket meanwhile.
    case scanning
    case flightComputerOff
    /// The board has yet to say which rocket it is.
    case notIdentified
    /// The base station has gone while the dot's page is open.
    case noBaseStation

    static let name = "LoRa"

    var state: TelemetryData.SensorHealth {
        switch self {
        case .hears:                                                        return .ok
        case .lastHeard, .neverHeard, .switchedOff, .noRegion:              return .degraded
        case .scanning, .flightComputerOff, .notIdentified, .noBaseStation: return .na
        }
    }

    /// The card's dots with this one among them, right after GNSS.
    func among(_ rows: [TelemetryData.SensorHealthRow]) -> [TelemetryData.SensorHealthRow] {
        let at = rows.firstIndex { $0.name == "GNSS" }.map { $0 + 1 } ?? rows.count
        return rows[..<at] + [.init(name: Self.name, state: state)] + rows[at...]
    }

    /// What a tap on it opens.
    var detail: DotDetail {
        let (why, fix) = words
        return DotDetail(title: "Radio Link", why: why, fix: fix, flight: state == .ok ? "" : Self.flight)
    }

    private static let flight = "Without the radio link the rocket still flies, fires its enabled channels and records"
        + " its log as usual. But there are no voice callouts, and once it is out of Bluetooth range the phone gets no"
        + " live data and no new position, so the app cannot lead you to it after landing."

    private var words: (why: String, fix: String) {
        let look = "Give the base station a clear view of the rocket, and check the antennas of both."
        switch self {
        case .hears:
            return ("It is good now.", "")
        case .lastHeard(let sec):
            return ("The base station last heard this rocket \(RocketFreshness.ageText(sec)) ago.", look)
        case .neverHeard:
            return ("The base station has not heard this rocket yet.",
                    look + " If that does not help, check the network and the frequency in Settings.")
        case .switchedOff:
            return ("LoRa Telemetry is switched off, so the rocket sends nothing over the radio.",
                    "Switch it on in Settings › Radio Link.")
        case .noRegion:
            return ("The rocket has no LoRa region yet, so its radio is off and it sends nothing.",
                    "It gets one when its GNSS finds its position, or from this phone's location."
                        + " You can also pick one in Settings › Radio Link.")
        case .scanning:
            return ("The base station is checking the band for radio noise, and hears no rocket until it is done.",
                    "Wait for it to finish.")
        case .flightComputerOff:
            return ("The flight computer is off, so the rocket sends no telemetry.", "Power it on to check the radio.")
        case .notIdentified:
            return ("The board has not said yet which rocket it is, so the app cannot tell whether the base station"
                        + " hears it.", "")
        case .noBaseStation:
            return ("The base station is not connected to the phone any more, so the app cannot tell whether it hears"
                        + " the rocket.", "Connect the base station again.")
        }
    }
}

extension RocketSubject {
    /// By the same frames and ages as the LoRa bar (`radioFrame`) and the base
    /// station's line (`heardSlot`), so the three agree.  Those come first: a
    /// rocket heard a second ago is heard, whatever else would explain silence.
    func loraDot(by baseStation: BLEDevice, now: Date) -> LoraDot {
        if let direct, DisplayPhase.of(direct.telemetry, relayed: false) == .off { return .flightComputerOff }
        guard key != nil else { return .notIdentified }
        if radioFrame(by: baseStation, now: now) != nil { return .hears }
        if direct?.rocketConfig?.loraTxDisabled == true { return .switchedOff }
        if direct?.rocketConfig?.loraRegion == LoraRegion.none { return .noRegion }
        if BaseScanCopy.detail(secondsLeft: baseStation.telemetry.bs_scan_s) != nil { return .scanning }
        guard let remote = relays.first(where: { $0.baseStation === baseStation })?.remote else { return .neverHeard }
        return .lastHeard(secAgo: now.timeIntervalSince(remote.lastSeen))
    }
}

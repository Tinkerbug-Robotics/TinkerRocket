//
//  DotDetail.swift
//  TinkerRocketApp
//
//  What a health dot's page says when the dot is not green: why, what to do,
//  and what it means for a flight flown like this (user, 2026-12-28).
//
//  Why and what to do are the verdict's own reason where it has one
//  (`PadVerdict.Reason`), so the page and the bar cannot disagree. The Mag and
//  GNSS IMU dots never hold the rocket back, so they have their words here.
//  What each means for the flight is what the flight computer does without it.
//
//  Android twin: DotDetail.kt. Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json ("dots"), words included.
//

import Foundation

struct DotDetail: Equatable {
    let title: String
    let why: String
    /// "" where there is nothing to do.
    let fix: String
    /// "" for a dot that is green (again).
    let flight: String

    static let whyTitle = "Why"
    static let fixTitle = "What to Do"
    /// Over `flight`.
    static func flightTitle(_ state: TelemetryData.SensorHealth) -> String {
        state == .na ? "In Flight" : "If You Fly Anyway"
    }

    /// The dot's colour in a word, for VoiceOver.
    static func word(_ state: TelemetryData.SensorHealth) -> String {
        switch state {
        case .ok:       return "Good"
        case .degraded: return "Orange"
        case .bad:      return "Red"
        case .na:       return "Gray"
        }
    }

    /// A green dot has nothing to explain.
    static func opens(_ row: TelemetryData.SensorHealthRow) -> Bool { row.state != .ok }

    static func of(_ row: TelemetryData.SensorHealthRow, in t: TelemetryData, relayed: Bool,
                   known: PadVerdict.Known) -> DotDetail {
        let title = title(row.name)
        // The page stays open while the dot turns green.
        if row.state == .ok {
            return DotDetail(title: title, why: "It is good now.", fix: "", flight: "")
        }
        let pyro = row.name.hasPrefix("Pyro")
        // The one gray "Pyro" stands for every channel.
        let reasons = PadVerdict.padReasons(t, relayed: relayed, known: known).filter { reason in
            guard let about = reason.about else { return false }
            return about == row.name || (pyro && about == "Pyro") || (row.name == "Pyro" && about.hasPrefix("Pyro"))
        }
        let own = words(row, t, known)
        return DotDetail(title: title,
                         why: reasons.isEmpty ? own.why : reasons.map(\.why).joined(separator: " "),
                         fix: reasons.isEmpty ? own.fix : reasons.map(\.fix).filter { !$0.isEmpty }.joined(separator: " "),
                         flight: flight(row, t, known, itself: reasons.contains { $0.about == row.name }))
    }

    private static func title(_ dot: String) -> String {
        switch dot {
        case "Pyro":     return "Pyro Channels"
        case "Storage":  return "Flight Log Storage"
        case "Mag":      return "Magnetometer"
        case "Nav":      return "Navigation Filter"
        case "GNSS IMU": return "GNSS Board's IMU"
        case "Baro":     return "Barometer"
        default:         return dot.hasPrefix("Pyro ") ? "Pyro Channel " + dot.dropFirst(5) : dot
        }
    }

    /// Of a dot the verdict has no reason for.
    private static func words(_ row: TelemetryData.SensorHealthRow, _ t: TelemetryData,
                              _ known: PadVerdict.Known) -> (why: String, fix: String) {
        switch (row.name, row.state) {
        case ("Pyro", _):
            return ("No pyro channel is enabled. Many rockets fly that way.",
                    "To use one, enable it in Settings › Pyro Channels.")
        case (let name, .degraded) where name.hasPrefix("Pyro "):
            return ("On USB power alone every pyro channel reads as connected, so this says nothing about the charge.",
                    "Connect the flight battery.")
        case ("Mag", .degraded):
            // Two things turn it orange (flight computer, SH_MAG_SHIFT): a field
            // whose strength is not the model's for this place, and no reading
            // for half a second. A calibration alone does not make it green.
            switch known.magCalibrated {
            case false?:
                return ("The board has no magnetometer calibration, so the flight computer does not trust its heading.",
                        "Calibrate it in Settings › Calibration › Magnetometer, with the rocket assembled as it will fly.")
            case true?:
                return ("The board is calibrated, but the strength of the magnetic field it measures does not match"
                            + " Earth's field at this place, or its readings have stopped. Steel or a magnet nearby can cause"
                            + " that, and so can anything added to the rocket since it was calibrated.",
                        "Move the rocket away from cars, tools, steel tables and speakers, and watch this dot. If it stays"
                            + " orange, calibrate again in Settings › Calibration › Magnetometer, with the rocket assembled as it will fly.")
            case nil:
                return ("The strength of the magnetic field it measures does not match Earth's field at this place, or its"
                            + " readings have stopped. The board may not be calibrated, or steel or a magnet may be near.",
                        "Move the rocket away from cars, tools, steel tables and speakers, and watch this dot. If it stays"
                            + " orange, calibrate it in Settings › Calibration › Magnetometer, with the rocket assembled as it will fly.")
            }
        case ("Mag", .bad):
            return ("The magnetometer does not answer.",
                    "Restart the flight computer. If the dot stays red, the board may have a fault.")
        case ("GNSS IMU", _):
            return (row.detail ?? "", "")
        default:
            return ("The board does not report it.", "")
        }
    }

    private static let noBattery =
        "Without the flight battery no channel can fire, and the board goes off when USB is unplugged."

    /// What the flight computer does without it. `itself`: one of the reasons
    /// is this dot's own.
    private static func flight(_ row: TelemetryData.SensorHealthRow, _ t: TelemetryData, _ known: PadVerdict.Known,
                               itself: Bool) -> String {
        func steering(_ sentence: String) -> String { known.steers ? " " + sentence : "" }
        switch row.name {
        case "Pyro":
            return "The board fires no charge, so the parachute has to open some other way, such as the motor's ejection"
                + " charge."
        case let name where name.hasPrefix("Pyro "):
            if !itself && known.pyroSettings == .onBoard { return noBattery }
            return itself
                ? "If this stays, CH\(name.dropFirst(5)) will not fire. If it opens a parachute, the rocket comes down"
                    + " without it."
                : "The channels fire by the settings the board already has, which are not this rocket's."
        case "Battery":
            if t.batteryHighAdvisoryText != nil {
                return "The board is built for a 2S pack. Firing a channel from a higher one can damage it."
            }
            switch row.state {
            case .degraded where t.isNotItsBatteryType:
                return "The board goes by the limits of a LiFePO4 pack, so this pack can run nearly empty and still read"
                    + " OK."
            case .degraded:
                return "Little is left in the pack, and it falls further while the rocket waits. Under"
                    + " \(PadVerdict.voltsText(t.batteryCode.type.minVolts)), firing a channel can switch the board off for"
                    + " the rest of the flight."
            case .bad:
                return "Firing a channel can switch the board off, and the pack may be too low for it to come back on."
                    + " Later channels may then not fire, and the flight log may end there."
            case .na, .ok:
                return noBattery
            }
        case "Storage":
            return "Launch, apogee and the channels work as usual. " + (row.state == .bad
                ? "The board keeps no log of the flight."
                : "Only the end of a long flight's log may be missing.")
        case "GNSS":
            // Neither gets a fix by waiting.
            let gone = t.noGnssReason == .noAnswer || t.noGnssReason == .leftOut
            if row.state == .degraded && !gone {
                return "The position can be wrong, and so can the place the app leads you to after landing. Launch is found"
                    + " without GNSS, and apogee by the barometer and the IMU as well."
            }
            return "Launch and apogee are found by the barometer and the IMU. But " + (gone ? "" : "until there is a fix ")
                + "the app has no position, so it cannot lead you to the rocket after landing."
                + steering("Flight stabilization stays off.")
        case "Mag":
            return "You can fly like this: launch, apogee and the channels do not use the magnetometer. The direction the"
                + " rocket points can be wrong in the app and the flight log."
                + steering("Flight stabilization stays off for the whole flight, because it needs a heading it can trust.")
        case "Nav":
            return "Position, speed and tilt can be wrong in the app and the flight log. Launch is found without the"
                + " navigation filter, and so is apogee, by the barometer, GNSS and the IMU."
                + steering("Flight stabilization may stay off.")
        case "Mounting":
            return "If the board still sits as it did, nothing changes. If it has moved, the rocket's tilt is wrong, which"
                + " can also mislead the IMU about apogee."
        case "GNSS IMU":
            return "You can fly like this. In a hard boost the GNSS board may lose satellites sooner, so the position can"
                + " be missing or wrong until it has them back."
        case "IMU":
            return "Launch is then found late, by the barometer alone, and apogee without the IMU. A channel may fire late or"
                + " not at all."
        case "Baro":
            return "Apogee is then found by the IMU and GNSS alone. A channel set to an altitude goes by the GNSS height, and"
                + " may not fire without a good fix."
        default:
            return ""
        }
    }
}

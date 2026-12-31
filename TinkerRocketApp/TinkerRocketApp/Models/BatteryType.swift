//
//  BatteryType.swift
//  TinkerRocketApp
//
//  What a rocket's 2S pack is, and what the app says of it (#2157). The out
//  computer measures the pack and judges it (BatteryType.h); the app keeps the
//  setting with the rocket, words the Charge reading, and says why a battery is
//  red or orange. Pure. Android twin: BatteryType.kt.
//
//  The limits and the texts are written down once, in
//  tests_cpp/fixtures/app_behavior/battery_types.json: the firmware and both
//  apps are tested against it.
//

import Foundation

/// The setting (BLE cmd 88, the readback's "bty").
nonisolated enum BatteryType: UInt8, CaseIterable {
    case lipo = 0      // LiPo or Li-ion, the default
    case lifepo4 = 1

    /// In the settings, and wherever the app names one.
    var name: String { self == .lipo ? "LiPo or Li-ion" : "LiFePO4" }

    /// The out computer's lines: green from `readyVolts`, "Do not fly" under
    /// `minVolts`, and over `checkTypeVolts` it is no pack of this type.
    var readyVolts: Float { self == .lipo ? 7.2 : 6.5 }
    var minVolts: Float { self == .lipo ? 7.0 : 6.4 }
    var checkTypeVolts: Float? { self == .lipo ? nil : 7.4 }
}

/// What a telemetry frame says of the pack's type ("btp"): a LiFePO4 pack has no
/// percentage, so its frame names the type in place of "soc".
nonisolated enum BatteryCode: Int {
    /// A percentage: a LiPo or Li-ion pack, or firmware from before the setting.
    case percent = 0
    case lifepo4 = 1
    /// ... on a board that needs more than such a pack rests at to switch on.
    case lifepo4Unfit = 2

    var type: BatteryType { self == .percent ? .lipo : .lifepo4 }

    /// A base station from before the setting passes the charge field on as it
    /// is: "soc" -100 or -101, which no percentage reaches.
    static func ofSoc(_ soc: Float?) -> BatteryCode {
        guard let soc, soc <= -99.5 else { return .percent }
        return soc > -100.5 ? .lifepo4 : .lifepo4Unfit
    }
}

nonisolated enum BatteryText {
    typealias Health = TelemetryData.SensorHealth

    static let checkType = "Check Type"

    /// Degraded under this is a pack that runs low, over it one that is not of
    /// the type: the relayed voltage is rounded, so near a line it may lie on
    /// the other side than the one the board judged by.
    private static let betweenLines: Float = 7.0

    /// Under this the board measures no pack, only the USB supply.
    private static let noPackVolts: Float = 5.5

    /// Over this no 2S pack (pack_overvoltage_policy.h).
    private static let tooHighVolts: Float = 9.0

    /// What the board says of this voltage once its flight computer is on:
    /// off, it says nothing (BatteryType.h, shBatteryState).
    static func judged(code: BatteryCode, volts: Float?) -> Health {
        guard let volts, volts >= noPackVolts else { return .na }
        let t = code.type
        if code == .lifepo4Unfit || volts > tooHighVolts || volts < t.minVolts { return .bad }
        return volts >= t.readyVolts && volts <= t.checkTypeVolts ?? tooHighVolts ? .ok : .degraded
    }

    /// The Charge reading of a LiFePO4 pack. nil: no voltage to go by.
    static func charge(code: BatteryCode, volts: Float?, health: Health) -> String? {
        guard code != .percent, let volts else { return nil }
        if code == .lifepo4 {
            switch health {
            case .ok:       return "OK"
            case .degraded: return volts > betweenLines ? checkType : "Low"
            case .bad:      return volts > betweenLines ? checkType : "Empty"
            case .na:       break   // the flight computer is off: by the voltage
            }
        }
        let t = BatteryType.lifepo4
        if let over = t.checkTypeVolts, volts > over { return checkType }
        return volts >= t.readyVolts ? "OK" : volts >= t.minVolts ? "Low" : "Empty"
    }

    /// Why the battery is red or orange, where the color alone would mislead,
    /// and a low LiPo while the flight computer is off, when nothing judges it:
    /// a board left on its pack runs that flat. nil: nothing to add. Quiet in
    /// flight, where nobody can change the pack.
    static func advisory(code: BatteryCode, volts: Float?, health: Health, state: String,
                         flightComputerOff: Bool, family: BoardFamily?) -> String? {
        guard let volts, state != "INFLIGHT" else { return nil }
        switch code {
        case .percent:
            guard flightComputerOff, health == .na, volts >= noPackVolts, volts < BatteryType.lipo.minVolts
            else { return nil }
            // Rounded down: 6.97 V must not read as the 7.0 V it is under.
            return String(format: "Battery %.1f V is low. Charge it or unplug it.",
                          (Double(volts) * 10 + 0.01).rounded(.down) / 10)
        case .lifepo4Unfit:
            return unfit(family: family)
        case .lifepo4:
            guard charge(code: code, volts: volts, health: health) == checkType else { return nil }
            return notLifepo4 + " " + checkTheType
        }
    }

    static let notLifepo4 = "This is not a LiFePO4 pack: its voltage is too high for one."
    static let checkTheType = "Check the battery type in the rocket's settings."

    /// "slp": the board was gone because it went to sleep on a nearly empty
    /// LiPo (the out computer's pack_sleep_policy.h).
    static let slept = "This board switched itself off to save the battery, which was under 6.4 V."

    /// LiFePO4 is set, and the board does not start on such a pack.
    static func unfit(family: BoardFamily?) -> String {
        family == .beetle
            ? "This Beetle needs about 7.0 V to start, and a LiFePO4 pack rests at about 6.6 V. Use a LiPo or Li-ion pack, or a Beetle V4."
            : "This board may not start on a LiFePO4 pack, which rests at about 6.6 V. Use a LiPo or Li-ion pack."
    }

    /// Under the setting. `code`: what the connected board says of the pack.
    static func settingFooter(_ type: BatteryType, code: BatteryCode, family: BoardFamily?) -> String {
        switch type {
        case .lipo:
            return "The charge is worked out from the pack's voltage. Do not fly under 7.0 V."
        case .lifepo4:
            return code == .lifepo4Unfit ? unfit(family: family)
                : "A LiFePO4 pack rests at about 6.6 V for most of its charge, so the app cannot show how full it is. "
                    + "Charge it before each flying day."
        }
    }

    /// The pre-flight checklist's reason to wait for the pack: USB is about 5 V.
    static func needsFlightBattery(_ type: BatteryType) -> String {
        String(format: "Needs the flight battery (%.1f V or more)", type.minVolts)
    }
}

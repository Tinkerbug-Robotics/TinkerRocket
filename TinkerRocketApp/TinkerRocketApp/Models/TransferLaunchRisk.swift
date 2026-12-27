//
//  TransferLaunchRisk.swift
//  TinkerRocketApp
//
//  #2157 E5: what a file download or delete on a powered rocket costs if it
//  launches meanwhile. Android twin: TransferLaunchRisk.kt. Both suites run
//  tests_cpp/fixtures/app_behavior/transfer_launch_risk.json.
//
//  While it serves the phone, an out computer with firmware from before E5 does
//  not hear the flight computer. A launch then is not recorded. On a board whose
//  arm needs both computers (the Beetle, and the Mantis from V10 on), the out
//  computer does not give its half either, so no charge fires. Newer firmware
//  ends the transfer at launch and says so with a flag in its storage frame.
//

import Foundation

nonisolated enum TransferLaunchRisk {

    /// Does the app have to say "do not launch" before a download or a delete?
    ///
    /// Not after a landing: the rocket has to be powered off and on again before
    /// it can launch. Not in flight either: the board refuses both then.
    /// `hearsLaunch` is nil while the board has sent no storage frame, which a
    /// live link brings within 3 s.
    static func warns(baseStation: Bool, hasReceivedTelemetry: Bool, pwrPinOn: Bool,
                      state: String, hearsLaunch: Bool?) -> Bool {
        guard !baseStation, hasReceivedTelemetry, pwrPinOn else { return false }
        guard state != "LANDED", state != "INFLIGHT" else { return false }
        return hearsLaunch != true
    }

    /// Do this board's charges need the out computer's half of the arm
    /// (config::ARM_CONSENT_PIN)? Sources in the order of `BoardFamily.of`. A
    /// board that names no revision counts as one that does.
    static func armNeedsConsent(fcBoard: String?, ocBoard: String?,
                                fcFirmware: String?, ocFirmware: String?) -> Bool {
        let revision = [fcBoard, ocBoard,
                        fcFirmware.flatMap(EspImage.boardSuffix(of:)),
                        ocFirmware.flatMap(EspImage.boardSuffix(of:))]
            .first { BoardFamily(revision: $0) != nil } ?? nil
        guard let revision, BoardFamily(revision: revision) == .mantis else { return true }
        let digits = revision.trimmingCharacters(in: .whitespaces).dropFirst().prefix { $0.isNumber }
        return (Int(digits) ?? firstMantisWithConsent) >= firstMantisWithConsent
    }

    private static let firstMantisWithConsent = 10

    static let downloadTitle = "Do not launch during the download"

    static func downloadText(armNeedsConsent: Bool) -> String {
        "The rocket is on, and this board's firmware can't hear a launch while it sends a file. "
            + "If it launches, "
            + (armNeedsConsent ? "no charge can fire until the download ends, and the flight is not recorded. "
                               : "the flight is not recorded. ")
            + "Updating the firmware removes this limit."
    }

    /// Goes under the question whether to delete.
    static func deleteText(armNeedsConsent: Bool) -> String {
        "Do not launch until this is done: the board can't hear a launch meanwhile, "
            + (armNeedsConsent ? "and no charge can fire." : "and the flight would not be recorded.")
    }

    /// After the fact, when the board reports a launch it did not hear (#1271).
    static func missedLaunchText(armNeedsConsent: Bool) -> String {
        "The rocket launched during a file transfer. "
            + (armNeedsConsent ? "No charge could fire until the transfer ended, so treat its charges as live. " : "")
            + "That flight's data can't be recovered."
    }
}

extension BLEDevice {
    /// Say "do not launch" before a download or a delete on this board?
    var warnsOfLaunchDuringTransfer: Bool {
        TransferLaunchRisk.warns(baseStation: isBaseStation, hasReceivedTelemetry: hasReceivedTelemetry,
                                 pwrPinOn: telemetry.pwr_pin_on, state: telemetry.state,
                                 hearsLaunch: rocketStorage?.hearsLaunch)
    }

    var armNeedsConsent: Bool {
        TransferLaunchRisk.armNeedsConsent(fcBoard: fcBoardRev, ocBoard: ocBoardRev,
                                           fcFirmware: fcFirmwareVersion, ocFirmware: firmwareVersion)
    }
}

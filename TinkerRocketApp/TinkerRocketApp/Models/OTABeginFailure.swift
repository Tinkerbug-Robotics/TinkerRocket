//
//  OTABeginFailure.swift
//  TinkerRocketApp
//
//  What the update says when the flight computer does not answer the start in
//  time.  Android twin: OtaBeginFailure in core/session.  The other units'
//  sentence, and the rest of an update's failures, are in UpdateFailureText.
//
//  The firmware screen stays reachable while the flight computer is booting,
//  stuck or in rescue mode (SettingsAccess.swift), and offers the flight
//  computer as a target the whole time, so this is where the operator learns
//  whether the flight computer answered.  On the relay path the out computer
//  always answers, and a stuck flight computer is exactly the case worth
//  spelling out: it serves updates from its main loop or from rescue mode,
//  never from partway through setup.
//

import Foundation

nonisolated enum OTABeginFailure {
    static func flightComputer(timeoutS: Int) -> String {
        "The flight computer did not answer within \(timeoutS)s. It takes updates once it is "
            + "running, or in rescue mode, but not while it is still starting up. Firmware "
            + "with rescue mode switches to it about two minutes after a stalled start; try "
            + "again then. Older firmware needs a USB flash."
    }
}

//
//  DashboardCard.swift
//  TinkerRocketApp
//
//  The cards under the pinned rows, and their order in each part of the
//  flight.  It changes with the phase only, never because a number did, and
//  Signal is always the card above Pyro (owner, 2026-12-27).  Warnings, when
//  there are any, stand before the first card.
//
//  Android twin: DashboardCard.kt.  Both apps run the orders in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json.
//

import Foundation

enum DashboardCard: String, CaseIterable {
    case rocket, readiness, flight, recovery, signal, pyro, position, battery, recording, summary, tools, power, details

    static func order(in phase: DisplayPhase) -> [DashboardCard] {
        switch phase {
        case .off:
            return [.rocket, .battery, .power, .pyro, .tools, .details]
        case .waiting, .starting, .calibrating, .onPad, .unknown:
            return [.readiness, .signal, .pyro, .position, .battery, .recording, .summary, .tools, .power, .details]
        case .powerOffSent:
            return [.pyro, .details]
        case .boost, .coast:
            return [.flight, .signal, .pyro, .position, .battery, .recording, .tools, .power, .details]
        case .descent, .landed:
            return [.recovery, .signal, .pyro, .summary, .battery, .position, .recording, .tools, .power, .details]
        }
    }
}

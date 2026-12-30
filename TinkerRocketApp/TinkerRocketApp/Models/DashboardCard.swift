//
//  DashboardCard.swift
//  TinkerRocketApp
//
//  The cards under the pinned rows, and their order in each part of the
//  flight.  It changes with the phase only, never because a number did, and
//  Signal is always the card above Pyro (owner, 2026-12-27).  Nothing changes
//  places in the air: Recovery comes on top of the rest once the rocket is
//  down, or not heard any more (owner, 2026-12-30).  Warnings, when there are
//  any, stand before the first card.
//
//  Android twin: DashboardCard.kt.  Both apps run the orders in
//  tests_cpp/fixtures/app_behavior/pinned_rows.json.
//

import Foundation

enum DashboardCard: String, CaseIterable {
    case rocket, readiness, flight, recovery, signal, pyro, position, battery, recording, summary, tools, power, details

    /// - Parameter lost: nobody hears the rocket any more
    ///   (`RocketFreshness.lost`). In the air it counts as down then, as in its
    ///   pinned row: someone will walk to it.
    static func order(in phase: DisplayPhase, lost: Bool = false) -> [DashboardCard] {
        switch phase {
        case .off:
            return [.rocket, .battery, .power, .pyro, .tools, .details]
        case .waiting, .starting, .calibrating, .onPad, .unknown:
            return [.readiness, .signal, .pyro, .position, .battery, .recording, .summary, .tools, .power, .details]
        case .powerOffSent:
            return [.pyro, .details]
        case .boost, .coast, .descent, .landed:
            let flight: [DashboardCard] = [
                .flight, .signal, .pyro, .position, .battery, .recording, .tools, .power, .details,
            ]
            return phase == .landed || lost ? [.recovery] + flight : flight
        }
    }
}

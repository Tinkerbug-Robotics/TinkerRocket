//
//  AgeGrade.swift
//  TinkerRocketApp
//
//  The color of an age on the map: the rocket's last fix, and the landing
//  prediction made from it (#2157, `T05-S1`).  Green under 5 s, yellow under
//  30 s, red from there.
//
//  A rocket that spaces its frames out on the ground (`LoraPadPacing`) is not
//  late between them, so its limits move out with the spacing: green until its
//  next frame is overdue, yellow until it counts as lost.  Without that the map
//  went red between two frames of a rocket that was answering on time.
//
//  Android twin: AgeGrade.kt.  The cases are in
//  tests_cpp/fixtures/app_behavior/map_plate.json.
//

import Foundation
import SwiftUI

enum AgeGrade: String {
    case fresh, aging, old

    static let freshS: Double = 5
    static let oldS: Double = 30

    /// `padGapMs`: the spacing the rocket keeps right now; 0 = the usual rate.
    static func of(ageS: Double, padGapMs: Int = 0) -> AgeGrade {
        let paced = LoraPadPacing.isPaced(gapMs: padGapMs)
        let fresh = paced ? max(freshS, Double(LoraPadPacing.staleAfterMs(gapMs: padGapMs)) / 1000) : freshS
        let old = paced ? Double(LoraPadPacing.lostAfterMs(gapMs: padGapMs)) / 1000 : oldS
        if ageS < fresh { return .fresh }
        return ageS < old ? .aging : .old
    }

    var color: Color {
        switch self {
        case .fresh: return .green
        case .aging: return .yellow
        case .old:   return .red
        }
    }
}

//
//  Haptics.swift
//  TinkerRocketApp
//
//  A short vibration when a tap that does something was taken (#2157
//  `GAP-E15`): with gloves on, in sunlight, or looking up at the rocket, the
//  screen alone does not say that the phone took it.
//
//  Which taps, and how strongly, is shared with Android: Haptics.kt, and the
//  cases in tests_cpp/fixtures/app_behavior/voice_alerts.json ("taps").
//

import UIKit

enum Haptics {

    enum Kind: String {
        /// The tap was taken.
        case tap
        /// The same, for what fires, powers or launches.
        case firm
        /// Not a tap: with a warning that comes up by itself.
        case warning
    }

    /// The taps that vibrate. A tap that only opens a page, or that asks
    /// first, does not: the page and the question are the answer.
    enum Tap: String, CaseIterable {
        case fire, stopFire
        case powerOn, powerOff
        case disconnect
        case logging, camera
        case voice
        case simLaunch, simStop
        case groundTest
        case pyroSave
        case reconnect, stopLooking
        case switchRocket

        var kind: Kind {
            switch self {
            case .fire, .powerOn, .powerOff, .simLaunch: return .firm
            default:                                      return .tap
            }
        }
    }

    /// Tests put a recorder here.
    static var player: (Kind) -> Void = system

    static func play(_ tap: Tap) { player(tap.kind) }
    static func play(_ kind: Kind) { player(kind) }

    private static func system(_ kind: Kind) {
        switch kind {
        case .tap:     UIImpactFeedbackGenerator(style: .medium).impactOccurred()
        case .firm:    UIImpactFeedbackGenerator(style: .heavy).impactOccurred()
        case .warning: UINotificationFeedbackGenerator().notificationOccurred(.warning)
        }
    }
}

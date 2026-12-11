//
//  OTAReconnectHint.swift
//  TinkerRocketApp
//
//  What a failed update says when the phone is no longer connected to the
//  device.  Android twin: OtaReconnectHint in core/session.
//
//  The retry needs a live link, so the update screen turns its button off once
//  the link is gone, and neither app reconnects by itself (a dropped link stays
//  down until the user connects again).  Without a line saying so, the failed
//  state shows a greyed-out button and no reason, which reads as a broken app.
//  2026-12-11: an out computer's own update dropped the link while it erased
//  its update slot, and the failed state showed exactly that.
//

import Foundation

enum OTAReconnectHint {
    static let text = "Your phone is no longer connected to this device, and the app "
        + "does not reconnect by itself. Connect to it again before you retry the update."

    /// The line to show under a failed update, or nil while the phone is still
    /// connected (the retry is live then, and needs no explanation).
    static func forFailedUpdate(isConnected: Bool) -> String? {
        isConnected ? nil : text
    }
}

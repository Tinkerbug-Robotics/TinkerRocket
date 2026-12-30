//
//  MissedLaunch.swift
//  TinkerRocketApp
//
//  A rocket that is in the air while its flight computer still reads ON PAD
//  (#2157 `GAP-B10`).  A flight computer that has not detected the launch
//  fires no charge (it services its channels only in flight) and its board
//  records nothing, and nothing on a screen looked unusual.
//
//  What the app can know of it, with today's firmware: the state in the
//  rocket's frames, and beside it the height the barometer reads above the
//  pad with how fast that changes, and the height by GNSS.  So it is seen only
//  while one of those still shows the climb, and in practice only through a
//  base station: a Bluetooth link is gone within a second or two of a launch.
//  No alarm proves nothing: the faults that keep a launch from being detected
//  can blind the barometer too, and GNSS can drop out while the motor burns.
//
//  Android twin: MissedLaunch.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/voice_alerts.json ("missedLaunch").
//

import Foundation

/// One rocket's frames, watched for a flight its flight computer missed.
struct MissedLaunch {

    /// The barometer: this high above the pad and moving this fast, up or
    /// down, on frames at least this far apart. Carrying the rocket, a car on
    /// a hill and a gust in the airframe do none of this.
    static let minHeightM = 30.0
    static let minRateMps = 15.0
    static let minApartSec: TimeInterval = 1
    /// GNSS: this far above the height it had on the pad, on this many frames
    /// in a row over this long, with this many satellites. A fix that jumps
    /// does it for a frame or two.
    static let gnssGainM = 100.0
    static let gnssFrames = 3
    static let gnssSpanSec: TimeInterval = 2
    static let minSats = 6
    /// The height on the pad follows the fix slowly while it stays this near.
    private static let padBandM = 30.0
    private static let padFollow = 0.05

    /// It was seen, and nothing has said since that the rocket launched or
    /// restarted.
    private(set) var isSeen = false
    private var baroSince: Date?
    private var padGnssM: Double?
    private var gnssHigh: (frames: Int, since: Date)?

    /// - Returns: true once, on the frame that makes it sure.
    mutating func note(_ t: TelemetryData, now: Date) -> Bool {
        // A frame that names no state says nothing either way.
        guard t.data_status == .live, t.state_received else { return false }
        // A flight the flight computer knows of, a simulated one, or a restart.
        guard !t.sim_active, !t.launch_flag, !t.landed_flag, t.state == "READY" || t.state == "PRELAUNCH" else {
            self = MissedLaunch()
            return false
        }
        guard !isSeen else { return false }
        isSeen = byBarometer(t, now: now) || byGnss(t, now: now)
        return isSeen
    }

    private mutating func byBarometer(_ t: TelemetryData, now: Date) -> Bool {
        guard let height = t.pressure_alt, let rate = t.altitude_rate,
              Double(height) >= Self.minHeightM, Double(abs(rate)) >= Self.minRateMps else {
            baroSince = nil
            return false
        }
        guard let since = baroSince else {
            baroSince = now
            return false
        }
        return now.timeIntervalSince(since) >= Self.minApartSec
    }

    private mutating func byGnss(_ t: TelemetryData, now: Date) -> Bool {
        guard let height = t.gnss_alt.map(Double.init), height.isFinite, t.num_sats >= Self.minSats else {
            gnssHigh = nil
            return false
        }
        guard let pad = padGnssM else {
            padGnssM = height
            return false
        }
        guard height - pad >= Self.gnssGainM else {
            gnssHigh = nil
            if abs(height - pad) < Self.padBandM { padGnssM = pad + (height - pad) * Self.padFollow }
            return false
        }
        let high = gnssHigh.map { ($0.frames + 1, $0.since) } ?? (1, now)
        gnssHigh = high
        return high.0 >= Self.gnssFrames && now.timeIntervalSince(high.1) >= Self.gnssSpanSec
    }
}

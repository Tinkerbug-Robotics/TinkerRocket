//
//  RadioLines.swift
//  TinkerRocketApp
//
//  What the dashboard says about the radio beside the bars: the packets of
//  another network, a base station that has heard no rocket yet, and a rocket
//  it lost on a chosen channel.  Pure rules, no views.
//
//  Android twin: RadioLines.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/radio_lines.json, words included.
//

import Foundation

enum RadioLines {

    struct Line: Equatable {
        let text: String
        let warn: Bool
    }

    // MARK: Another network

    /// The base station's line for the packets it dropped because they carry
    /// another network ID ("nidd", and since 2026-12-11 the ID itself, "nidh");
    /// nil when nothing was dropped.
    ///
    /// While it hears its rocket, another pair nearby is normal traffic (#390).
    /// With no rocket heard it is the fault that the counter exists for, and
    /// the line names both IDs and the board to move: on the 2026-12-11 bench
    /// (rocket 153, base station 240) the button was found only by searching.
    ///
    /// - baseID: this base station's own ID; nil before its identity is read,
    ///   0 when it was never put on a network.
    /// - appID: the app's network ID; 0 = none.
    /// - canPickChannel: they came in on the base station's own channel
    ///   (`OthersOnChannel`), and it can be told to use another one (see below).
    static func otherNetwork(drops: Int?, heard: Int?, baseID: Int?, appID: Int, trackingHealthy: Bool,
                             canPickChannel: Bool) -> Line? {
        guard let n = drops, n > 0 else { return nil }
        let packets = n == 1 ? "1 packet" : "\(n) packets"
        if trackingHealthy {
            let hearing = "Hearing \(packets) from " + (heard.map { "network ID \($0)" } ?? "other networks")
            return Line(text: canPickChannel
                            ? hearing + " on your channel. To find a clear channel, run a Frequency Scan in"
                                + " Settings › Radio Link."
                            : hearing + ". Normal if another pair is nearby.",
                        warn: false)
        }
        var own = "this base station "
        switch baseID {
        case nil: break
        case 0?:  own += "is on no network yet (ID 0) and "
        case let id?: own += "is on ID \(id) and "
        }
        let what = "Network ID mismatch: \(own)dropped \(packets)" + (heard.map { " from ID \($0)." } ?? ".")
        let fix: String
        if appID <= 0 {
            fix = "Give all your devices one network in Settings › Network."
        } else if let baseID, baseID != appID {
            fix = "To move this base station to ID \(appID), tap \"Set Base Station to …\" in Settings › Network."
        } else {
            fix = "Connect to \(heard == nil ? "the rocket's" : "that") board and tap \"Set Rocket to …\" in"
                + " Settings › Network."
        }
        return Line(text: what + " " + fix, warn: true)
    }

    /// Whether another channel can be picked: the link is known to be on a
    /// fixed one, no rocket is in flight (the base station then refuses a
    /// scan), and the region's band holds more than one.
    /// - region: the base station's; nil from firmware from before regions.
    static func canPickChannel(hopDisabled: Bool?, region: UInt8?, bwKHz: Float?, inFlight: Bool) -> Bool {
        guard hopDisabled == true, !inFlight, let bwKHz else { return false }
        guard let region else { return true }
        guard let profile = LoraRegion.profile(region), !profile.keepsChannel else { return false }
        return LoraRegion.fixedChannelRoom(profile, bwKHz: Double(bwKHz)) > 1
    }

    /// Whether another network is on the base station's own channel. The count
    /// that it reports ("nidd") is of all packets since it was switched on, and
    /// goes on for 30 s after the last one, so what came in on the channel
    /// before this one is still in it. This counts what is added on the channel
    /// in use, and wants three packets: a pair that hops comes by now and then.
    struct OthersOnChannel {
        struct Channel: Equatable {
            let mhz: Float?
            let hopDisabled: Bool?
        }
        static let fewest = 3
        static let windowSec: TimeInterval = 30

        private var channel: Channel?
        private var count: Int?
        private var added: [(at: TimeInterval, packets: Int)] = []

        /// With every frame of the base station; `count` nil or 0: it reports none.
        mutating func report(_ count: Int?, on channel: Channel, at now: TimeInterval) {
            if channel != self.channel { added = [] }
            self.channel = channel
            guard let count, count > 0 else { return }
            if let last = self.count, count > last { added.append((now, count - last)) }
            self.count = count
            added.removeAll { now - $0.at > Self.windowSec }
        }

        func isHeard(on channel: Channel, at now: TimeInterval) -> Bool {
            channel == self.channel
                && added.filter { now - $0.at <= Self.windowSec }.map(\.packets).reduce(0, +) >= Self.fewest
        }
    }

    // MARK: No rocket yet

    /// The banner of a base station that has heard no rocket.
    /// - region: what it reports; 0 = none, and then it sends nothing.
    static func waiting(region: UInt8?) -> (title: String, detail: String) {
        if region == LoraRegion.none {
            return ("The base station's radio is off",
                    "It has no LoRa region yet. Allow location for this app, or pick a region in"
                        + " Settings › Radio Link.")
        }
        return ("Searching for rocket…",
                "No rocket heard yet. The rocket's flight computer must be on. A new rocket has no LoRa region and"
                    + " keeps its radio off: connect to it over Bluetooth once to give it one.")
    }

    // MARK: Lost on a chosen channel

    /// A rocket counts as lost after this long, and another one as heard until
    /// the base station itself starts to look for its rockets.
    static let lostAfterSec: TimeInterval = 60
    static let baseLooksAfterSec: TimeInterval = 10

    /// How to get a rocket back that restarted while the link was on a channel
    /// that was picked: every start brings it to the region's meeting channel,
    /// and the base station looks there only once it hears nothing at all. Nil
    /// where that is not known to be the case, or where switching the base
    /// station off would do harm.
    static func lostOnChannel(ageSec: TimeInterval, state: String, othersAgeSec: [TimeInterval], othersInFlight: Bool,
                              hopDisabled: Bool?, region: UInt8?, freqMHz: Float?, scanning: Bool) -> String? {
        guard ageSec >= lostAfterSec, state != "INFLIGHT", state != "LANDED", !othersInFlight, !scanning,
              othersAgeSec.contains(where: { $0 <= baseLooksAfterSec }),
              hopDisabled == true, let freqMHz, let profile = region.flatMap(LoraRegion.profile),
              !profile.keepsChannel, !ScanChannelPick.sameChannel(freqMHz, Float(profile.rendezvousMHz))
        else { return nil }
        return "If this rocket was restarted, it waits on the meeting channel, \(LoraRegionText.mhz(profile.rendezvousMHz)) MHz,"
            + " where this base station is not listening. Switch the base station off and on, then set the"
            + " frequency again."
    }
}

extension BLEDevice {
    private var othersChannel: RadioLines.OthersOnChannel.Channel {
        .init(mhz: rocketConfig?.loraFreqMHz, hopDisabled: rocketConfig?.loraHopDisabled)
    }

    func noteOtherNetworks(_ frame: TelemetryData) {
        othersOnChannel.report(frame.netid_drops, on: othersChannel, at: nowProvider().timeIntervalSinceReferenceDate)
    }

    /// Another network is on this base station's channel now.
    var hearsOthersOnChannel: Bool {
        othersOnChannel.isHeard(on: othersChannel, at: nowProvider().timeIntervalSinceReferenceDate)
    }

    /// `RadioLines.lostOnChannel` for the rocket with this Board ID, by what
    /// this base station heard and reports.
    func lostOnChannelLine(rocketID: UInt8?, now: Date) -> String? {
        guard let rocket = remoteRockets.first(where: { $0.rocketID == rocketID }) else { return nil }
        let others = remoteRockets.filter { $0 !== rocket }
        return RadioLines.lostOnChannel(
            ageSec: now.timeIntervalSince(rocket.lastSeen),
            state: rocket.telemetry.state,
            othersAgeSec: others.map { now.timeIntervalSince($0.lastSeen) },
            othersInFlight: HeardFlight.inFlight(others.map {
                (state: $0.telemetry.state, age: now.timeIntervalSince($0.lastSeen))
            }),
            hopDisabled: rocketConfig?.loraHopDisabled,
            region: rocketConfig?.loraRegion,
            freqMHz: rocketConfig?.loraFreqMHz,
            scanning: (telemetry.bs_scan_s ?? 0) > 0)
    }
}

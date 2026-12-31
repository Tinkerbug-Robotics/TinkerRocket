//
//  LoraPadPacing.swift
//  TinkerRocketApp
//
//  How far apart a relayed rocket's frames come while it is on the ground in
//  a region with an hourly airtime limit, so the app can tell a quiet pad from
//  a lost link.  At SF8 a rocket on the pad sends one frame about every 32 s
//  in India, 41 s in China and 81 s in Israel; in flight it always sends
//  twice a second.  Before this, the app's fixed 3 s / 60 s rule showed those
//  rockets as "Telemetry stale" between every pad frame, and as lost in Israel.
//
//  Ports of the firmware's loraTimeOnAirMs (RocketComputerTypes.h) and
//  loraRegionPadGapMs / loraTelemetryAirtimeAllow (LoraRegion.h); the tests
//  pin the firmware's own numbers.  Only the display follows this spacing:
//  the pyro gates keep their 3 s rule.  Android twin: LoraPadPacing.kt.  The
//  two must not diverge.
//

import Foundation

enum LoraPadPacing {

    // MARK: - Firmware constants

    static let fastFrameBytes = 55        // SIZE_OF_LORA_FAST
    static let slowFrameBytes = 27        // SIZE_OF_LORA_SLOW
    static let preambleSymbols = 12       // LORA_TELEM_PREAMBLE_SYMS
    static let txRateHz = 2               // LORA_TX_RATE_HZ
    static let flightReserveS = 300       // LORA_DUTY_FLIGHT_RESERVE_S
    static let landedMaxGapMs = 10_000    // LORA_LANDED_MAX_GAP_MS
    /// The modulation assumed when the base station has not reported its own
    /// (the out computer's LORA_SF / LORA_CR).
    static let defaultSF = 8
    static let defaultCR = 5

    /// The usual stale and lost windows (the base station's
    /// BLE_TELEMETRY_STALE_MS, and the roster's lost bound).  A spacing above
    /// the stale window is "paced".
    static let usualStaleMs = 3_000
    static let usualLostMs = 60_000

    // MARK: - The firmware's arithmetic

    /// Whether the radios use the low data rate mode at a setting, which makes
    /// frames longer: the firmware's `loraLowDataRate` (LoraLowDataRate.h).
    static func lowDataRate(sf: Int, bwKHz: Float) -> Bool {
        Float(1 << sf) / bwKHz >= 16 || (sf == 10 && abs(bwKHz - 250) < 0.5)
    }

    /// Semtech AN1200.13 time on air, as `loraTimeOnAirMs` computes it, in
    /// 32-bit float so the rounding matches.  `cr` is 5...8 for 4/5...4/8.
    static func timeOnAirMs(payloadLen: Int, sf: Int, bwKHz: Double, cr: Int,
                            preambleSymbols: Int = preambleSymbols) -> Int {
        let sf = min(max(sf, 6), 12)
        let bw: Float = bwKHz > 0 ? Float(bwKHz) : 125
        let crIdx = min(max(cr - 4, 1), 4)
        let tsMs = Float(1 << sf) / bw
        let preambleMs = (Float(preambleSymbols) + 4.25) * tsMs
        let de = lowDataRate(sf: sf, bwKHz: bw) ? 1 : 0
        let num = 8 * payloadLen - 4 * sf + 28 + 16
        let den = 4 * (sf - 2 * de)
        var nPayload = 0
        if num > 0 && den > 0 {
            nPayload = ((num + den - 1) / den) * (crIdx + 4)
        }
        let payloadMs = Float(8 + nPayload) * tsMs
        return Int(preambleMs + payloadMs + 0.5)
    }

    /// The gap between a rocket's frames on the pad, ms, as
    /// `loraRegionPadGapMs` computes it: the pad's share of the hour (the
    /// budget less a flight's reserve) spread over FAST frames.  0 without a
    /// limit.
    static func padGapMs(dutyPermille: Int, sf: Int, bwKHz: Double, cr: Int) -> Int {
        guard dutyPermille > 0 else { return 0 }
        let fast = timeOnAirMs(payloadLen: fastFrameBytes, sf: sf, bwKHz: bwKHz, cr: cr)
        let slow = timeOnAirMs(payloadLen: slowFrameBytes, sf: sf, bwKHz: bwKHz, cr: cr)
        let budget = dutyPermille * 3600
        let perS = (5 * fast + slow) * txRateHz / 6
        let reserve = min(flightReserveS * perS, budget / 4 * 3)
        guard budget > reserve else { return 0 }
        return fast * 3_600_000 / (budget - reserve)
    }

    /// The gap the rocket keeps between frames in `state`, ms
    /// (`loraTelemetryAirtimeAllow`): the pad's spacing on the ground, at most
    /// `landedMaxGapMs` once landed, none in flight.  A state the app cannot
    /// name counts as flight, so nothing is loosened on a guess.
    static func expectedGapMs(dutyPermille: Int, sf: Int, bwKHz: Double, cr: Int,
                              state: String) -> Int {
        switch state {
        case "INFLIGHT", "UNKNOWN", "":
            return 0
        case "LANDED":
            return min(padGapMs(dutyPermille: dutyPermille, sf: sf, bwKHz: bwKHz, cr: cr),
                       landedMaxGapMs)
        default:
            return padGapMs(dutyPermille: dutyPermille, sf: sf, bwKHz: bwKHz, cr: cr)
        }
    }

    // MARK: - A relayed rocket

    /// The region a relayed rocket flies under: its own report ("lrg" in its
    /// slow frames), else the region the base station heard from the latest
    /// rocket ("lrr"), else the base station's own (it follows the rocket).
    static func relayRegion(rocketReported: Int?, baseStation config: RocketConfig?) -> UInt8? {
        if let r = rocketReported, r > 0, r <= 0xFF { return UInt8(r) }
        if let r = config?.loraRocketRegion, r != LoraRegion.none { return r }
        if let r = config?.loraRegion, r != LoraRegion.none { return r }
        return nil
    }

    /// The gap a relayed rocket's frames are expected to come apart, ms; 0 when
    /// they come at the usual rate.  The modulation is the base station's own
    /// (it listens on the rocket's), else the region's rendezvous preset.
    /// `sendingFast`: the frames are arriving at the full rate anyway (the
    /// rocket's Full rate on the pad, which a relay cannot read back).
    static func relayGapMs(telemetry: TelemetryData, baseStation config: RocketConfig?,
                           sendingFast: Bool) -> Int {
        guard !sendingFast,
              let code = relayRegion(rocketReported: telemetry.lora_region, baseStation: config),
              let p = LoraRegion.profile(code), p.dutyPermille > 0
        else { return 0 }
        let sf = config?.loraSF.map(Int.init) ?? defaultSF
        let bw = config?.loraBwKHz.map(Double.init) ?? p.rendezvousBwKHz
        let cr = config?.loraCR.map(Int.init) ?? defaultCR
        return expectedGapMs(dutyPermille: p.dutyPermille, sf: sf, bwKHz: bw, cr: cr,
                             state: telemetry.state)
    }

    // MARK: - Thresholds

    /// Frames come further apart than the usual stale window.
    static func isPaced(gapMs: Int) -> Bool { gapMs > usualStaleMs }

    /// Stale once the next frame is 3 s late; the usual 3 s when not paced.
    static func staleAfterMs(gapMs: Int) -> Int {
        isPaced(gapMs: gapMs) ? gapMs + usualStaleMs : usualStaleMs
    }

    /// Lost after three missed gaps (the base station's own bound for a quiet
    /// pad, `bsRegionPadGap3Ms`), never sooner than the usual minute.
    static func lostAfterMs(gapMs: Int) -> Int { max(usualLostMs, 3 * gapMs) }

    // MARK: - Frames arriving at the full rate

    /// The last few frames actually heard from one relayed rocket.  The base
    /// station re-sends its cached frame every 2 s and still marks it live
    /// for 3 s after the packet, so one packet can reach the app up to three
    /// times inside 3 s.  Four frames in one state within 2.5 s therefore
    /// need the rocket itself to be sending at the full rate.
    struct RecentFrames {
        static let keep = 4
        static let fastSpan: TimeInterval = 2.5

        private(set) var frames: [(at: Date, state: String)] = []

        mutating func note(at: Date, state: String) {
            frames.append((at, state))
            if frames.count > Self.keep { frames.removeFirst(frames.count - Self.keep) }
        }

        var sendingFast: Bool {
            guard frames.count >= Self.keep, let first = frames.first, let last = frames.last,
                  frames.allSatisfy({ $0.state == last.state })
            else { return false }
            return last.at.timeIntervalSince(first.at) <= Self.fastSpan
        }
    }

    // MARK: - Words

    /// "41 s" under two minutes, else "5 min".
    static func spanText(ms: Int) -> String {
        let s = max(0, (ms + 999) / 1000)
        return s < 120 ? "\(s) s" : "\((s + 30) / 60) min"
    }

    /// "~41 s".
    static func gapText(ms: Int) -> String { "~" + spanText(ms: ms) }

    /// "last 12 s ago, next in about 29 s" (or "next one due now").
    static func lastNextText(ageMs: Int, gapMs: Int) -> String {
        let left = gapMs - ageMs
        let next = left >= 1000 ? "next in about \(spanText(ms: left))" : "next one due now"
        return "last \(RocketFreshness.ageText(Double(ageMs) / 1000)) ago, \(next)"
    }

    /// The dashboard's line on it starts "Packets every ~41 s".
    static func bannerTitle(gapMs: Int) -> String { "Packets every \(gapText(ms: gapMs))" }

    /// The rest of that line.
    static func bannerDetail(ageMs: Int, gapMs: Int, regionName: String?) -> String {
        let limit = regionName.map { "The \($0) airtime limit" } ?? "The region's airtime limit"
        let lastNext = lastNextText(ageMs: ageMs, gapMs: gapMs)
        return lastNext.prefix(1).uppercased() + lastNext.dropFirst()
            + ". \(limit) spaces packets while the rocket is on the ground."
    }
}

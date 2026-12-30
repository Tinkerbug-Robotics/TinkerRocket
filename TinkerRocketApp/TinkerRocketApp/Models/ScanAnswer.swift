//
//  ScanAnswer.swift
//  TinkerRocketApp
//
//  What a Frequency Scan means and what to do about it: the card over the
//  chart (#2157 `GAP-U21`), and the range a scan covers until somebody changes
//  it. The Android twin is ScanAnswer.kt in :core:session, with the same words;
//  both are checked against tests_cpp/fixtures/app_behavior/scan_answer.json.
//

import Foundation

struct ScanAnswer: Equatable {
    let warns: Bool
    let title: String
    let detail: String
    /// The channel to change to; nil: nothing to change, or not for the app to say.
    let moveToMHz: Float?
    /// The scanned points that stand for a channel, low to high: the bars.
    let shown: [FrequencyScanSample]
    /// A channel is noisy above this.
    let noisyAboveDbm: Int
    /// The channels to choose from, low to high. Empty while hopping, where the
    /// base station refuses a move and skips the noisy ones by itself, and
    /// where the app can't tell which ones it would take.
    var offer: [FrequencyScanSample] = []

    func isNoisy(_ rssiDbm: Int) -> Bool { rssiDbm > noisyAboveDbm }

    /// The channel the page stands on: the user's pick while it is still on
    /// offer or in use, or else the one to change to, or the one in use. A pick
    /// that a new region or bandwidth took away falls back.
    func picked(_ pickMHz: Float?, currentMHz: Float?) -> Float? {
        guard !offer.isEmpty else { return nil }
        if let pickMHz {
            if let hit = offer.first(where: { ScanChannelPick.sameChannel($0.freqMHz, pickMHz) }) { return hit.freqMHz }
            if ScanChannelPick.sameChannel(pickMHz, currentMHz) { return currentMHz }
        }
        return moveToMHz ?? currentMHz
    }

    /// So much louder than the middle one of all channels, and a channel is
    /// noisy: firmware LORA_NOISE_THRESHOLD_DB, by which the base station
    /// leaves channels out of its hopping list.
    static let noisyOverMedianDb = 15
    /// The middle channel this loud: there is no quiet one to go to.
    static let loudBandDbm = -95

    /// A bar's height in a chart of `chartTop`: taller is noisier.
    static let chartTop = 80
    static func barHeight(_ rssiDbm: Int) -> Int { min(max(rssiDbm + 130, 2), chartTop) }

    private static let elsewhere = "Move the base station away from other transmitters and scan again."

    /// `bwKHz`: nil until the base station has reported its settings. `region`:
    /// its region ("lrg"), 0 for none yet, nil for firmware from before regions.
    /// `ownHeard`: a rocket of this base station was sending on this channel
    /// when the scan started; `othersHeard`: another network was. Nil without a
    /// sample.
    static func of(_ samples: [FrequencyScanSample], hopping: Bool, bwKHz: Float?, region: UInt8?,
                   currentMHz: Float?, ownHeard: Bool, othersHeard: Bool) -> ScanAnswer? {
        guard !samples.isEmpty else { return nil }
        func noAdvice(_ title: String, _ why: String) -> ScanAnswer {
            let shown = samples.sorted { $0.freqMHz < $1.freqMHz }
            return ScanAnswer(warns: true, title: title, detail: why, moveToMHz: nil, shown: shown,
                              noisyAboveDbm: shown.map(\.rssiDbm).sorted()[shown.count / 2] + noisyOverMedianDb)
        }
        guard let bwKHz else {
            return noAdvice("The scan is done", "The base station has not reported its settings yet, so the app can't say"
                + " which channel to use.")
        }
        if region == LoraRegion.none {
            return noAdvice(RegionStatus.off, "The base station has no region yet. Pick one in Settings › Radio Link ›"
                + " Region, then scan again.")
        }
        if hopping { return hoppingAnswer(samples, bwKHz: bwKHz, region: region) }
        if let region, LoraRegion.profile(region) == nil {
            return noAdvice("The scan is done", "This app does not know the base station's region, so it can't say"
                + " which channel to use. Update the app.")
        }
        return fixedAnswer(samples, bwKHz: bwKHz, region: region ?? 0, currentMHz: currentMHz, ownHeard: ownHeard,
                           othersHeard: othersHeard)
    }

    // MARK: - Frequency Hopping

    /// Counted as the base station does it (firmware loraSelectChannelSet), in
    /// Float like it: each hop channel takes the scan point nearest to it, and
    /// is left out when that is much louder than the middle one. So many must
    /// stay in use, and if fewer would, only the loudest are left out.
    private static func hoppingAnswer(_ samples: [FrequencyScanSample], bwKHz: Float, region: UInt8?) -> ScanAnswer {
        // Firmware from before regions hops over 902 to 928 MHz.
        let profile = LoraRegion.profile(region ?? 1)
        let nearest = (profile.map { hopCenters($0, bwKHz: bwKHz) } ?? []).map { nearestIndex(samples, to: $0) }
        let used = nearest.isEmpty ? Array(samples.indices) : nearest
        let levels = used.map { samples[$0].rssiDbm }.sorted()
        let median = levels[levels.count / 2]
        var limit = median + noisyOverMedianDb
        if let p = profile, !nearest.isEmpty {
            let least = bwKHz <= 250 ? p.hopMinChannels : p.hopMinChannelsWide
            if least > 0, least <= levels.count, levels.filter({ $0 <= limit }).count < least { limit = levels[least - 1] }
        }
        let shown = Set(used).sorted().map { samples[$0] }.sorted { $0.freqMHz < $1.freqMHz }
        func answer(_ warns: Bool, _ title: String, _ detail: String) -> ScanAnswer {
            ScanAnswer(warns: warns, title: title, detail: detail, moveToMHz: nil, shown: shown, noisyAboveDbm: limit)
        }
        if median > loudBandDbm {
            return answer(true, "The whole band is noisy here", "No channel is much quieter than the rest. " + elsewhere)
        }
        guard !nearest.isEmpty else {
            return answer(false, "The scan is done", "The radio skips noisy channels by itself. You have nothing to change.")
        }
        let noisy = levels.filter { $0 > limit }.count
        switch noisy {
        case 0:
            return answer(false, "The band is clear", "No channel is noisy. You have nothing to change.")
        case 1:
            return answer(false, "1 of \(levels.count) channels is noisy",
                          "The radio skips it by itself. You have nothing to change.")
        default:
            return answer(false, "\(noisy) of \(levels.count) channels are noisy",
                          "The radio skips them by itself. You have nothing to change.")
        }
    }

    /// Firmware loraChannelMHz, for every channel.
    static func hopCenters(_ p: LoraRegionProfile, bwKHz: Float) -> [Float] {
        guard bwKHz > 0 else { return [] }
        let bw = bwKHz / 1000, spacing = bw * 1.5
        var centers: [Float] = []
        for band in p.hopBands.prefix(2) {
            let first = Float(band.loMHz) + bw * 0.5, last = Float(band.hiMHz) - bw * 0.5
            guard last > first else { continue }
            for i in 0...Int((last - first) / spacing) { centers.append(first + spacing * Float(i)) }
        }
        return Array(centers.prefix(253))
    }

    private static func nearestIndex(_ samples: [FrequencyScanSample], to mhz: Float) -> Int {
        samples.indices.min { abs(samples[$0].freqMHz - mhz) < abs(samples[$1].freqMHz - mhz) }!
    }

    // MARK: - Fixed Channel

    private static func fixedAnswer(_ samples: [FrequencyScanSample], bwKHz: Float, region: UInt8,
                                    currentMHz: Float?, ownHeard: Bool, othersHeard: Bool) -> ScanAnswer {
        let offer = ScanChannelPick.choices(samples, bwKHz: bwKHz, region: region)
        let shown = offer.isEmpty ? samples.sorted { $0.freqMHz < $1.freqMHz } : offer
        let levels = shown.map(\.rssiDbm).sorted()
        let median = levels[levels.count / 2]
        func answer(_ warns: Bool, _ title: String, _ detail: String, moveTo: Float? = nil) -> ScanAnswer {
            ScanAnswer(warns: warns, title: title, detail: detail, moveToMHz: moveTo, shown: shown,
                       noisyAboveDbm: median + noisyOverMedianDb, offer: offer)
        }
        // It assigns its channels: nothing to change to on the app's word.
        let assigner = LoraRegion.profile(region).flatMap { $0.keepsChannel ? $0.name : nil }
        func text(_ mhz: Float) -> String { "\(ScanChannelPick.mhzText(mhz)) MHz" }
        guard let quietest = ScanChannelPick.recommended(samples, bwKHz: bwKHz, region: region) else {
            return answer(true, "No channel to choose", ScanChannelPick.noChoice(region: region))
        }
        // The point next to the channel in use, if the scan went over it.
        let reach = max(Double(bwKHz) / 1000, stepMHz(samples)) / 2 + 0.0001
        guard let here = currentMHz,
              let atHere = samples.min(by: { abs($0.freqMHz - here) < abs($1.freqMHz - here) }),
              abs(Double(atHere.freqMHz) - Double(here)) <= reach else {
            return answer(false, "\(text(quietest.freqMHz)) is the quietest",
                          (currentMHz.map { "Your channel, \(text($0)), was not in this scan." }
                              ?? "The base station has not said which channel it is on.")
                              + (assigner.map { " \($0) assigns the channels, so ask there before you change." } ?? ""),
                          moveTo: assigner == nil ? quietest.freqMHz : nil)
        }
        let isNoisy = atHere.rssiDbm > median + noisyOverMedianDb
        let apart = Double(bwKHz) / 1000 - 0.0001
        let others = offer.filter { abs(Double($0.freqMHz) - Double(here)) >= apart }
        let best = others.min { $0.rssiDbm < $1.rssiDbm }
        let quietestOne = best.map { $0.rssiDbm <= quietest.rssiDbm ? "is the quietest" : "is the quietest other one" }
        // On a fixed channel the rocket goes on sending during the scan (the
        // base station pauses it only when hopping), so what is loud there may
        // be nothing but the rocket itself.
        if ownHeard, !othersHeard, isNoisy || atHere.rssiDbm > loudBandDbm {
            let rest = others.map(\.rssiDbm).sorted()
            if let middle = rest.isEmpty ? nil : rest[rest.count / 2], middle > loudBandDbm {
                return answer(true, "The whole band is noisy here", "No channel is much quieter than the rest. " + elsewhere)
            }
            guard let best, let quietestOne, assigner == nil else {
                return answer(true, "\(text(here)) is not checked",
                              "Your rocket sends on it, so the scan can judge it only with the rocket off.")
            }
            return answer(false, "\(text(best.freqMHz)) \(quietestOne)",
                          "Your rocket sends on \(text(here)), so the scan can judge that channel only with the"
                              + " rocket off.",
                          moveTo: best.freqMHz)
        }
        if isNoisy || othersHeard {
            // Heard for sure; the noise may be the rocket's own.
            let what = isNoisy && !ownHeard ? "is noisy" : "has another network on it"
            guard let best, let quietestOne else {
                return answer(true, "\(text(here)) \(what)", "There is no other channel to change to here. " + elsewhere)
            }
            if let assigner {
                return answer(true, "\(text(here)) \(what)",
                              "\(assigner) assigns the channels, so ask there for another one. "
                                  + "\(text(best.freqMHz)) is the quietest here.")
            }
            return answer(true, "Move to \(text(best.freqMHz))",
                          "Your channel, \(text(here)), \(what). \(text(best.freqMHz)) \(quietestOne) here.",
                          moveTo: best.freqMHz)
        }
        if median > loudBandDbm {
            return answer(true, "The whole band is noisy here",
                          "No channel is much quieter than \(text(here)). " + elsewhere)
        }
        return answer(false, "Stay on \(text(here))", "It is quiet here. You have nothing to change.")
    }

    private static func stepMHz(_ samples: [FrequencyScanSample]) -> Double {
        guard samples.count > 1 else { return 0 }
        return abs(Double(samples[1].freqMHz) - Double(samples[0].freqMHz))
    }
}

/// What a scan covers: filled in from the region, and changed under Advanced
/// by who wants to.
struct ScanRange: Equatable {
    var startMHz: Double
    var stopMHz: Double
    var stepKHz: Double
    var dwellMs: Double

    /// The most points the base station takes.
    static let mostChannels = 128
    static let wholeBand = ScanRange(startMHz: 902, stopMHz: 928, stepKHz: 500, dwellMs: 30)

    /// The 16 channels of IREC's band plan (Mode A, 2027), one of which it
    /// assigns to a team: 912.6 MHz and every 800 kHz up to 924.6.
    private static let irec = ScanRange(startMHz: 912.6, stopMHz: 924.6, stepKHz: 800, dwellMs: 30)

    /// Under Advanced: back to what the region gives.
    static let useRegions = "Use the Region's Range"

    var channels: Int {
        guard stepKHz > 0, stopMHz > startMHz else { return 0 }
        return Int(min((stopMHz - startMHz) * 1000 / stepKHz, 1e6) + 1e-6) + 1
    }

    /// What goes to the base station as Stop: half a kHz more, the finest step
    /// being one. It counts the channels in Float and cuts off, so a last one
    /// that ends right on Stop could fall out.
    var sentStopMHz: Float { Float(stopMHz + 0.0005) }

    /// A number as it is typed, with a point or a comma; 0 for anything that is
    /// none or far out of reach.
    static func number(_ text: String) -> Double {
        let v = Double(text.trimmingCharacters(in: .whitespaces).replacingOccurrences(of: ",", with: ".")) ?? 0
        return v.isFinite && abs(v) < 1e6 ? v : 0
    }

    /// Why the base station would not take it; nil: it would.
    var problem: String? {
        if channels == 0 { return "Stop must be above Start, and Step above 0." }
        if stepKHz > 65535 { return "Step must be 65535 kHz at most." }
        if !(5...500).contains(dwellMs) { return "Dwell must be from 5 to 500 ms." }
        if channels > Self.mostChannels {
            return "That is \(channels) channels, and a scan takes \(Self.mostChannels) at most. Raise Step."
        }
        return nil
    }

    /// The region's bands from end to end. A wide one in steps of 500 or
    /// 250 kHz; in a narrow one, or where the region numbers its channels, on
    /// the frequencies that a channel may have, or there would be none to
    /// change to.
    static func of(region: UInt8?, bwKHz: Float?, hopping: Bool) -> ScanRange {
        guard let p = region.flatMap(LoraRegion.profile) else { return wholeBand }
        if p.keepsChannel { return irec }
        let bands = hopping && !p.hopBands.isEmpty ? p.hopBands : p.fixedBands
        guard let lo = bands.map(\.loMHz).min(), let hi = bands.map(\.hiMHz).max() else { return wholeBand }
        let half = Double(bwKHz ?? Float(p.rendezvousBwKHz)) / 2000
        var range = wholeBand
        if p.gridStepMHz > 0 {
            let first = ((lo + half - p.gridStartMHz) / p.gridStepMHz - 1e-6).rounded(.up)
            range.startMHz = ((p.gridStartMHz + max(first, 0) * p.gridStepMHz) * 1e4).rounded() / 1e4
            range.stepKHz = (p.gridStepMHz * 1000).rounded()
        } else if hi - lo >= 4 {
            range.startMHz = lo
            range.stopMHz = hi
            range.stepKHz = hi - lo >= 10 ? 500 : 250
            return range
        } else {
            range.startMHz = ((lo + half) * 1e4).rounded() / 1e4
            range.stepKHz = 50
        }
        let last = ((hi - half) * 1e4).rounded() / 1e4
        range.stopMHz = last > range.startMHz ? last : hi
        return range
    }

    /// Beside Advanced: "902.0 to 928.0 MHz".
    var text: String { "\(Self.mhz(startMHz)) to \(Self.mhz(stopMHz)) MHz" }

    /// "902.0", "869.525": as few decimals as it takes, and one at least.
    static func mhz(_ value: Double) -> String {
        var text = String(format: "%.4f", value)
        while text.hasSuffix("0"), !text.hasSuffix(".0") { text.removeLast() }
        return text
    }
}

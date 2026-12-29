//
//  ScanChannelPick.swift
//  TinkerRocketApp
//
//  Which channels from a Frequency Scan may be offered for a Fixed Channel
//  move, which one to recommend, and the words the screen uses for them.
//
//  Pure, so the rules can be tested without a base station. The Android twin
//  is `ScanChannelPick` in :core:session: same band edges, same tie-break,
//  same text. Change both or neither.
//

import Foundation

enum ScanChannelPick {

    /// US ISM band edges. The same numbers as `LORA_BAND_LO_MHZ` /
    /// `LORA_BAND_HI_MHZ` in RocketComputerTypes.h, which the firmware builds
    /// its own channel table from (first centre 902 + BW/2, last 928 − BW/2).
    ///
    /// Cmd 10 itself is not range-checked by the base station; the rocket
    /// refuses only outside its 850–930 MHz matching network, and that refusal
    /// shows up as a rollback five seconds later. So the band rule lives here.
    static let bandLoMHz: Double = 902.0
    static let bandHiMHz: Double = 928.0

    /// Slack for Float rounding. Scan frequencies are built in Float as
    /// start + step·i, which can land a few tens of Hz off the exact value;
    /// 100 Hz absorbs that and is far below any scan step.
    static let edgeToleranceMHz: Double = 0.0001

    /// Two frequencies this close are the same channel (1 kHz). Scan steps are
    /// whole kHz, so neighbouring samples never merge.
    static let sameChannelToleranceMHz: Double = 0.001

    /// Converts dBm into a "noise margin" that grows as a channel gets
    /// quieter: margin = referenceDbm − rssi. −40 dBm is stronger than any
    /// real traffic in free air, so the margin stays ≥ 0 in practice.
    static let referenceDbm: Int = -40

    /// At or above this margin a channel counts as comfortable (rssi ≤ −110 dBm).
    static let quietMarginDb: Int = 70

    static func marginDb(_ rssiDbm: Int) -> Int { referenceDbm - rssiDbm }

    // MARK: - Which channels are on offer

    /// Centre frequencies whose whole bandwidth stays inside the band:
    /// 902 + BW/2 … 928 − BW/2 (at BW250, 902.125 … 927.875). Nil when the
    /// bandwidth is unknown or cannot fit at all.
    static func centerRange(bwKHz: Float) -> ClosedRange<Double>? {
        let bw = Double(bwKHz)
        guard bw.isFinite, bw > 0 else { return nil }
        let half = bw / 2000.0
        let lo = bandLoMHz + half
        let hi = bandHiMHz - half
        guard lo <= hi else { return nil }
        return lo...hi
    }

    /// Whether a channel centred here may be offered.
    ///
    /// With a LoRa region in force (`region`, the base station's "lrg"), the
    /// region's own bands, bandwidth and channel grid decide
    /// (`LoraRegion.channelAllowed`, the same rule the firmware runs). With no
    /// region (0: firmware from before regions, or a base station that has
    /// none yet) this keeps the 902–928 MHz rule it always had; a base station
    /// with no region does not transmit, so a move it cannot make anyway is
    /// the only thing that rule can offer.
    static func fitsBand(freqMHz: Float, bwKHz: Float, region: UInt8 = 0) -> Bool {
        if let p = LoraRegion.profile(region) {
            return LoraRegion.channelAllowed(p, freqMHz: Double(freqMHz), bwKHz: Double(bwKHz))
        }
        let f = Double(freqMHz)
        guard f.isFinite, let r = centerRange(bwKHz: bwKHz) else { return false }
        return f >= r.lowerBound - edgeToleranceMHz && f <= r.upperBound + edgeToleranceMHz
    }

    /// The scanned channels that may be picked, low to high.
    static func choices(_ samples: [FrequencyScanSample], bwKHz: Float,
                        region: UInt8 = 0) -> [FrequencyScanSample] {
        samples
            .filter { fitsBand(freqMHz: $0.freqMHz, bwKHz: bwKHz, region: region) }
            .sorted { $0.freqMHz < $1.freqMHz }
    }

    /// The quietest channel on offer; on a tie, the lowest frequency.
    static func recommended(_ samples: [FrequencyScanSample], bwKHz: Float,
                            region: UInt8 = 0) -> FrequencyScanSample? {
        quietest(choices(samples, bwKHz: bwKHz, region: region))
    }

    /// What the screen acts on: the user's pick while it is still on offer,
    /// otherwise the recommendation. A pick that a new scan or a bandwidth
    /// change has taken off the list falls back rather than going stale.
    static func resolve(pickMHz: Float?,
                        samples: [FrequencyScanSample],
                        bwKHz: Float,
                        region: UInt8 = 0) -> FrequencyScanSample? {
        let offer = choices(samples, bwKHz: bwKHz, region: region)
        if let pick = pickMHz,
           let hit = offer.first(where: { sameChannel($0.freqMHz, pick) }) {
            return hit
        }
        return quietest(offer)
    }

    /// The channel on offer nearest a frequency, for a tap on the chart.
    static func nearest(toMHz mhz: Double, in offer: [FrequencyScanSample]) -> FrequencyScanSample? {
        offer.min { abs(Double($0.freqMHz) - mhz) < abs(Double($1.freqMHz) - mhz) }
    }

    static func sameChannel(_ a: Float, _ b: Float?) -> Bool {
        guard let b else { return false }
        return abs(Double(a) - Double(b)) < sameChannelToleranceMHz
    }

    /// `min(by:)` keeps the first of equal elements, so on a sorted list a
    /// tie goes to the lower frequency (Kotlin's `minByOrNull` does the same).
    private static func quietest(_ offer: [FrequencyScanSample]) -> FrequencyScanSample? {
        offer.min { $0.rssiDbm < $1.rssiDbm }
    }

    // MARK: - Words

    /// "915.00", or "902.125" when the channel needs the third decimal.
    static func mhzText(_ freqMHz: Float) -> String {
        let d = Double(freqMHz)
        let centi = d * 100.0
        if abs(centi - centi.rounded()) > 0.01 {
            return String(format: "%.3f", d)
        }
        return String(format: "%.2f", d)
    }

    /// One line per channel in the list: "915.00 MHz · 82 dB · Recommended".
    static func rowText(freqMHz: Float, rssiDbm: Int,
                        isRecommended: Bool, isCurrent: Bool) -> String {
        var parts = ["\(mhzText(freqMHz)) MHz", "\(marginDb(rssiDbm)) dB"]
        if isRecommended { parts.append("Recommended") }
        if isCurrent { parts.append("Current") }
        return parts.joined(separator: " \u{00B7} ")
    }

    static func applyLabel(_ freqMHz: Float) -> String {
        "Apply \(mhzText(freqMHz)) MHz to Rocket + Base"
    }

    static let confirmTitle = "Switch frequency?"

    static func confirmMessage(_ freqMHz: Float) -> String {
        "The rocket and base station switch to \(mhzText(freqMHz)) MHz. Both roll back if the rocket doesn't join."
    }

    static func applyingText(_ freqMHz: Float) -> String {
        "Applying \(mhzText(freqMHz)) MHz…"
    }

    static let alreadyOnChannel = "The link is already on this channel."

    static let applyHelp =
        "Moves every tracked rocket and the base station to this channel. Rolls back if a rocket doesn't follow."

    static func bandNote(bwKHz: Float, region: UInt8 = 0) -> String {
        if let p = LoraRegion.profile(region) {
            return LoraRegionText.scanBandNote(bwText: bwText(bwKHz), regionName: p.name)
        }
        return "Only channels whose full \(bwText(bwKHz)) kHz bandwidth stays inside 902\u{2013}928 MHz are listed."
    }

    static let noChoice =
        "No channel in this scan fits inside 902\u{2013}928 MHz at the current bandwidth. Scan 902\u{2013}928 MHz."

    /// `noChoice`, or its region twin naming the region's bands.
    static func noChoice(region: UInt8) -> String {
        guard let p = LoraRegion.profile(region), let span = LoraRegion.fixedSpan(p) else { return noChoice }
        return LoraRegionText.scanNoChoice(regionName: p.name, loMHz: span.lo, hiMHz: span.hi)
    }

    // MARK: - A typed frequency (the base station's settings, user 2026-12-28)

    /// "918.2", or "918,2" where the keyboard has a comma. To whole kHz, as
    /// the boards report it. nil: not a frequency.
    static func parseMHz(_ text: String) -> Float? {
        let plain = text.trimmingCharacters(in: .whitespaces).replacingOccurrences(of: ",", with: ".")
        guard let v = Double(plain), v.isFinite, v > 0, v < 10_000 else { return nil }
        return Float((v * 1000).rounded() / 1000)
    }

    /// Where a channel's centre may be: each band of the region less half the
    /// bandwidth on either side, to the whole kHz inside it. Empty where the
    /// bandwidth is not allowed.
    static func centerRanges(bwKHz: Float, region: UInt8) -> [ClosedRange<Double>] {
        func inside(_ lo: Double, _ hi: Double) -> ClosedRange<Double>? {
            let first = (lo * 1000 - 0.001).rounded(.up) / 1000, last = (hi * 1000 + 0.001).rounded(.down) / 1000
            return first <= last ? first...last : nil
        }
        guard let p = LoraRegion.profile(region) else {
            return centerRange(bwKHz: bwKHz).flatMap { inside($0.lowerBound, $0.upperBound) }.map { [$0] } ?? []
        }
        let bw = Double(bwKHz)
        guard bw.isFinite, bw > 0, bw <= Double(p.maxBwKHz) + 0.5, bw >= Double(p.minBwKHz) - 0.5 else { return [] }
        return p.fixedBands.compactMap { inside($0.loMHz + bw / 2000, $0.hiMHz - bw / 2000) }
    }

    /// Under the field: "Frequencies for IREC at 500 kHz: 902.25–911.75, … MHz."
    static func entryNote(bwKHz: Float, region: UInt8) -> String {
        let p = LoraRegion.profile(region)
        let place = p.map { "for \($0.name) " } ?? ""
        let ranges = centerRanges(bwKHz: bwKHz, region: region)
        guard !ranges.isEmpty else { return "No frequency \(place)fits at \(bwText(bwKHz)) kHz." }
        let list = ranges.map { "\(LoraRegionText.mhz($0.lowerBound))\u{2013}\(LoraRegionText.mhz($0.upperBound))" }
        var text = "Frequencies \(place)at \(bwText(bwKHz)) kHz: \(list.joined(separator: ", ")) MHz"
        if let p, p.gridStepMHz > 0 {
            text += ", every \(Int((p.gridStepMHz * 1000).rounded())) kHz from \(LoraRegionText.mhz(p.gridStartMHz)) MHz"
        }
        return text + "."
    }

    /// Why the typed frequency can't be used; nil: it can.
    static func entryProblem(_ text: String, bwKHz: Float, region: UInt8, currentMHz: Float?) -> String? {
        guard let f = parseMHz(text) else { return "Enter a frequency in MHz, such as 915.5." }
        if sameChannel(f, currentMHz) { return alreadyOnChannel }
        if fitsBand(freqMHz: f, bwKHz: bwKHz, region: region) { return nil }
        return "\(mhzText(f)) MHz can\u{2019}t be used \(LoraRegion.profile(region).map { "in \($0.name)" } ?? "here")."
    }

    static func switchLabel(_ freqMHz: Float) -> String { "Switch to \(mhzText(freqMHz)) MHz" }

    static let switchHelp =
        "The rocket and base station switch together. Both go back if the rocket doesn\u{2019}t follow."

    /// The base station's transaction ended without the move, or it never
    /// started one. `currentMHz` is what it reports it is on.
    static func notSwitched(currentMHz: Float?) -> String {
        let still = currentMHz.map { "still on \(mhzText($0)) MHz" } ?? "the frequency is the same as before"
        return "Not switched: \(still). Check that the rocket is on and in range, then try again."
    }

    /// "250", or "62.5" for a fractional bandwidth.
    private static func bwText(_ bwKHz: Float) -> String {
        let d = Double(bwKHz)
        return d == d.rounded() ? String(format: "%.0f", d) : String(format: "%.1f", d)
    }
}

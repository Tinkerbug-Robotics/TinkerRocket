//
//  LoraRegion.swift
//  TinkerRocketApp
//
//  LoRa band by region: the logic beside the generated table
//  (LoraRegionTable.swift, from tools/lora_regions/regions.json). The firmware
//  runs the same rules from LoraRegion.h; the Android twin is `LoraRegion` in
//  :core:session. Change all three or none.
//
//  Offline only. The phone's location is looked up here, against the grid
//  compiled into the app, and only the one-byte region code ever leaves the
//  phone (BLE cmd 86).
//

import Foundation

enum LoraRegion {

    /// No region: sea, a country outside the table, or nothing known yet. A
    /// device with no region keeps its transmitter off.
    static let none: UInt8 = 0x00
    /// A grid cell where two regions with different link settings meet.
    static let border: UInt8 = 0xFF

    /// Where the region in force came from ("lrs"). On a base station, `fix`
    /// means the rocket reported it in its slow frames.
    enum Source: Int {
        case none = 0, saved = 1, phone = 2, fix = 3, override = 4
    }

    // MARK: - Table

    static func profile(_ code: UInt8) -> LoraRegionProfile? {
        guard code >= 1, Int(code) <= LoraRegionTable.profiles.count else { return nil }
        let p = LoraRegionTable.profiles[Int(code) - 1]
        return p.code == code ? p : LoraRegionTable.profiles.first { $0.code == code }
    }

    static func name(_ code: UInt8) -> String? { profile(code)?.name }

    /// Automatic first, then every region in table order: the picker's list.
    static var pickerCodes: [UInt8] { [none] + LoraRegionTable.profiles.map(\.code) }

    // MARK: - Grid

    /// The compiled-in grid, decoded once.
    static let grid: [UInt8] = {
        guard let d = Data(base64Encoded: LoraRegionTable.gridBase64,
                           options: .ignoreUnknownCharacters) else { return [] }
        return [UInt8](d)
    }()

    /// Region code of the cell holding (lat, lon) in the compiled-in grid.
    static func lookup(lat: Double, lon: Double) -> UInt8 {
        lookup(grid, lat: lat, lon: lon)
    }

    /// Region code of the cell holding (lat, lon): 0 none, 1...N, or `border`.
    /// A literal port of `loraRegionGridLookup` (and of `decode_cell` in
    /// tools/gen_lora_regions.py, the reference). Bounds-checked throughout:
    /// a malformed grid answers "no region", never "some region".
    static func lookup(_ g: [UInt8], lat: Double, lon: Double) -> UInt8 {
        let len = g.count
        guard len >= 16 else { return none }
        guard g[0] == 0x4C, g[1] == 0x52, g[2] == 0x47, g[3] == 0x31 else { return none }  // "LRG1"
        guard lat >= -90.0, lat <= 90.0, lon >= -180.0, lon <= 180.0 else { return none }   // also NaN
        let k = Int(g[4])
        let rows = Int(g[6]) | (Int(g[7]) << 8)
        let cols = Int(g[8]) | (Int(g[9]) << 8)
        guard k > 0, rows > 0, cols > 0 else { return none }
        let base = 16 + 4 * rows
        guard base <= len else { return none }

        var r = Int(floor((90.0 - lat) * Double(k)))
        if r < 0 { r = 0 }
        if r >= rows { r = rows - 1 }
        var c = Int(floor((lon + 180.0) * Double(k))) % cols
        if c < 0 { c += cols }

        let o = 16 + 4 * r
        let off = Int(g[o]) | (Int(g[o + 1]) << 8) | (Int(g[o + 2]) << 16) | (Int(g[o + 3]) << 24)
        var pos = base + off
        var acc = 0
        while pos < len {
            let v = g[pos]
            pos += 1
            var n = 0
            var shift = 0
            while true {
                if pos >= len || shift > 28 { return none }
                let b = g[pos]
                pos += 1
                n |= Int(b & 0x7F) << shift
                shift += 7
                if b & 0x80 == 0 { break }
            }
            acc += n
            if c < acc { return v }
            if acc >= cols { break }
        }
        return none
    }

    /// What the app sends as the phone's region (cmd 86): a border cell is
    /// sent as "unknown" (0), so the device keeps what it has.
    static func phoneRegion(lat: Double, lon: Double) -> UInt8 {
        let r = lookup(lat: lat, lon: lon)
        return r == border ? none : r
    }

    // MARK: - Channels and power

    /// Slack on band edges and grid points for float rounding (100 Hz), as
    /// LORA_REGION_EDGE_SLACK_MHZ.
    static let edgeSlackMHz: Double = 0.0001

    /// May a fixed channel centred at `freqMHz`, `bwKHz` wide, be used in this
    /// region? A port of `loraRegionChannelAllowed`: the whole channel inside
    /// one of the region's fixed bands, a bandwidth the region allows, and on
    /// the region's channel grid where it has one (Japan, Korea). NaN, zero,
    /// negative and no region are all refused.
    static func channelAllowed(_ p: LoraRegionProfile?, freqMHz: Double, bwKHz: Double) -> Bool {
        guard let p else { return false }
        guard bwKHz > 0, freqMHz > 0, bwKHz.isFinite, freqMHz.isFinite else { return false }
        if bwKHz > Double(p.maxBwKHz) + 0.5 { return false }
        if bwKHz < Double(p.minBwKHz) - 0.5 { return false }   // IREC: 500 kHz only
        let half = bwKHz / 2000.0
        var inside = false
        for band in p.fixedBands {
            let lo = band.loMHz + half
            let hi = band.hiMHz - half
            if lo > hi + edgeSlackMHz { continue }
            if freqMHz >= lo - edgeSlackMHz && freqMHz <= hi + edgeSlackMHz { inside = true }
        }
        if !inside { return false }
        if p.gridStepMHz > 0 {
            let steps = (freqMHz - p.gridStartMHz) / p.gridStepMHz
            let near = (steps + 0.5).rounded(.down)
            if near < 0 { return false }
            if abs(steps - near) * p.gridStepMHz > 0.001 { return false }   // 1 kHz
        }
        return true
    }

    static func channelAllowed(code: UInt8, freqMHz: Float, bwKHz: Float) -> Bool {
        channelAllowed(profile(code), freqMHz: Double(freqMHz), bwKHz: Double(bwKHz))
    }

    /// The region's power limit, conducted dBm, for the link mode in use (a
    /// region with no hopping profile uses its fixed figure either way). The
    /// device reports the same figure as "lrl"; this is for a pick the user
    /// has not sent yet.
    static func limitDbm(_ p: LoraRegionProfile?, hopping: Bool) -> Int? {
        guard let p else { return nil }
        return (hopping && !p.hopBands.isEmpty) ? p.hopLimitDbm : p.fixedLimitDbm
    }

    /// Would switching to Frequency Hopping raise the limit? Only for a region
    /// with a hopping profile, from Fixed Channel, where the hop figure is
    /// higher. With `bwKHz`, only if some bandwidth hops there (#2021): see
    /// `hopBandwidthNeeded` for the one to set first.
    static func hoppingRaisesLimit(_ p: LoraRegionProfile, hopping: Bool, bwKHz: Double? = nil) -> Bool {
        guard !hopping && !p.hopBands.isEmpty && p.hopLimitDbm > p.fixedLimitDbm else { return false }
        guard let bwKHz else { return true }
        return hopsAt(p, bwKHz: bwKHz) || hopBandwidthKHz(p) != nil
    }

    /// Hopping in a region whose one-channel limit is under this radio's
    /// lowest setting (Mexico, Argentina): what still goes on one channel
    /// (READY frames, start-of-hopping frames, scan pauses) goes above it
    /// (#2025). The boards report "lra" for the hopping figure only.
    static func oneChannelAboveLimit(_ p: LoraRegionProfile, hopping: Bool) -> Bool {
        hopping && !p.hopBands.isEmpty && p.fixedLimitDbm < LoraRegionTable.moduleMinDbm
    }

    // MARK: - Hopping availability (#2021, #2024)

    /// Channels the region's hop bands hold at a bandwidth: firmware
    /// loraChannelsInBand + loraChannelCount, in Float as the firmware does,
    /// so a band edge rounds the same way.
    static func hopChannelCount(_ p: LoraRegionProfile, bwKHz: Double) -> Int {
        guard bwKHz > 0 else { return 0 }
        let bwMHz = Float(bwKHz) / 1000
        let spacing = bwMHz * 1.5
        var n = 0
        for b in p.hopBands.prefix(2) {
            let minF = Float(b.loMHz) + bwMHz * 0.5
            let maxF = Float(b.hiMHz) - bwMHz * 0.5
            if maxF <= minF { continue }
            n += Int((maxF - minF) / spacing) + 1
        }
        return min(n, 253)
    }

    /// Does the region hop at this bandwidth: enough channels for its floor
    /// (firmware loraHopDwellForLink before the airtime check)?
    static func hopsAt(_ p: LoraRegionProfile, bwKHz: Double) -> Bool {
        guard !p.hopBands.isEmpty, bwKHz <= Double(p.maxBwKHz) + 0.5 else { return false }
        let n = hopChannelCount(p, bwKHz: bwKHz)
        return n > 0 && n >= (bwKHz <= 250 ? p.hopMinChannels : p.hopMinChannelsWide)
    }

    /// The widest of 500, 250 and 125 kHz at which the region hops; nil where
    /// it never does.
    static func hopBandwidthKHz(_ p: LoraRegionProfile) -> Int? {
        [500, 250, 125].first { hopsAt(p, bwKHz: Double($0)) }
    }

    /// The bandwidth to set before hopping can start (Argentina at 250 kHz:
    /// 125), or nil when hopping works at `bwKHz` or nowhere in the region.
    static func hopBandwidthNeeded(_ p: LoraRegionProfile, bwKHz: Double) -> Int? {
        hopsAt(p, bwKHz: bwKHz) ? nil : hopBandwidthKHz(p)
    }

    /// Why a board reports hopping unavailable ("lhdw" 0).
    enum HopUnavailable: Equatable {
        case region            // the region never hops
        case bandwidth(Int)    // set this bandwidth first
        case modulation        // the frames are too long at this spreading factor
    }

    static func hopUnavailable(_ p: LoraRegionProfile?, bwKHz: Double?) -> HopUnavailable {
        guard let p else { return .modulation }
        if p.hopBands.isEmpty { return .region }
        guard let bwKHz else { return .modulation }
        if !hopsAt(p, bwKHz: bwKHz) {
            return hopBandwidthKHz(p).map { .bandwidth($0) } ?? .region
        }
        return .modulation
    }

    /// Is a power pick above the limit? While the pick is the power the
    /// device reports, the device's own answer ("lra") decides; a pick not
    /// yet sent is compared with the limit here.
    static func powerAboveLimit(pickDbm: Int, reportedDbm: Int?, reportedAbove: Bool?,
                                limitDbm: Int) -> Bool {
        if pickDbm == reportedDbm, let reportedAbove { return reportedAbove }
        return pickDbm > limitDbm
    }

    /// The power a link mode starts at on every power-on: the region's limit
    /// for that mode, within this radio's range (firmware
    /// loraRegionDefaultTxDbm). A region with no hopping profile uses its
    /// fixed figure either way.
    static func startDbm(_ p: LoraRegionProfile, hopping: Bool) -> Int {
        (hopping && !p.hopBands.isEmpty) ? p.hopDefaultDbm : p.fixedDefaultDbm
    }

    /// The power a board reports for the link mode on screen (decided
    /// 2026-12-11): hopping, its hopping power ("lhp", cmd 18); Fixed Channel,
    /// "lpw" (cmd 10). Firmware from before the hopping power reports no
    /// "lhp" and hops at "lpw".
    static func reportedPowerDbm(txPowerDbm: Int?, hopTxPowerDbm: Int?, hopping: Bool) -> Int? {
        hopping ? (hopTxPowerDbm ?? txPowerDbm) : txPowerDbm
    }

    /// The lowest and highest edge of a region's fixed bands, for "scan here".
    static func fixedSpan(_ p: LoraRegionProfile) -> (lo: Double, hi: Double)? {
        guard let lo = p.fixedBands.map(\.loMHz).min(),
              let hi = p.fixedBands.map(\.hiMHz).max() else { return nil }
        return (lo, hi)
    }

    // MARK: - Commands

    /// Payload for cmd 85 (the override: 0 = Automatic) and cmd 86 (the
    /// phone's region): one byte. A code the table doesn't know goes as 0.
    static func commandPayload(_ code: UInt8) -> Data {
        Data([code == none || profile(code) != nil ? code : none])
    }
}

/// Every user-facing string the LoRa region feature adds, in one place so the
/// wording can be reviewed as a set. The Android twin is `LoraRegionText` in
/// :core:session: same words. No regulatory claims: the app reports the
/// region's figures and says how to stay within them, nothing more.
enum LoraRegionText {

    static let sectionTitle = "LoRa Region"
    static let pickerLabel = "Region"
    static let automatic = "Automatic"

    static let rowInUse = "In use"
    static let rowAirtime = "Airtime used"

    static let noneInUse = "None"

    static func optionName(_ code: UInt8) -> String {
        code == LoraRegion.none ? automatic : (LoraRegion.name(code) ?? "Region \(code)")
    }

    // The limits of the region in use (user 2026-12-27: listed in place of
    // which fix or phone set the region).
    static let rowBand = "Band"
    static let rowBandwidth = "Bandwidth"
    static let rowChannels = "Channels"
    static let rowPower = "Power"
    static let rowAirtimeLimit = "Airtime"
    static let rowLongestSend = "Longest send"
    static let rowListenFirst = "Listen before talk"
    static let oneChannel = "one channel"
    static let hopping = "hopping"
    static let required = "Required"

    /// One line of a region's limits: what is limited, and to what.
    struct Limit: Equatable {
        let label: String
        let value: String
    }

    /// What the region limits, in the order the section lists it: the band,
    /// the bandwidth and the power always, the rest only where the region has
    /// such a limit. Where the figure for hopping differs from the one for a
    /// single channel there is a line for each ("Power, one channel", "Power,
    /// hopping"); a region that never hops (`LoraRegion.hopBandwidthKHz`) has
    /// the one line. The figures are the table's, the ones the boards run by,
    /// except the power: a region may allow more than the radio can send
    /// (`LoraRegionTable.moduleMaxDbm`), and the row never shows more than
    /// that (user, 2026-12-27).
    /// `dutyPermille` is the board's own airtime figure ("lrd") where it
    /// reports one.
    /// `hopping`: the base station's Channel group, which has the link mode
    /// beside them. Only that mode's figures, and not the power, which has a
    /// group of its own (user 2026-12-28).
    static func limits(_ p: LoraRegionProfile, dutyPermille: Int? = nil, hopping link: Bool? = nil) -> [Limit] {
        let hopBw = LoraRegion.hopBandwidthKHz(p)
        var rows: [Limit] = []
        func add(_ label: String, _ one: String, hop: String?) {
            if let link {
                rows.append(Limit(label: label, value: link ? hop ?? one : one))
            } else if let hop, hop != one {
                rows.append(Limit(label: "\(label), \(oneChannel)", value: one))
                rows.append(Limit(label: "\(label), \(hopping)", value: hop))
            } else {
                rows.append(Limit(label: label, value: one))
            }
        }
        add(rowBand, bandsText(p.fixedBands), hop: hopBw.map { _ in bandsText(p.hopBands) })
        // IREC allows one bandwidth only: "500 kHz", not "Up to 500 kHz".
        add(rowBandwidth, p.minBwKHz >= p.maxBwKHz ? "\(p.maxBwKHz) kHz" : "Up to \(p.maxBwKHz) kHz",
            hop: hopBw.map { "Up to \($0) kHz" })
        if p.gridStepMHz > 0 {
            let stepKHz = Int((p.gridStepMHz * 1000).rounded())
            rows.append(Limit(label: rowChannels, value: "Every \(stepKHz) kHz from \(mhz(p.gridStartMHz)) MHz"))
        }
        func power(_ limitDbm: Int) -> String { "Up to \(min(limitDbm, LoraRegionTable.moduleMaxDbm)) dBm" }
        if link == nil { add(rowPower, power(p.fixedLimitDbm), hop: hopBw.map { _ in power(p.hopLimitDbm) }) }
        let duty = dutyPermille ?? p.dutyPermille
        if duty > 0 {
            rows.append(Limit(label: rowAirtimeLimit, value: "Up to \(percentText(dutyPermille: duty)) of each hour"))
        }
        if p.maxSendMs > 0 {
            rows.append(Limit(label: rowLongestSend, value: durationText(ms: p.maxSendMs)))
        }
        if p.lbtSenseMs > 0 {
            rows.append(Limit(label: rowListenFirst, value: required))
        }
        return rows
    }

    /// "902\u{2013}928 MHz"; two bands: "902\u{2013}907.5, 915\u{2013}928 MHz".
    static func bandsText(_ bands: [LoraBandEdge]) -> String {
        bands.map { "\(mhz($0.loMHz))\u{2013}\(mhz($0.hiMHz))" }.joined(separator: ", ") + " MHz"
    }

    /// "200 ms", "4 s".
    static func durationText(ms: Int) -> String {
        ms >= 1000 && ms % 1000 == 0 ? "\(ms / 1000) s" : "\(ms) ms"
    }

    /// IREC: the channel this board starts on, the saved one or the region's own.
    static let rowStartsOn = "Starts on"
    static func startsOn(_ p: LoraRegionProfile, keptMHz: Double?) -> String {
        "\(mhz(keptMHz ?? p.rendezvousMHz)) MHz"
    }
    static func startsOnNote(_ p: LoraRegionProfile, keptMHz: Double?) -> String {
        keptMHz == nil
            ? "Change the frequency in the base station\u{2019}s settings. Once it hears the rocket there, both start on that channel."
            : "This board keeps its channel when it is switched off. To go back to \(mhz(p.rendezvousMHz)) MHz, pick Automatic, then \(p.name)."
    }

    static let footer =
        "Automatic picks the region by location. The limits are those of the region in use."

    // The base station's settings: its radio in two groups under the network
    // (user 2026-12-28), "Channel" and "Power".
    static let channelTitle = "Channel"
    static let channelFooter =
        "Automatic picks the region by location. Changes here move the base station and the rocket together."
    static let rowLinkMode = "Link Mode"
    static let rowFrequency = "Frequency"
    /// In place of a frequency while the link hops.
    static let frequencyHopping = "Hopping"
    /// IREC, under "Starts on" there: both boards keep the channel.
    static let startsOnBoth =
        "The base station and the rocket start on the last frequency they used together."
    static let powerTitle = "Power"
    static let rowTransmitPower = "Transmit Power"
    static let rowRegionLimit = "Region Limit"
    /// The region's limit for the link mode on screen, and never more than the
    /// radio can send, as in `limits`.
    static func regionLimit(_ p: LoraRegionProfile, hopping: Bool) -> String? {
        LoraRegion.limitDbm(p, hopping: hopping).map { "\(min($0, LoraRegionTable.moduleMaxDbm)) dBm" }
    }

    /// lrg == 0: the device keeps its transmitter off.
    static let transmitterOff =
        "LoRa transmit is off until a region is set. Wait for the rocket\u{2019}s GNSS fix, allow location for this app, or pick a region."

    /// Power above the region's limit for the link mode in use. `hopHelps`:
    /// Frequency Hopping has a higher limit there (`hoppingRaisesLimit`).
    /// `hopBandwidthKHz`: the bandwidth to set first (`hopBandwidthNeeded`).
    static func aboveLimit(regionName: String, limitDbm: Int, hopHelps: Bool,
                           hopBandwidthKHz: Int? = nil) -> String {
        let hop = hopBandwidthKHz.map { "set the bandwidth to \($0) kHz and switch Link Mode to Frequency Hopping" }
            ?? "switch Link Mode to Frequency Hopping"
        if limitDbm < LoraRegionTable.moduleMinDbm {
            let lead = "The \(regionName) limit is \(limitDbm) dBm, below this radio\u{2019}s lowest setting of \(LoraRegionTable.moduleMinDbm) dBm."
            return hopHelps ? lead + " " + hop.prefix(1).uppercased() + hop.dropFirst() + " to get under it." : lead
        }
        let lead = "This is above the \(regionName) limit of \(limitDbm) dBm. Lower the power to \(limitDbm) dBm or less"
        return hopHelps ? lead + ", or " + hop + "." : lead + "."
    }

    /// The Link Mode footer when a board reports hopping unavailable.
    static func hopUnavailable(_ why: LoraRegion.HopUnavailable, regionName: String?) -> String {
        switch why {
        case .region:
            return "Frequency hopping isn\u{2019}t available in \(regionName ?? "this region")."
        case .bandwidth(let w):
            return "Set the bandwidth to \(w) kHz to use frequency hopping."
        case .modulation:
            return "Lower the spreading factor to use frequency hopping."
        }
    }

    /// "lrh": the region in force, but the board sends nothing (#2030).
    static func transmitHeld(_ why: Int, regionName: String) -> String? {
        switch why {
        case 1: return "LoRa transmit is off: \(regionName) requires listen before talk, which this board can\u{2019}t do."
        case 2: return "LoRa transmit is off: frames are too long for \(regionName). Lower the spreading factor or widen the bandwidth."
        default: return nil
        }
    }

    /// No region, and the rocket's own fix is outside the table: waiting
    /// helps no more (#2035).
    static let transmitterOffPick = "LoRa transmit is off. Pick a region."

    /// A base station whose rocket reports another region (#2034).
    static func rocketRegionDiffers(rocketRegionName: String) -> String {
        "A rocket uses \(rocketRegionName). Use one region for the base station and every rocket."
    }

    /// "In use" for a region code from newer firmware (#2035).
    static let newerRegion = "Unknown (update the app)"

    // Transmit power (decided 2026-12-11: the boards run at the most the
    // region allows for the link mode; the user may set more, and the app
    // warns).

    /// Where the power starts for the link mode on screen. `startDbm` is
    /// `LoraRegion.startDbm`, `limitDbm` the region's limit for that mode.
    /// Where the region allows more than the radio can send, its figure is
    /// not shown (user, 2026-12-27): the radio's maximum is the limit there.
    static func powerStart(regionName: String, hopping: Bool, startDbm: Int, limitDbm: Int) -> String {
        if hopping {
            if startDbm < limitDbm {
                return "Rockets and the base station hop at \(startDbm) dBm, this radio\u{2019}s maximum, from every power-on."
            }
            if startDbm > limitDbm {
                return "Rockets and the base station hop at \(startDbm) dBm, this radio\u{2019}s lowest setting, from every power-on."
            }
            return "Rockets and the base station hop at \(startDbm) dBm, the \(regionName) hopping limit, from every power-on."
        }
        if startDbm < limitDbm {
            return "Every power-on starts at \(startDbm) dBm, this radio\u{2019}s maximum."
        }
        if startDbm > limitDbm {
            return "Every power-on starts at \(startDbm) dBm, this radio\u{2019}s lowest setting."
        }
        return "Every power-on starts at \(startDbm) dBm, the \(regionName) one-channel limit."
    }

    /// Hopping: the cap on everything sent on one channel (the region's
    /// one-channel start, `startDbm(p, hopping: false)`; firmware
    /// loraFrameTxDbm and the rendezvous visits).
    static func powerHopping(oneChannelDbm: Int) -> String {
        "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel stays at or under \(oneChannelDbm) dBm."
    }

    /// Hopping where the one-channel limit is under this radio's lowest
    /// setting (`LoraRegion.oneChannelAboveLimit`, #2025): a warning, in
    /// place of `powerHopping`.
    static func oneChannelAboveLimit(regionName: String, oneChannelDbm: Int, limitDbm: Int) -> String {
        "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at \(oneChannelDbm) dBm, this radio\u{2019}s lowest setting. That is above the \(regionName) one-channel limit of \(limitDbm) dBm."
    }

    /// Hopping: where a change goes (BS cmd 18: the base station and every
    /// rocket it hears, RAM only, cleared by a region change).
    static let powerHopChange = "A change goes to the base station and every rocket it hears, and lasts until each powers off or the region changes."

    /// Fixed Channel: cmd 10, the base station's transaction.
    static let powerFixed = "Sets transmit power on the base station and rocket. Rolls back if the rocket can't be reached."

    /// Hopping, on base station firmware that reports no hopping power.
    static let powerHoppingNeedsUpdate = "Update this base station\u{2019}s firmware to change power while hopping."

    // The pad telemetry rate (cmd 87, "lrp"), rocket only.
    static let padRateLabel = "Full rate on the pad"

    /// Permille of each hour as a percentage: 100 -> "10%", 25 -> "2.5%".
    static func percentText(dutyPermille: Int) -> String {
        dutyPermille % 10 == 0 ? "\(dutyPermille / 10)%" : "\(dutyPermille / 10).\(dutyPermille % 10)%"
    }

    /// Automatic, in a region with an airtime limit.
    static func padRateAutomatic(regionName: String, dutyPermille: Int) -> String {
        "Automatic spaces pad frames to fit the \(regionName) limit of \(percentText(dutyPermille: dutyPermille)) airtime per hour and keeps a share for the flight. In flight the rocket always sends every frame, and after landing at least one every 10 s."
    }

    /// Full rate, in a region with an airtime limit: a warning, never a block.
    static func padRateFull(regionName: String, dutyPermille: Int) -> String {
        "Full rate ignores the \(regionName) limit of \(percentText(dutyPermille: dutyPermille)) airtime per hour on the pad. Turn it off to space pad frames by the limit."
    }

    /// Full rate where the region in force has no airtime limit.
    static let padRateNoLimit = "This region has no airtime limit, so the rocket sends every frame either way."

    /// The caption under the pad rate switch.
    static func padRateNote(full: Bool, region: UInt8, dutyPermille: Int) -> String {
        guard dutyPermille > 0, let p = LoraRegion.profile(region) else { return padRateNoLimit }
        return full ? padRateFull(regionName: p.name, dutyPermille: dutyPermille)
                    : padRateAutomatic(regionName: p.name, dutyPermille: dutyPermille)
    }

    /// "42 s of 360 s this hour".
    static func airtimeText(usedMs: Int, dutyPermille: Int) -> String {
        let budgetS = dutyPermille * 3600 / 1000
        return "\(usedMs / 1000) s of \(budgetS) s this hour"
    }

    // Frequency Scan, with a region in force.
    static func scanBandNote(bwText: String, regionName: String) -> String {
        "Only channels whose full \(bwText) kHz bandwidth fits the \(regionName) bands are listed."
    }

    static func scanNoChoice(regionName: String, loMHz: Double, hiMHz: Double) -> String {
        "No channel in this scan fits the \(regionName) bands at the current bandwidth. Scan \(mhz(loMHz))\u{2013}\(mhz(hiMHz)) MHz."
    }

    static func mhz(_ v: Double) -> String {
        v == v.rounded() ? String(format: "%.0f", v) : String(format: "%g", v)
    }
}

import XCTest
import CoreLocation
@testable import TinkerRocketApp

/// LoRa band by region, as the app runs it: the grid lookup, the channel rule,
/// the power helpers, the words, the config and telemetry keys, and the bytes
/// the region picker and the phone's region send. The expected regions and
/// channel cases are the firmware's own (tests_cpp/test_lora_region.cpp), so
/// the app and the boards cannot disagree about where a place is or which
/// channel it allows. The Android twins are LoraRegionTest,
/// LoraRegionSessionTest and LoraRegionWireTest: same cases.
final class LoraRegionTests: XCTestCase {

    private func code(_ id: String) -> UInt8 { LoraRegionTable.profiles.first { $0.id == id }!.code }
    private func profile(_ id: String) -> LoraRegionProfile { LoraRegionTable.profiles.first { $0.id == id }! }

    // MARK: - Grid

    func testGridDecodesToAnLrg1Blob() {
        let g = LoraRegion.grid
        XCTAssertGreaterThan(g.count, 16)
        XCTAssertEqual(String(bytes: g[0..<4], encoding: .ascii), "LRG1")
        XCTAssertEqual(g[4], 10, "0.1 degree cells")
    }

    func testLookupKnownCities() {
        let cases: [(Double, Double, String)] = [
            (40.85, -119.1, "US"),    // Black Rock
            (32.99, -106.97, "US"),   // Spaceport America
            (28.4, -80.6, "US"),      // Cape Canaveral
            (21.3, -157.85, "US"),    // Honolulu
            (18.45, -66.1, "US"),     // San Juan
            (45.42, -75.7, "CA"),     // Ottawa
            (19.43, -99.13, "MX"),    // Mexico City
            (-23.55, -46.63, "BR"),   // Sao Paulo
            (-34.6, -58.4, "AR"),     // Buenos Aires
            (-33.45, -70.67, "CL"),   // Santiago
            (-31.2, 136.8, "AU"),     // Woomera
            (-36.85, 174.76, "NZ"),   // Auckland
            (-43.95, -176.55, "NZ"),  // Chatham Islands
            (52.52, 13.4, "EU"),      // Berlin
            (28.3, -16.5, "EU"),      // Tenerife
            (67.89, 21.1, "EU"),      // Esrange
            (51.5, -0.12, "UK"),      // London
            (55.75, 37.6, "RU"),      // Moscow
            (32.08, 34.78, "IL"),     // Tel Aviv
            (-26.2, 28.05, "ZA"),     // Johannesburg
            (28.6, 77.2, "IN"),       // New Delhi
            (39.9, 116.4, "CN"),      // Beijing
            (30.4, 130.97, "JP"),     // Tanegashima
            (37.57, 126.98, "KR"),    // Seoul
            (25.03, 121.56, "TW"),    // Taipei
            (22.32, 114.17, "HK"),    // Hong Kong
            (1.35, 103.82, "SG"),     // Singapore
            (3.14, 101.69, "MY"),     // Kuala Lumpur
            (13.75, 100.5, "TH"),     // Bangkok
        ]
        for (lat, lon, id) in cases {
            XCTAssertEqual(LoraRegion.lookup(lat: lat, lon: lon), code(id), "\(id) at \(lat), \(lon)")
        }
    }

    func testLookupBorderCells() {
        XCTAssertEqual(LoraRegion.lookup(lat: 31.76, lon: -106.49), LoraRegion.border, "El Paso")
        XCTAssertEqual(LoraRegion.lookup(lat: 46.2, lon: 6.14), LoraRegion.border, "Geneva")
        XCTAssertEqual(LoraRegion.lookup(lat: -29.31, lon: 27.48), LoraRegion.border, "Maseru")
    }

    func testLookupNoRegion() {
        XCTAssertEqual(LoraRegion.lookup(lat: 47.37, lon: 8.54), LoraRegion.none, "Zurich: not in the table")
        XCTAssertEqual(LoraRegion.lookup(lat: 59.9, lon: 10.75), LoraRegion.none, "Oslo")
        XCTAssertEqual(LoraRegion.lookup(lat: 30.0, lon: -40.0), LoraRegion.none, "mid-Atlantic")
        XCTAssertEqual(LoraRegion.lookup(lat: 5.16, lon: -52.65), LoraRegion.none, "Kourou")
        XCTAssertEqual(LoraRegion.lookup(lat: .nan, lon: 0), LoraRegion.none)
        XCTAssertEqual(LoraRegion.lookup(lat: 0, lon: .nan), LoraRegion.none)
        XCTAssertEqual(LoraRegion.lookup(lat: 91, lon: 0), LoraRegion.none)
        XCTAssertEqual(LoraRegion.lookup(lat: 0, lon: 181), LoraRegion.none)
    }

    func testLookupWrapsAtTheDateLine() {
        XCTAssertEqual(LoraRegion.lookup(lat: -16.5, lon: -180), LoraRegion.lookup(lat: -16.5, lon: 180))
    }

    func testLookupIsGarbageSafe() {
        let g = LoraRegion.grid
        XCTAssertEqual(LoraRegion.lookup([], lat: 52.52, lon: 13.4), LoraRegion.none)
        XCTAssertEqual(LoraRegion.lookup(Array(g.prefix(15)), lat: 52.52, lon: 13.4), LoraRegion.none)
        var badMagic = g
        badMagic[0] = UInt8(ascii: "X")
        XCTAssertEqual(LoraRegion.lookup(badMagic, lat: 52.52, lon: 13.4), LoraRegion.none)
        // Header and row offsets with no run data: every row points past the end.
        let rows = Int(g[6]) | (Int(g[7]) << 8)
        XCTAssertEqual(LoraRegion.lookup(Array(g.prefix(16 + 4 * rows)), lat: 52.52, lon: 13.4), LoraRegion.none)
        // Header promising more rows than the blob holds.
        var tooManyRows = Array(g.prefix(64))
        tooManyRows[6] = 0xFF; tooManyRows[7] = 0x7F
        XCTAssertEqual(LoraRegion.lookup(tooManyRows, lat: 52.52, lon: 13.4), LoraRegion.none)
        // Zero K, rows or cols.
        for i in [4, 6, 8] {
            var z = g
            z[i] = 0
            if i != 4 { z[i + 1] = 0 }
            XCTAssertEqual(LoraRegion.lookup(z, lat: 52.52, lon: 13.4), LoraRegion.none, "zero at byte \(i)")
        }
        // Random bytes behind a valid magic never trap.
        var rng = SystemRandomNumberGenerator()
        for _ in 0..<500 {
            var b = (0..<Int.random(in: 16..<400, using: &rng)).map { _ in UInt8.random(in: 0...255, using: &rng) }
            b[0] = 0x4C; b[1] = 0x52; b[2] = 0x47; b[3] = 0x31
            _ = LoraRegion.lookup(b, lat: .random(in: -90...90), lon: .random(in: -180...180))
        }
        // A truncated real grid answers a region or none, never traps.
        _ = LoraRegion.lookup(Array(g.prefix(g.count / 2)), lat: -34.6, lon: -58.4)
    }

    func testPhoneRegionSendsABorderCellAsUnknown() {
        XCTAssertEqual(LoraRegion.phoneRegion(lat: 31.76, lon: -106.49), LoraRegion.none)
        XCTAssertEqual(LoraRegion.phoneRegion(lat: 40.85, lon: -119.1), code("US"))
        XCTAssertEqual(LoraRegion.phoneRegion(lat: 47.37, lon: 8.54), LoraRegion.none)
    }

    // MARK: - Table

    func testNamesAndPickerList() {
        XCTAssertEqual(LoraRegion.name(code("EU")), "European Union")
        XCTAssertNil(LoraRegion.name(0))
        XCTAssertNil(LoraRegion.name(255))
        XCTAssertNil(LoraRegion.name(UInt8(LoraRegionTable.profiles.count + 1)))
        let codes = LoraRegion.pickerCodes
        XCTAssertEqual(codes.first, LoraRegion.none, "Automatic first")
        XCTAssertEqual(codes.count, 1 + LoraRegionTable.profiles.count)
        XCTAssertEqual(LoraRegionTable.profiles.count, 23)
        XCTAssertEqual(LoraRegionText.optionName(0), "Automatic")
        XCTAssertEqual(LoraRegionText.optionName(1), "United States")
        XCTAssertEqual(LoraRegionText.optionName(23), "IREC")
    }

    func testCommandPayloadSendsOnlyCodesTheTableKnows() {
        XCTAssertEqual(LoraRegion.commandPayload(0), Data([0]))
        XCTAssertEqual(LoraRegion.commandPayload(9), Data([9]))
        XCTAssertEqual(LoraRegion.commandPayload(22), Data([22]))
        XCTAssertEqual(LoraRegion.commandPayload(23), Data([23]))
        XCTAssertEqual(LoraRegion.commandPayload(24), Data([0]))
        XCTAssertEqual(LoraRegion.commandPayload(255), Data([0]))
    }

    // MARK: - Channels (tests_cpp/test_lora_region.cpp)

    func testChannelAllowedMatchesTheFirmware() {
        func ok(_ id: String, _ f: Double, _ bw: Double) -> Bool {
            LoraRegion.channelAllowed(profile(id), freqMHz: f, bwKHz: bw)
        }
        XCTAssertTrue(ok("EU", 869.525, 250))
        XCTAssertTrue(ok("EU", 869.525, 125))
        XCTAssertFalse(ok("EU", 869.55, 250), "spills past 869.65")
        XCTAssertFalse(ok("EU", 869.525, 500), "wider than EU allows")
        XCTAssertFalse(ok("EU", 915.0, 250))

        // IREC: one 500 kHz channel, whole inside one of its three ranges.
        for i in 0...14 { XCTAssertTrue(ok("IC", 913.4 + 0.8 * Double(i), 500), "COTS GPS channel \(i)") }
        XCTAssertTrue(ok("IC", 912.6, 500), "the Pit channel")
        XCTAssertTrue(ok("IC", 902.25, 500))
        XCTAssertTrue(ok("IC", 911.75, 500))
        for f in [912.0, 913.0, 925.0, 925.6, 926.8] { XCTAssertFalse(ok("IC", f, 500), "\(f)") }
        XCTAssertFalse(ok("IC", 918.2, 250), "narrower than IREC allows")
        XCTAssertFalse(ok("IC", 918.2, 125))

        XCTAssertTrue(ok("JP", 922.5, 250))
        XCTAssertTrue(ok("JP", 927.9, 250))
        XCTAssertFalse(ok("JP", 922.6, 250), "off the 200 kHz grid")
        XCTAssertFalse(ok("JP", 922.3, 250), "spills below 922.3")
        XCTAssertFalse(ok("JP", 928.1, 250))

        XCTAssertTrue(ok("KR", 922.1, 250))
        XCTAssertTrue(ok("KR", 922.5, 250))
        XCTAssertTrue(ok("KR", 923.3, 250))
        XCTAssertFalse(ok("KR", 921.9, 250))
        XCTAssertFalse(ok("KR", 922.4, 250))

        XCTAssertTrue(ok("IL", 916.0, 125))
        XCTAssertFalse(ok("IL", 916.0, 250))
        XCTAssertTrue(ok("IN", 866.5, 125))
        XCTAssertFalse(ok("IN", 866.5, 250))

        XCTAssertTrue(ok("BR", 905.0, 250))
        XCTAssertFalse(ok("BR", 910.0, 250), "in the gap between Brazil's two bands")
        XCTAssertTrue(ok("BR", 915.125, 250))
        XCTAssertFalse(ok("BR", 915.0, 250))

        XCTAssertTrue(ok("HK", 919.75, 250))
        XCTAssertFalse(ok("HK", 922.5, 250), "922.5 is in Hong Kong's hopping band only")

        XCTAssertFalse(LoraRegion.channelAllowed(nil, freqMHz: 915, bwKHz: 250))
        let au = profile("AU")
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: .nan, bwKHz: 250))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: 922.5, bwKHz: .nan))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: 0, bwKHz: 250))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: 922.5, bwKHz: 0))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: -922.5, bwKHz: 250))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: .infinity, bwKHz: 250))
        XCTAssertFalse(LoraRegion.channelAllowed(au, freqMHz: 922.5, bwKHz: .infinity))
        XCTAssertFalse(LoraRegion.channelAllowed(code: 0, freqMHz: 915, bwKHz: 250), "no region")
    }

    // MARK: - Power

    func testLimitFollowsTheLinkMode() {
        XCTAssertEqual(LoraRegion.limitDbm(profile("US"), hopping: false), -4)
        XCTAssertEqual(LoraRegion.limitDbm(profile("US"), hopping: true), 30)
        XCTAssertEqual(LoraRegion.limitDbm(profile("CL"), hopping: true), 24, "no hopping profile: fixed figure")
        XCTAssertNil(LoraRegion.limitDbm(nil, hopping: false))
        XCTAssertTrue(LoraRegion.hoppingRaisesLimit(profile("US"), hopping: false))
        XCTAssertFalse(LoraRegion.hoppingRaisesLimit(profile("US"), hopping: true))
        XCTAssertFalse(LoraRegion.hoppingRaisesLimit(profile("EU"), hopping: false))
    }

    func testPowerAboveLimitTrustsTheDeviceForThePowerItReports() {
        XCTAssertTrue(LoraRegion.powerAboveLimit(pickDbm: 17, reportedDbm: 17, reportedAbove: true, limitDbm: 20))
        XCTAssertFalse(LoraRegion.powerAboveLimit(pickDbm: 17, reportedDbm: 17, reportedAbove: false, limitDbm: -4))
        XCTAssertTrue(LoraRegion.powerAboveLimit(pickDbm: 17, reportedDbm: 10, reportedAbove: false, limitDbm: 13))
        XCTAssertFalse(LoraRegion.powerAboveLimit(pickDbm: 10, reportedDbm: 17, reportedAbove: true, limitDbm: 13))
        XCTAssertFalse(LoraRegion.powerAboveLimit(pickDbm: 13, reportedDbm: nil, reportedAbove: nil, limitDbm: 13),
                       "at the limit")
    }

    /// Decided 2026-12-11: hopping starts at the most the region allows for
    /// hopping, within this radio's range; Fixed Channel at the one-channel
    /// figure. The firmware's own test: LoraHopPower.StartsAtTheMostEachHoppingRegionAllows.
    func testStartPowerFollowsTheLinkMode() {
        for id in ["US", "CA", "BR", "TW"] {
            XCTAssertEqual(LoraRegion.startDbm(profile(id), hopping: false), -4, id)
            XCTAssertEqual(LoraRegion.startDbm(profile(id), hopping: true), 22, id)
        }
        XCTAssertEqual(LoraRegion.startDbm(profile("HK"), hopping: false), 10)
        XCTAssertEqual(LoraRegion.startDbm(profile("HK"), hopping: true), 22)
        XCTAssertEqual(LoraRegion.startDbm(profile("MX"), hopping: false), -9, "this radio's lowest setting")
        XCTAssertEqual(LoraRegion.startDbm(profile("CL"), hopping: true), 22, "no hopping profile: the fixed figure")
        for p in LoraRegionTable.profiles where !p.hopBands.isEmpty {
            XCTAssertEqual(LoraRegion.startDbm(p, hopping: true),
                           min(p.hopLimitDbm, LoraRegionTable.moduleMaxDbm), p.id)
        }
    }

    /// The control shows the power of the link mode on screen; firmware
    /// without the hopping power hops at "lpw".
    func testReportedPowerFollowsTheLinkMode() {
        XCTAssertEqual(LoraRegion.reportedPowerDbm(txPowerDbm: -4, hopTxPowerDbm: 22, hopping: true), 22)
        XCTAssertEqual(LoraRegion.reportedPowerDbm(txPowerDbm: -4, hopTxPowerDbm: 22, hopping: false), -4)
        XCTAssertEqual(LoraRegion.reportedPowerDbm(txPowerDbm: 12, hopTxPowerDbm: nil, hopping: true), 12)
        XCTAssertNil(LoraRegion.reportedPowerDbm(txPowerDbm: nil, hopTxPowerDbm: nil, hopping: true))
    }

    // MARK: - Words

    func testTextAboveLimit() {
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "United States", limitDbm: -4, hopHelps: true),
                       "This is above the United States limit of -4 dBm. Lower the power to -4 dBm or less, or switch Link Mode to Frequency Hopping.")
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "European Union", limitDbm: 26, hopHelps: false),
                       "This is above the European Union limit of 26 dBm. Lower the power to 26 dBm or less.")
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "Mexico", limitDbm: -52, hopHelps: true),
                       "The Mexico limit is -52 dBm, below this radio\u{2019}s lowest setting of -9 dBm. Switch Link Mode to Frequency Hopping to get under it.")
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "Mexico", limitDbm: -52, hopHelps: false),
                       "The Mexico limit is -52 dBm, below this radio\u{2019}s lowest setting of -9 dBm.")
    }

    // MARK: - Hopping availability (#2021, #2024)

    func testHopChannelCountMatchesTheFirmware() {
        // tinkerrocket-idf loraChannelCount, printed per region (2026-12-11).
        let want: [String: [Int]] = ["US": [139, 69, 35], "CA": [139, 69, 35], "MX": [139, 69, 35],
                                     "BR": [98, 50, 24], "AR": [69, 35, 17],
                                     "TW": [27, 13, 7], "HK": [27, 13, 7]]
        for (id, counts) in want {
            for (bw, n) in zip([125.0, 250.0, 500.0], counts) {
                XCTAssertEqual(LoraRegion.hopChannelCount(profile(id), bwKHz: bw), n, "\(id) BW\(bw)")
            }
        }
        XCTAssertEqual(LoraRegion.hopChannelCount(profile("EU"), bwKHz: 250), 0)
    }

    func testWhichBandwidthHops() {
        XCTAssertEqual(LoraRegion.hopBandwidthKHz(profile("US")), 500)
        XCTAssertEqual(LoraRegion.hopBandwidthKHz(profile("BR")), 250)
        XCTAssertEqual(LoraRegion.hopBandwidthKHz(profile("AR")), 125)
        XCTAssertEqual(LoraRegion.hopBandwidthKHz(profile("TW")), 250)
        XCTAssertEqual(LoraRegion.hopBandwidthKHz(profile("HK")), 250)
        XCTAssertNil(LoraRegion.hopBandwidthKHz(profile("EU")))
        XCTAssertEqual(LoraRegion.hopBandwidthNeeded(profile("AR"), bwKHz: 250), 125)
        XCTAssertNil(LoraRegion.hopBandwidthNeeded(profile("AR"), bwKHz: 125))
        XCTAssertNil(LoraRegion.hopBandwidthNeeded(profile("US"), bwKHz: 250))
        XCTAssertEqual(LoraRegion.hopBandwidthNeeded(profile("TW"), bwKHz: 500), 250)
    }

    func testWhyHoppingIsUnavailable() {
        XCTAssertEqual(LoraRegion.hopUnavailable(profile("EU"), bwKHz: 250), .region)
        XCTAssertEqual(LoraRegion.hopUnavailable(profile("AR"), bwKHz: 250), .bandwidth(125))
        XCTAssertEqual(LoraRegion.hopUnavailable(profile("TW"), bwKHz: 500), .bandwidth(250))
        XCTAssertEqual(LoraRegion.hopUnavailable(profile("US"), bwKHz: 250), .modulation)
        XCTAssertEqual(LoraRegionText.hopUnavailable(.region, regionName: "European Union"),
                       "Frequency hopping isn\u{2019}t available in European Union.")
        XCTAssertEqual(LoraRegionText.hopUnavailable(.bandwidth(125), regionName: "Argentina"),
                       "Set the bandwidth to 125 kHz to use frequency hopping.")
        XCTAssertEqual(LoraRegionText.hopUnavailable(.modulation, regionName: "United States"),
                       "Lower the spreading factor to use frequency hopping.")
    }

    func testArgentinaAtTwoFiftyIsToldTheBandwidth() {
        let ar = profile("AR")
        XCTAssertTrue(LoraRegion.hoppingRaisesLimit(ar, hopping: false, bwKHz: 250))
        XCTAssertFalse(LoraRegion.hoppingRaisesLimit(profile("EU"), hopping: false, bwKHz: 250))
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "Argentina", limitDbm: -10, hopHelps: true,
                                                 hopBandwidthKHz: 125),
                       "The Argentina limit is -10 dBm, below this radio\u{2019}s lowest setting of -9 dBm. Set the bandwidth to 125 kHz and switch Link Mode to Frequency Hopping to get under it.")
        XCTAssertEqual(LoraRegionText.aboveLimit(regionName: "Argentina", limitDbm: 10, hopHelps: true,
                                                 hopBandwidthKHz: 125),
                       "This is above the Argentina limit of 10 dBm. Lower the power to 10 dBm or less, or set the bandwidth to 125 kHz and switch Link Mode to Frequency Hopping.")
    }

    func testHeldAndDifferingRegionText() {
        XCTAssertEqual(LoraRegionText.transmitHeld(1, regionName: "Japan"),
                       "LoRa transmit is off: Japan requires listen before talk, which this board can\u{2019}t do.")
        XCTAssertEqual(LoraRegionText.transmitHeld(2, regionName: "Japan"),
                       "LoRa transmit is off: frames are too long for Japan. Lower the spreading factor or widen the bandwidth.")
        XCTAssertNil(LoraRegionText.transmitHeld(0, regionName: "Japan"))
        XCTAssertEqual(LoraRegionText.rocketRegionDiffers(rocketRegionName: "Canada"),
                       "A rocket uses Canada. Use one region for the base station and every rocket.")
    }

    func testHeldKeyDecodes() {
        var cfg = RocketConfig()
        BLEDevice.decodeLoraRegion(["lrg": 17, "lrh": 1], into: &cfg)
        XCTAssertEqual(cfg.loraRegionHeld, 1)
        BLEDevice.decodeLoraRegion(["lrg": 17], into: &cfg)
        XCTAssertNil(cfg.loraRegionHeld)
        XCTAssertTrue(BLEDevice.carriesLoraRegion(["lrh": 2]))
    }

    /// "lrk" (IREC): the saved channel a board starts on; absent = none saved.
    func testKeptChannelDecodesAndReads() {
        var cfg = RocketConfig()
        BLEDevice.decodeLoraRegion(["lrg": 23, "lrk": 918.2], into: &cfg)
        XCTAssertEqual(cfg.loraKeptMHz, 918.2)
        var next = RocketConfig()
        BLEDevice.copyLoraRegion(from: cfg, into: &next)
        XCTAssertEqual(next.loraKeptMHz, 918.2, "a config frame without region keys keeps it")
        BLEDevice.decodeLoraRegion(["lrg": 23], into: &cfg)
        XCTAssertNil(cfg.loraKeptMHz)
        XCTAssertTrue(BLEDevice.carriesLoraRegion(["lrk": 918.2]))

        let ic = profile("IC")
        XCTAssertEqual(LoraRegionTable.profiles.filter(\.keepsChannel).map(\.id), ["IC"])
        XCTAssertEqual(LoraRegionText.startsOn(ic, keptMHz: nil), "912.6 MHz")
        XCTAssertEqual(LoraRegionText.startsOn(ic, keptMHz: 918.2), "918.2 MHz")
        XCTAssertEqual(LoraRegionText.startsOnNote(ic, keptMHz: nil),
                       "Change the frequency in the base station\u{2019}s settings. Once it hears the rocket there, "
                           + "both start on that channel.")
        XCTAssertEqual(LoraRegionText.startsOnNote(ic, keptMHz: 918.2),
                       "This board keeps its channel when it is switched off. To go back to 912.6 MHz, pick Automatic, then IREC.")
    }

    // #2031: a fix good enough to name the country.
    func testPhoneRegionNeedsARecentFix() {
        XCTAssertTrue(LocationManager.regionFixUsable(accuracyM: 30, ageS: 5))
        XCTAssertTrue(LocationManager.regionFixUsable(accuracyM: 5_000, ageS: 300))   // approximate location
        XCTAssertFalse(LocationManager.regionFixUsable(accuracyM: 20_000, ageS: 5))
        XCTAssertFalse(LocationManager.regionFixUsable(accuracyM: 30, ageS: 3_600))   // cached from a trip
        XCTAssertFalse(LocationManager.regionFixUsable(accuracyM: -1, ageS: 5))
        XCTAssertFalse(LocationManager.regionFixUsable(accuracyM: nil, ageS: 5))
    }

    func testTextPower() {
        XCTAssertEqual(LoraRegionText.powerStart(regionName: "United States", hopping: true, startDbm: 22, limitDbm: 30),
                       "Rockets and the base station hop at 22 dBm, this radio\u{2019}s maximum, from every power-on.")
        XCTAssertEqual(LoraRegionText.powerStart(regionName: "Argentina", hopping: true, startDbm: 22, limitDbm: 22),
                       "Rockets and the base station hop at 22 dBm, the Argentina hopping limit, from every power-on.")
        XCTAssertEqual(LoraRegionText.powerStart(regionName: "United States", hopping: false, startDbm: -4, limitDbm: -4),
                       "Every power-on starts at -4 dBm, the United States one-channel limit.")
        XCTAssertEqual(LoraRegionText.powerStart(regionName: "Mexico", hopping: false, startDbm: -9, limitDbm: -52),
                       "Every power-on starts at -9 dBm, this radio\u{2019}s lowest setting.")
        XCTAssertEqual(LoraRegionText.powerStart(regionName: "Australia", hopping: false, startDbm: 22, limitDbm: 27),
                       "Every power-on starts at 22 dBm, this radio\u{2019}s maximum.")
        XCTAssertEqual(LoraRegionText.powerHopping(oneChannelDbm: -4),
                       "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel stays at or under -4 dBm.")
        XCTAssertEqual(LoraRegionText.powerHopChange,
                       "A change goes to the base station and every rocket it hears, and lasts until each powers off or the region changes.")
        XCTAssertEqual(LoraRegionText.powerFixed,
                       "Sets transmit power on the base station and rocket. Rolls back if the rocket can't be reached.")
        XCTAssertEqual(LoraRegionText.powerHoppingNeedsUpdate,
                       "Update this base station\u{2019}s firmware to change power while hopping.")
    }

    /// #2025: Mexico and Argentina's one-channel limits sit under this
    /// radio's lowest setting, so hopping there warns about what still goes
    /// on one channel. Only while hopping, and only there.
    func testOneChannelAboveLimitWhileHopping() {
        for id in ["MX", "AR"] {
            let p = LoraRegion.profile(code(id))!
            XCTAssertTrue(LoraRegion.oneChannelAboveLimit(p, hopping: true), id)
            XCTAssertFalse(LoraRegion.oneChannelAboveLimit(p, hopping: false), id)
        }
        for id in ["US", "CA", "BR", "TW", "HK", "AU", "EU", "JP"] {
            guard let p = LoraRegion.profile(code(id)) else { XCTFail(id); continue }
            XCTAssertFalse(LoraRegion.oneChannelAboveLimit(p, hopping: true), id)
        }
        let mx = LoraRegion.profile(code("MX"))!
        XCTAssertEqual(LoraRegionText.oneChannelAboveLimit(regionName: mx.name,
                                                           oneChannelDbm: LoraRegion.startDbm(mx, hopping: false),
                                                           limitDbm: mx.fixedLimitDbm),
                       "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at -9 dBm, this radio\u{2019}s lowest setting. That is above the Mexico one-channel limit of -52 dBm.")
        let ar = LoraRegion.profile(code("AR"))!
        XCTAssertEqual(LoraRegionText.oneChannelAboveLimit(regionName: ar.name,
                                                           oneChannelDbm: LoraRegion.startDbm(ar, hopping: false),
                                                           limitDbm: ar.fixedLimitDbm),
                       "Before a rocket starts hopping (on the pad, once its GNSS fix holds), anything sent on one channel goes out at -9 dBm, this radio\u{2019}s lowest setting. That is above the Argentina one-channel limit of -10 dBm.")
    }

    func testTextRowsAndNotices() {
        XCTAssertEqual(LoraRegionText.optionName(0), "Automatic")
        XCTAssertEqual(LoraRegionText.optionName(code("JP")), "Japan")
        XCTAssertEqual(LoraRegionText.footer,
                       "Automatic picks the region by location. The limits are those of the region in use.")
        XCTAssertEqual(LoraRegionText.airtimeText(usedMs: 42_500, dutyPermille: 100), "42 s of 360 s this hour")
        XCTAssertEqual(LoraRegionText.transmitterOff,
                       "LoRa transmit is off until a region is set. Wait for the rocket\u{2019}s GNSS fix, allow location for this app, or pick a region.")
    }

    /// The limits the section lists for the region in use (user 2026-12-27:
    /// in place of which fix or phone set the region).
    /// The power is never shown above what the radio can send (22 dBm), whatever
    /// the region allows (user 2026-12-27): the United States lets a hopper
    /// send 30 dBm, the European Union 26.
    func testTextLimits() {
        func lines(_ id: String, duty: Int? = nil) -> [String] {
            LoraRegionText.limits(LoraRegion.profile(code(id))!, dutyPermille: duty).map { "\($0.label): \($0.value)" }
        }
        // One channel and hopping have a power limit each.
        XCTAssertEqual(lines("US"), ["Band: 902\u{2013}928 MHz", "Bandwidth: Up to 500 kHz",
                                     "Power, one channel: Up to -4 dBm", "Power, hopping: Up to 22 dBm"])
        // Hopping needs a narrower bandwidth there (#2021).
        XCTAssertEqual(lines("AR"), ["Band: 915\u{2013}928 MHz",
                                     "Bandwidth, one channel: Up to 500 kHz", "Bandwidth, hopping: Up to 125 kHz",
                                     "Power, one channel: Up to -10 dBm", "Power, hopping: Up to 22 dBm"])
        // Two bands.
        XCTAssertEqual(lines("BR").first, "Band: 902\u{2013}907.5, 915\u{2013}928 MHz")
        // One channel in one band, hopping in another.
        XCTAssertEqual(Array(lines("HK").prefix(2)),
                       ["Band, one channel: 919.5\u{2013}920 MHz", "Band, hopping: 920\u{2013}925 MHz"])
        // A region that never hops has one line each. An airtime limit.
        XCTAssertEqual(lines("EU"), ["Band: 869.4\u{2013}869.65 MHz", "Bandwidth: Up to 250 kHz",
                                     "Power: Up to 22 dBm", "Airtime: Up to 10% of each hour"])
        // IREC: three ranges, one bandwidth, never hopping.
        XCTAssertEqual(lines("IC"), ["Band: 902\u{2013}912, 912\u{2013}913, 913\u{2013}925 MHz", "Bandwidth: 500 kHz",
                                     "Power: Up to 22 dBm"])
        XCTAssertEqual(LoraRegion.hopUnavailable(profile("IC"), bwKHz: 500), .region)
        // A channel grid, a longest send, and listening first.
        XCTAssertEqual(lines("JP"), ["Band: 922.3\u{2013}928.1 MHz", "Bandwidth: Up to 250 kHz",
                                     "Channels: Every 200 kHz from 922.5 MHz", "Power: Up to 13 dBm",
                                     "Airtime: Up to 10% of each hour", "Longest send: 200 ms",
                                     "Listen before talk: Required"])
        XCTAssertEqual(Array(lines("KR").suffix(2)), ["Longest send: 4 s", "Listen before talk: Required"])
        // The board's own airtime figure ("lrd") goes before the table's.
        XCTAssertEqual(lines("EU", duty: 25).last, "Airtime: Up to 2.5% of each hour")
        XCTAssertEqual(lines("EU", duty: 0).last, "Power: Up to 22 dBm", "a board that applies no airtime limit")
        XCTAssertEqual(lines("US", duty: 100).last, "Airtime: Up to 10% of each hour")

        // The base station's Channel group: the figures of the link mode beside
        // them, and the power in its own group.
        func channel(_ id: String, hopping: Bool) -> [String] {
            LoraRegionText.limits(LoraRegion.profile(code(id))!, hopping: hopping).map { "\($0.label): \($0.value)" }
        }
        XCTAssertEqual(channel("HK", hopping: false).first, "Band: 919.5\u{2013}920 MHz")
        XCTAssertEqual(channel("HK", hopping: true).first, "Band: 920\u{2013}925 MHz")
        XCTAssertEqual(channel("AR", hopping: true), ["Band: 915\u{2013}928 MHz", "Bandwidth: Up to 125 kHz"])
        XCTAssertEqual(channel("EU", hopping: false), ["Band: 869.4\u{2013}869.65 MHz", "Bandwidth: Up to 250 kHz",
                                                       "Airtime: Up to 10% of each hour"])
        XCTAssertEqual(LoraRegionText.regionLimit(profile("US"), hopping: false), "-4 dBm")
        XCTAssertEqual(LoraRegionText.regionLimit(profile("US"), hopping: true), "22 dBm", "what the radio can send")

        // Every region: a band, a bandwidth and a power, and no line twice.
        for p in LoraRegionTable.profiles {
            let labels = LoraRegionText.limits(p).map(\.label)
            XCTAssertEqual(Set(labels).count, labels.count, "\(p.id): \(labels)")
            for start in [LoraRegionText.rowBand, LoraRegionText.rowBandwidth, LoraRegionText.rowPower] {
                XCTAssertTrue(labels.contains { $0 == start || $0.hasPrefix(start + ", ") }, "\(p.id) has no \(start)")
            }
            // A line for hopping where its figure, as shown, is another.
            let cap = LoraRegionTable.moduleMaxDbm
            XCTAssertEqual(labels.contains("Power, hopping"),
                           LoraRegion.hopBandwidthKHz(p) != nil && min(p.hopLimitDbm, cap) != min(p.fixedLimitDbm, cap), p.id)
            // No power above the radio's own maximum.
            for row in LoraRegionText.limits(p) where row.label.hasPrefix(LoraRegionText.rowPower) {
                let shown = Int(row.value.dropFirst("Up to ".count).dropLast(" dBm".count))
                XCTAssertNotNil(shown, "\(p.id): \(row.value)")
                XCTAssertLessThanOrEqual(shown ?? 99, cap, "\(p.id): \(row.value)")
            }
        }
        XCTAssertGreaterThan(LoraRegion.profile(code("US"))!.hopLimitDbm, LoraRegionTable.moduleMaxDbm,
                             "the case this guards: a region that allows more than the radio sends")
        XCTAssertEqual(LoraRegionText.durationText(ms: 1500), "1500 ms")
    }

    /// The feature reports figures and how to stay within them; it makes no regulatory claims.
    func testTextMakesNoComplianceClaims() {
        var all = [LoraRegionText.footer, LoraRegionText.transmitterOff,
                   LoraRegionText.aboveLimit(regionName: "X", limitDbm: -52, hopHelps: true),
                   LoraRegionText.aboveLimit(regionName: "X", limitDbm: 10, hopHelps: true),
                   LoraRegionText.scanBandNote(bwText: "250", regionName: "X"),
                   LoraRegionText.scanNoChoice(regionName: "X", loMHz: 869.4, hiMHz: 869.65),
                   LoraRegionText.padRateLabel, LoraRegionText.padRateNoLimit,
                   LoraRegionText.padRateAutomatic(regionName: "X", dutyPermille: 100),
                   LoraRegionText.padRateFull(regionName: "X", dutyPermille: 100),
                   LoraRegionText.powerStart(regionName: "X", hopping: true, startDbm: 22, limitDbm: 30),
                   LoraRegionText.powerStart(regionName: "X", hopping: true, startDbm: 22, limitDbm: 22),
                   LoraRegionText.powerStart(regionName: "X", hopping: true, startDbm: -9, limitDbm: -52),
                   LoraRegionText.powerStart(regionName: "X", hopping: false, startDbm: -4, limitDbm: -4),
                   LoraRegionText.powerStart(regionName: "X", hopping: false, startDbm: 22, limitDbm: 27),
                   LoraRegionText.powerStart(regionName: "X", hopping: false, startDbm: -9, limitDbm: -52),
                   LoraRegionText.powerHopping(oneChannelDbm: -4), LoraRegionText.powerHopChange,
                   LoraRegionText.powerFixed, LoraRegionText.powerHoppingNeedsUpdate,
                   LoraRegionText.oneChannelAboveLimit(regionName: "X", oneChannelDbm: -9, limitDbm: -52)]
        for p in LoraRegionTable.profiles {
            all += LoraRegionText.limits(p).flatMap { [$0.label, $0.value] }
        }
        let banned = ["legal", "compliant", "compliance", "certified", "fcc", "regulat", "permitted", "law"]
        for s in all { for w in banned { XCTAssertFalse(s.lowercased().contains(w), "\"\(w)\" in: \(s)") } }
    }

    func testTextPadRate() {
        XCTAssertEqual(LoraRegionText.percentText(dutyPermille: 100), "10%")
        XCTAssertEqual(LoraRegionText.percentText(dutyPermille: 25), "2.5%")
        XCTAssertEqual(LoraRegionText.percentText(dutyPermille: 10), "1%")
        XCTAssertEqual(LoraRegionText.padRateNote(full: false, region: code("EU"), dutyPermille: 100),
                       "Automatic spaces pad frames to fit the European Union limit of 10% airtime per hour and keeps a share for the flight. In flight the rocket always sends every frame, and after landing at least one every 10 s.")
        XCTAssertEqual(LoraRegionText.padRateNote(full: true, region: code("IN"), dutyPermille: 25),
                       "Full rate ignores the India limit of 2.5% airtime per hour on the pad. Turn it off to space pad frames by the limit.")
        XCTAssertEqual(LoraRegionText.padRateNote(full: true, region: code("US"), dutyPermille: 0),
                       LoraRegionText.padRateNoLimit)
        XCTAssertEqual(LoraRegionText.padRateNote(full: true, region: 0, dutyPermille: 0),
                       LoraRegionText.padRateNoLimit)
    }

    // MARK: - Frequency Scan with a region

    private func scan(start: Float, stepKHz: Float, n: Int) -> [FrequencyScanSample] {
        (0..<n).map { FrequencyScanSample(freqMHz: start + stepKHz * Float($0) / 1000, rssiDbm: -100) }
    }

    func testScanPickOffersOnlyTheRegionsChannels() {
        let eu = scan(start: 869.4, stepKHz: 25, n: 11)
        let offer = ScanChannelPick.choices(eu, bwKHz: 250, region: code("EU"))
        XCTAssertEqual(offer.count, 1)
        XCTAssertEqual(offer.first?.freqMHz ?? 0, 869.525, accuracy: 0.001)
        let jp = scan(start: 922.3, stepKHz: 100, n: 59)
        let jpOffer = ScanChannelPick.choices(jp, bwKHz: 250, region: code("JP"))
        XCTAssertFalse(jpOffer.isEmpty)
        XCTAssertTrue(jpOffer.allSatisfy { LoraRegion.channelAllowed(code: code("JP"), freqMHz: $0.freqMHz, bwKHz: 250) })
        XCTAssertFalse(jpOffer.contains { abs($0.freqMHz - 922.6) < 0.001 })
        let rec = ScanChannelPick.recommended(jp, bwKHz: 250, region: code("JP"))
        XCTAssertNotNil(rec)
        XCTAssertEqual(ScanChannelPick.resolve(pickMHz: 922.6, samples: jp, bwKHz: 250, region: code("JP"))?.id,
                       rec?.id, "an off-grid pick falls back")
    }

    func testScanPickNoRegionKeepsThe902To928Rule() {
        let us = scan(start: 902, stepKHz: 500, n: 53)
        XCTAssertEqual(ScanChannelPick.choices(us, bwKHz: 250, region: 0).map(\.freqMHz),
                       ScanChannelPick.choices(us, bwKHz: 250).map(\.freqMHz))
        XCTAssertEqual(ScanChannelPick.choices(us, bwKHz: 250, region: 0).count, 51)
        XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: 915, bwKHz: 250, region: 0))
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: 902, bwKHz: 250, region: 0))
        XCTAssertEqual(ScanChannelPick.choices(us, bwKHz: 250, region: code("US")).map(\.freqMHz),
                       ScanChannelPick.choices(us, bwKHz: 250).map(\.freqMHz))
    }

    func testScanPickWords() {
        XCTAssertEqual(ScanChannelPick.bandNote(bwKHz: 250, region: code("EU")),
                       "Only channels whose full 250 kHz bandwidth fits the European Union bands are listed.")
        XCTAssertEqual(ScanChannelPick.bandNote(bwKHz: 250, region: 0), ScanChannelPick.bandNote(bwKHz: 250))
        XCTAssertEqual(ScanChannelPick.noChoice(region: code("EU")),
                       "No channel in this scan fits the European Union bands at the current bandwidth. Scan 869.4\u{2013}869.65 MHz.")
        XCTAssertEqual(ScanChannelPick.noChoice(region: code("BR")),
                       "No channel in this scan fits the Brazil bands at the current bandwidth. Scan 902\u{2013}928 MHz.")
        XCTAssertEqual(ScanChannelPick.noChoice(region: 0), ScanChannelPick.noChoice)
    }

    // MARK: - Config and telemetry keys

    private func config(_ device: BLEDevice, _ json: String) -> RocketConfig? {
        device.parseTelemetryData(json.data(using: .utf8))
        return device.rocketConfig
    }

    /// A rocket sends its region keys in their own "config_region" frame, right
    /// after "config" (with them, a Mantis config frame would pass the BLE
    /// notify limit).
    func testConfigRegionFrameDecodesOnARocketAndAConfigFrameKeepsIt() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        XCTAssertNil(config(d, #"{"type":"config","sb1":42}"#)?.loraRegion, "no region keys yet")
        let cfg = config(d, #"{"type":"config_region","lrg":9,"lrs":3,"lro":0,"lrf":255,"lrl":26,"lra":false,"lrd":100,"lru":42500}"#)
        XCTAssertEqual(cfg?.servoBias1, 42, "config_region edits only the region fields")
        XCTAssertEqual(cfg?.loraRegion, 9)
        XCTAssertEqual(cfg?.loraRegionSource, .fix)
        XCTAssertEqual(cfg?.loraRegionOverride, 0)
        XCTAssertEqual(cfg?.loraRegionFix, 255, "border cell")
        XCTAssertEqual(cfg?.loraPowerLimitDbm, 26)
        XCTAssertEqual(cfg?.loraPowerAboveLimit, false)
        XCTAssertEqual(cfg?.loraDutyPermille, 100)
        XCTAssertEqual(cfg?.loraAirtimeUsedMs, 42500)
        XCTAssertNil(cfg?.loraRocketRegion, "base station only")

        // The next readback burst starts with a config frame carrying no
        // region keys: the region stays until its config_region lands.
        let again = config(d, #"{"type":"config","sb1":7}"#)
        XCTAssertEqual(again?.servoBias1, 7)
        XCTAssertEqual(again?.loraRegion, 9)
        XCTAssertEqual(again?.loraRegionFix, 255)
        XCTAssertEqual(again?.loraAirtimeUsedMs, 42500)

        // A config_region without "lrf" (no good fix since a restart) clears it.
        let none = config(d, #"{"type":"config_region","lrg":0,"lrs":0,"lro":0,"lra":false,"lrd":0}"#)
        XCTAssertEqual(none?.loraRegion, 0)
        XCTAssertNil(none?.loraRegionFix)
        XCTAssertNil(none?.loraPowerLimitDbm)
        XCTAssertEqual(none?.servoBias1, 7)
    }

    /// Never decoded as a telemetry frame.
    func testConfigRegionFrameIsNotTelemetry() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.parseTelemetryData(Data(#"{"st":"READY"}"#.utf8))
        XCTAssertEqual(d.telemetry.state, "READY")
        d.parseTelemetryData(Data(#"{"type":"config_region","lrg":9,"st":"INFLIGHT"}"#.utf8))
        XCTAssertEqual(d.telemetry.state, "READY")
        XCTAssertEqual(d.rocketConfig?.loraRegion, 9)
    }

    /// "lrp": the rocket's pad rate override; a "config" frame keeps it, and
    /// firmware without the setting leaves it nil (Settings hides the switch).
    func testPadRateReadback() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        XCTAssertNil(config(d, #"{"type":"config_region","lrg":9,"lrd":100}"#)?.loraPadFullRate)
        XCTAssertEqual(config(d, #"{"type":"config_region","lrg":9,"lrd":100,"lrp":true}"#)?.loraPadFullRate, true)
        XCTAssertEqual(config(d, #"{"type":"config","sb1":3}"#)?.loraPadFullRate, true)
        XCTAssertEqual(config(d, #"{"type":"config_region","lrg":9,"lrd":100,"lrp":false}"#)?.loraPadFullRate, false)
    }

    func testConfigKeysBaseStationAndNoRegion() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        let cfg = config(bs, #"{"type":"config","lrg":1,"lrs":3,"lro":0,"lrl":-4,"lra":true,"lrd":0,"lrr":1}"#)
        XCTAssertEqual(cfg?.loraRegion, 1)
        XCTAssertEqual(cfg?.loraPowerAboveLimit, true)
        XCTAssertEqual(cfg?.loraRocketRegion, 1)
        XCTAssertNil(cfg?.loraAirtimeUsedMs)
        let none = config(bs, #"{"type":"config","lrg":0,"lrs":0,"lro":0,"lra":false}"#)
        XCTAssertEqual(none?.loraRegion, 0, "0 = no region, transmitter off")
        XCTAssertNil(none?.loraPowerLimitDbm, "no limit with no region")
    }

    func testConfigKeysAbsentOnOlderFirmwareAndOutOfRangeReadsAsNotReported() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        let old = config(d, #"{"type":"config","sb1":1}"#)
        XCTAssertNotNil(old)
        XCTAssertNil(old?.loraRegion, "older firmware is not the same as no region")
        XCTAssertNil(old?.loraRegionSource)
        let odd = config(d, #"{"type":"config","lrg":300,"lrs":9,"lro":-1,"lrd":-5,"lru":-1}"#)
        XCTAssertNil(odd?.loraRegion)
        XCTAssertNil(odd?.loraRegionSource)
        XCTAssertNil(odd?.loraRegionOverride)
        XCTAssertNil(odd?.loraDutyPermille)
        XCTAssertNil(odd?.loraAirtimeUsedMs)
    }

    /// "lhp"/"lhpa": the hopping power. A base station sends it in "config";
    /// a rocket in "config_region", and its "config" frames keep it.
    func testHopPowerReadback() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        let b = config(bs, #"{"type":"config","lpw":-4,"lhd":false,"lrg":1,"lrl":30,"lra":false,"lhp":22,"lhpa":true}"#)
        XCTAssertEqual(b?.loraTxPower, -4, "the Fixed Channel power keeps its key")
        XCTAssertEqual(b?.loraHopTxPower, 22)
        XCTAssertEqual(b?.loraHopTxAuto, true)

        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        XCTAssertNil(config(d, #"{"type":"config","lpw":-4}"#)?.loraHopTxPower, "older firmware")
        let r = config(d, #"{"type":"config_region","lrg":1,"lhp":25,"lhpa":false}"#)
        XCTAssertEqual(r?.loraHopTxPower, 25)
        XCTAssertEqual(r?.loraHopTxAuto, false)
        XCTAssertEqual(config(d, #"{"type":"config","lpw":-4}"#)?.loraHopTxPower, 25, "config keeps it")
        XCTAssertNil(config(d, #"{"type":"config_region","lrg":1,"lhp":300}"#)?.loraHopTxPower,
                     "out of range reads as not reported")
    }

    /// cmd 18 [dbm:i8] to a base station that reports "lhp", refused like
    /// cmd 10 otherwise; above the limit goes too (the app warns).
    func testHopPowerSendsCmd18() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        var sent: [Data] = []
        bs.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        _ = config(bs, #"{"type":"config","lf":915.0,"lsf":8,"lbw":250.0,"lcr":5,"lpw":-4,"lhd":false}"#)
        bs.isConnected = true
        bs.parseTelemetryData(Data(#"{"rid":7,"run":"Atlas","st":"READY"}"#.utf8))
        XCTAssertNil(bs.autoApplyRefusalReason())

        XCTAssertFalse(bs.autoApplyHopTxPower(18), "firmware without the hopping power")
        XCTAssertTrue(sent.isEmpty)

        _ = config(bs, #"{"type":"config","lf":915.0,"lsf":8,"lbw":250.0,"lcr":5,"lpw":-4,"lhd":false,"lhp":22,"lhpa":true,"lra":false}"#)
        XCTAssertTrue(bs.autoApplyHopTxPower(-9))
        XCTAssertEqual(sent, [Data([18, 0xF7])])
        XCTAssertEqual(bs.rocketConfig?.loraHopTxPower, -9, "local echo")
        XCTAssertEqual(bs.rocketConfig?.loraHopTxAuto, false)
        XCTAssertNil(bs.rocketConfig?.loraPowerAboveLimit, "the readback answers for the new power")
        XCTAssertEqual(bs.rocketConfig?.loraTxPower, -4, "the Fixed Channel power is untouched")

        bs.isConnected = false
        XCTAssertFalse(bs.autoApplyHopTxPower(22))
        XCTAssertEqual(sent.count, 1)
    }

    func testTelemetryKey() throws {
        let t = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"st":"READY","lrg":9}"#.utf8))
        XCTAssertEqual(t.lora_region, 9)
        let none = try JSONDecoder().decode(TelemetryData.self, from: Data(#"{"st":"READY"}"#.utf8))
        XCTAssertNil(none.lora_region, "omitted when 0")
    }

    // MARK: - Command bytes

    func testOverrideToARocketGoesStraight() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        _ = config(d, #"{"type":"config","lrg":1,"lro":0}"#)
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        d.sendLoRaRegionOverride(9)
        XCTAssertEqual(sent, [Data([85, 9])])
        XCTAssertEqual(d.rocketConfig?.loraRegionOverride, 9, "local echo")
    }

    func testPadRateGoesStraightToTheRocket() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        _ = config(d, #"{"type":"config_region","lrg":9,"lrd":100,"lrp":false}"#)
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        d.sendLoRaPadFullRate(true)
        XCTAssertEqual(d.rocketConfig?.loraPadFullRate, true, "local echo")
        d.sendLoRaPadFullRate(false)
        XCTAssertEqual(sent, [Data([87, 1]), Data([87, 0])])
        XCTAssertEqual(d.rocketConfig?.loraPadFullRate, false)
    }

    func testOverrideToABaseStationAlsoReachesItsRockets() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        XCTAssertTrue(bs.isBaseStation)
        var sent: [Data] = []
        bs.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        bs.sendLoRaRegionOverride(0)    // Automatic
        bs.sendLoRaRegionOverride(16)   // Japan
        bs.sendLoRaRegionOverride(99)   // not a region: goes as Automatic
        XCTAssertEqual(sent, [Data([85, 0]), Data([50, 0xFF, 85, 0]),
                              Data([85, 16]), Data([50, 0xFF, 85, 16]),
                              Data([85, 0]), Data([50, 0xFF, 85, 0])])
    }

    /// "Order and reach": the base station's own 85 before its relay, and a
    /// rocket on its own link gets its 85 over BLE, since a relay cannot reach
    /// it when neither end had a region.
    func testOverrideFansOutToEveryConnectedBoard() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        let rocket = BLEDevice(peripheral: nil, name: "TR-R-Test")
        let gone = BLEDevice(peripheral: nil, name: "TR-R-Gone")
        bs.isConnected = true
        rocket.isConnected = true
        var log: [String] = []
        func tap(_ d: BLEDevice, _ tag: String) {
            d.commandTap = { cmd, payload in log.append("\(tag):" + ([cmd] + [UInt8](payload)).map(String.init).joined(separator: ",")) }
        }
        tap(bs, "bs"); tap(rocket, "rocket"); tap(gone, "gone")

        // Picked on the base station's settings.
        BLEDevice.sendLoRaRegionOverride(9, first: bs, others: [bs, rocket, gone])
        XCTAssertEqual(log, ["bs:85,9", "bs:50,255,85,9", "rocket:85,9"])

        // Picked on the rocket's settings.
        log.removeAll()
        BLEDevice.sendLoRaRegionOverride(16, first: rocket, others: [bs, rocket, gone])
        XCTAssertEqual(log, ["rocket:85,16", "bs:85,16", "bs:50,255,85,16"])
    }

    func testPhoneRegionSentOnChangeOnlyAndABorderGoesAsUnknown() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        let lm = LocationManager()
        lm.userAccuracy = 20
        lm.userFixTime = Date()
        lm.userLocation = CLLocationCoordinate2D(latitude: 40.85, longitude: -119.1)   // Black Rock
        lm.reportRegion(to: d)
        lm.reportRegion(to: d)
        XCTAssertEqual(sent, [Data([86, 1])], "once per region")

        lm.userLocation = CLLocationCoordinate2D(latitude: 31.76, longitude: -106.49)  // El Paso
        lm.reportRegion(to: d)
        XCTAssertEqual(sent.last, Data([86, 0]), "border cell: unknown")

        lm.userLocation = CLLocationCoordinate2D(latitude: 47.37, longitude: 8.54)     // Zurich
        lm.reportRegion(to: d)
        XCTAssertEqual(sent.count, 2, "border and none send the same 0")

        // A reconnect forgets what was sent: the board does not save cmd 86.
        lm.forgetRegionReport(for: d)
        lm.reportRegion(to: d)
        XCTAssertEqual(sent.count, 3)
    }

    func testPhoneRegionWaitsForTheLink() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        let lm = LocationManager()
        lm.userAccuracy = 20
        lm.userFixTime = Date()
        lm.userLocation = CLLocationCoordinate2D(latitude: 52.52, longitude: 13.4)     // Berlin
        lm.reportRegion(to: d)
        XCTAssertTrue(sent.isEmpty, "nothing sent without a link")
        d.isConnected = true
        lm.reportRegion(to: d)
        XCTAssertEqual(sent, [Data([86, code("EU")])])
    }

    // #2031: a cached fix from a trip abroad never sets the region.
    func testPhoneRegionIgnoresAnOldFix() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        let lm = LocationManager()
        lm.userAccuracy = 20
        lm.userFixTime = Date().addingTimeInterval(-3_600)
        lm.userLocation = CLLocationCoordinate2D(latitude: 52.52, longitude: 13.4)     // Berlin, an hour ago
        lm.reportRegion(to: d)
        XCTAssertTrue(sent.isEmpty)
        lm.userFixTime = Date()
        lm.reportRegion(to: d)
        XCTAssertEqual(sent, [Data([86, code("EU")])])
    }

    // #2026: a board that dropped gets the region again when it comes back.
    func testPhoneRegionGoesAgainAfterADisconnect() {
        let d = BLEDevice(peripheral: nil, name: "TR-B-Test")
        d.isConnected = true
        var sent: [Data] = []
        d.commandTap = { cmd, payload in sent.append(Data([cmd]) + payload) }
        let lm = LocationManager()
        lm.userAccuracy = 20
        lm.userFixTime = Date()
        lm.userLocation = CLLocationCoordinate2D(latitude: 40.85, longitude: -119.1)
        lm.reportRegion(to: d)
        d.isConnected = false
        lm.reportRegion(to: d)
        d.isConnected = true
        lm.reportRegion(to: d)
        XCTAssertEqual(sent, [Data([86, 1]), Data([86, 1])])
    }
}

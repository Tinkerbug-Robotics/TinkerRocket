import XCTest
@testable import TinkerRocketApp

// Tests for ScanChannelPick — which channels a Frequency Scan may offer for a
// Fixed Channel move, which one is recommended, and the words the screen and
// the confirm use.  The Android twin is ScanChannelPickTest in :core:session;
// the cases and expected strings are the same on purpose, so the two apps
// cannot drift.  The refusal rules (base station, connected, readback, rocket
// heard in 10 s) are AutoApplyRefusalTests.

final class ScanChannelPickTests: XCTestCase {

    /// A scan the way the base station reports one: start + step·i in Float.
    private func scan(start: Float = 902.0, stepKHz: Float = 500.0, rssi: [Int]) -> [FrequencyScanSample] {
        rssi.enumerated().map { i, r in
            FrequencyScanSample(freqMHz: start + (stepKHz * Float(i)) / 1000.0, rssiDbm: r)
        }
    }

    /// The default 902–928 MHz, 500 kHz scan: 53 samples, all at −100 dBm
    /// except the ones a test sets.
    private func fullBand(_ overrides: [Int: Int] = [:]) -> [FrequencyScanSample] {
        scan(rssi: (0..<53).map { overrides[$0] ?? -100 })
    }

    // ------------------------------------------------------------------
    // Band edges
    // ------------------------------------------------------------------

    func test_centre_range_keeps_the_whole_bandwidth_inside_902_928() {
        let r250 = ScanChannelPick.centerRange(bwKHz: 250)!
        XCTAssertEqual(r250.lowerBound, 902.125, accuracy: 1e-9)
        XCTAssertEqual(r250.upperBound, 927.875, accuracy: 1e-9)
        let r125 = ScanChannelPick.centerRange(bwKHz: 125)!
        XCTAssertEqual(r125.lowerBound, 902.0625, accuracy: 1e-9)
        XCTAssertEqual(r125.upperBound, 927.9375, accuracy: 1e-9)
        let r500 = ScanChannelPick.centerRange(bwKHz: 500)!
        XCTAssertEqual(r500.lowerBound, 902.25, accuracy: 1e-9)
        XCTAssertEqual(r500.upperBound, 927.75, accuracy: 1e-9)
    }

    func test_an_unknown_or_impossible_bandwidth_offers_nothing() {
        XCTAssertNil(ScanChannelPick.centerRange(bwKHz: 0))
        XCTAssertNil(ScanChannelPick.centerRange(bwKHz: -250))
        XCTAssertNil(ScanChannelPick.centerRange(bwKHz: .nan))
        XCTAssertNil(ScanChannelPick.centerRange(bwKHz: 30_000))   // wider than the band
    }

    func test_fits_band_at_bw250() {
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: 902.0, bwKHz: 250))   // half below 902
        XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: 902.125, bwKHz: 250))  // edge exactly
        XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: 915.0, bwKHz: 250))
        XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: 927.875, bwKHz: 250))
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: 927.9, bwKHz: 250))
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: 928.0, bwKHz: 250))
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: 930.0, bwKHz: 250))
        XCTAssertFalse(ScanChannelPick.fitsBand(freqMHz: .nan, bwKHz: 250))
    }

    func test_the_edge_holds_for_a_frequency_built_in_float() {
        // 902.0 + 125·1/1000 computed in Float, as the scan frame does.
        let edge = scan(start: 902.0, stepKHz: 125, rssi: [-100, -100])[1].freqMHz
        XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: edge, bwKHz: 250))
    }

    // ------------------------------------------------------------------
    // Choices and recommendation
    // ------------------------------------------------------------------

    func test_default_scan_offers_51_channels_at_bw250() {
        // 902.0 and 928.0 would spill outside the band; 902.5 … 927.5 fit.
        let offer = ScanChannelPick.choices(fullBand(), bwKHz: 250)
        XCTAssertEqual(offer.count, 51)
        XCTAssertEqual(offer.first!.freqMHz, 902.5, accuracy: 1e-4)
        XCTAssertEqual(offer.last!.freqMHz, 927.5, accuracy: 1e-4)
    }

    func test_bw500_drops_the_same_two_edges_at_a_500_khz_step() {
        let offer = ScanChannelPick.choices(fullBand(), bwKHz: 500)
        XCTAssertEqual(offer.count, 51)
    }

    func test_recommended_is_the_quietest_channel_on_offer_not_the_quietest_sample() {
        // 902.0 (index 0) is the quietest sample but cannot be offered at BW250.
        let samples = fullBand([0: -130, 26: -120])
        let rec = ScanChannelPick.recommended(samples, bwKHz: 250)
        XCTAssertEqual(rec!.freqMHz, 915.0, accuracy: 1e-4)
    }

    func test_a_tie_goes_to_the_lower_frequency() {
        let samples = fullBand([40: -125, 10: -125])
        XCTAssertEqual(ScanChannelPick.recommended(samples, bwKHz: 250)!.freqMHz, 907.0, accuracy: 1e-4)
    }

    func test_a_scan_with_nothing_in_band_recommends_nothing() {
        let outside = scan(start: 940.0, stepKHz: 500, rssi: [-120, -110])
        XCTAssertTrue(ScanChannelPick.choices(outside, bwKHz: 250).isEmpty)
        XCTAssertNil(ScanChannelPick.recommended(outside, bwKHz: 250))
        XCTAssertNil(ScanChannelPick.resolve(pickMHz: 940.0, samples: outside, bwKHz: 250))
    }

    // ------------------------------------------------------------------
    // The user's pick
    // ------------------------------------------------------------------

    func test_no_pick_means_the_recommendation_is_preselected() {
        let samples = fullBand([26: -120])
        XCTAssertEqual(ScanChannelPick.resolve(pickMHz: nil, samples: samples, bwKHz: 250)!.freqMHz,
                       915.0, accuracy: 1e-4)
    }

    func test_a_pick_on_offer_wins_over_the_recommendation() {
        let samples = fullBand([26: -120])
        let r = ScanChannelPick.resolve(pickMHz: 920.5, samples: samples, bwKHz: 250)
        XCTAssertEqual(r!.freqMHz, 920.5, accuracy: 1e-4)
    }

    func test_a_pick_that_is_not_on_offer_falls_back_to_the_recommendation() {
        let samples = fullBand([26: -120])
        // Out of band at BW250, and a frequency this scan never sampled.
        for stale: Float in [902.0, 916.3] {
            XCTAssertEqual(ScanChannelPick.resolve(pickMHz: stale, samples: samples, bwKHz: 250)!.freqMHz,
                           915.0, accuracy: 1e-4, "\(stale)")
        }
    }

    func test_tapping_the_chart_picks_the_nearest_channel_on_offer() {
        let offer = ScanChannelPick.choices(fullBand(), bwKHz: 250)
        XCTAssertEqual(ScanChannelPick.nearest(toMHz: 915.2, in: offer)!.freqMHz, 915.0, accuracy: 1e-4)
        XCTAssertEqual(ScanChannelPick.nearest(toMHz: 915.3, in: offer)!.freqMHz, 915.5, accuracy: 1e-4)
        // A tap on the grey 902.0 bar lands on the first channel that fits.
        XCTAssertEqual(ScanChannelPick.nearest(toMHz: 902.0, in: offer)!.freqMHz, 902.5, accuracy: 1e-4)
        XCTAssertNil(ScanChannelPick.nearest(toMHz: 915.0, in: []))
    }

    func test_same_channel_within_a_kilohertz() {
        XCTAssertTrue(ScanChannelPick.sameChannel(915.0, 915.0))
        XCTAssertTrue(ScanChannelPick.sameChannel(915.0, 915.0004))
        XCTAssertFalse(ScanChannelPick.sameChannel(915.0, 915.002))
        XCTAssertFalse(ScanChannelPick.sameChannel(915.0, nil))
    }

    // ------------------------------------------------------------------
    // Words (Android asserts the same strings)
    // ------------------------------------------------------------------

    func test_frequency_text_uses_a_third_decimal_only_when_needed() {
        XCTAssertEqual(ScanChannelPick.mhzText(915.0), "915.00")
        XCTAssertEqual(ScanChannelPick.mhzText(902.5), "902.50")
        XCTAssertEqual(ScanChannelPick.mhzText(902.125), "902.125")
        XCTAssertEqual(ScanChannelPick.mhzText(902.3), "902.30")   // not exact in Float
    }

    func test_row_text() {
        XCTAssertEqual(ScanChannelPick.rowText(freqMHz: 915.0, rssiDbm: -122, isRecommended: true, isCurrent: false),
                       "915.00 MHz \u{00B7} 82 dB \u{00B7} Recommended")
        XCTAssertEqual(ScanChannelPick.rowText(freqMHz: 920.5, rssiDbm: -100, isRecommended: false, isCurrent: true),
                       "920.50 MHz \u{00B7} 60 dB \u{00B7} Current")
        XCTAssertEqual(ScanChannelPick.rowText(freqMHz: 903.0, rssiDbm: -111, isRecommended: false, isCurrent: false),
                       "903.00 MHz \u{00B7} 71 dB")
    }

    func test_apply_and_confirm_text_carry_the_chosen_frequency() {
        XCTAssertEqual(ScanChannelPick.applyLabel(920.5), "Apply 920.50 MHz to Rocket + Base")
        XCTAssertEqual(ScanChannelPick.confirmTitle, "Switch frequency?")
        XCTAssertEqual(ScanChannelPick.confirmMessage(920.5),
                       "The rocket and base station switch to 920.50 MHz. Both roll back if the rocket doesn't join.")
        XCTAssertEqual(ScanChannelPick.applyingText(920.5), "Applying 920.50 MHz…")
        XCTAssertEqual(ScanChannelPick.bandNote(bwKHz: 250),
                       "Only channels whose full 250 kHz bandwidth stays inside 902\u{2013}928 MHz are listed.")
    }

    // ------------------------------------------------------------------
    // autoApplyFrequency: one cmd 10, current modulation, band enforced
    // ------------------------------------------------------------------

    /// A connected base station with a full readback and a rocket heard just
    /// now, with every command captured instead of sent.
    private func liveBaseStation(sent: @escaping (UInt8, Data) -> Void) -> BLEDevice {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        var cfg = RocketConfig()
        cfg.loraFreqMHz = 915.0
        cfg.loraBwKHz = 250.0
        cfg.loraSF = 8
        cfg.loraCR = 5
        cfg.loraTxPower = 12
        cfg.loraHopDisabled = true
        bs.rocketConfig = cfg
        bs.isConnected = true
        let rocket = RemoteRocket(baseStationDeviceID: UUID(), rocketID: 1, unitName: "Booster")
        rocket.lastSeen = Date()
        bs.remoteRockets = [rocket]
        bs.commandTap = sent
        return bs
    }

    func test_apply_sends_one_cmd10_with_the_pick_and_the_current_modulation() {
        var sent: [(UInt8, Data)] = []
        let bs = liveBaseStation { sent.append(($0, $1)) }
        XCTAssertTrue(bs.autoApplyFrequency(920.5))
        XCTAssertEqual(sent.count, 1)
        XCTAssertEqual(sent[0].0, 10)
        let p = [UInt8](sent[0].1)
        XCTAssertEqual(p.count, 11)
        let freq = p.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 0, as: Float.self) }
        let bw = p.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 4, as: Float.self) }
        XCTAssertEqual(freq, 920.5)
        XCTAssertEqual(bw, 250.0)
        XCTAssertEqual(p[8], 8)                       // SF kept
        XCTAssertEqual(p[9], 5)                       // CR kept
        XCTAssertEqual(Int8(bitPattern: p[10]), 12)   // power kept
    }

    func test_apply_refuses_a_channel_that_leaves_the_band() {
        // The screen never offers these, but the base station does not
        // range-check cmd 10, so the send path refuses them too.
        var sent: [(UInt8, Data)] = []
        let bs = liveBaseStation { sent.append(($0, $1)) }
        for f: Float in [902.0, 927.9, 928.0, 868.0, .nan] {
            XCTAssertFalse(bs.autoApplyFrequency(f), "\(f)")
        }
        XCTAssertTrue(sent.isEmpty)
        XCTAssertEqual(bs.rocketConfig?.loraFreqMHz, 915.0, "a refused apply must not echo")
        XCTAssertNil(bs.frequencyMove)
    }

    /// The base station may go back to the old channel, so the app says neither
    /// the new frequency nor "Done" before the base station reports it.
    func test_a_move_is_over_when_the_base_station_reports_the_new_channel() async throws {
        let bs = liveBaseStation { _, _ in }
        func report(_ mhz: String) {
            bs.parseTelemetryData("""
                {"type":"config","lf":\(mhz),"lsf":8,"lbw":250.0,"lcr":5,"lpw":12,"lhd":true}
                """.data(using: .utf8))
        }
        bs.frequencyMoveTimeoutS = 0.3
        XCTAssertTrue(bs.autoApplyFrequency(920.5))
        XCTAssertEqual(bs.rocketConfig?.loraFreqMHz, 915.0)
        XCTAssertEqual(bs.frequencyMove?.text(currentMHz: 915), "Applying 920.50 MHz…")
        report("915.000")
        XCTAssertEqual(bs.frequencyMove?.failed, false, "a report of the old channel is no answer yet")
        report("920.500")
        XCTAssertNil(bs.frequencyMove)
        XCTAssertEqual(bs.rocketConfig?.loraFreqMHz, 920.5)

        // The rocket does not follow: it says so, until the next try.
        XCTAssertTrue(bs.autoApplyFrequency(925))
        try await Task.sleep(nanoseconds: 100_000_000)
        XCTAssertEqual(bs.frequencyMove?.failed, false, "the first move's time is not this one's")
        for _ in 0..<100 where bs.frequencyMove?.failed != true { try await Task.sleep(nanoseconds: 50_000_000) }
        XCTAssertEqual(bs.frequencyMove?.text(currentMHz: bs.rocketConfig?.loraFreqMHz),
                       "Not switched: still on 920.50 MHz. Check that the rocket is on and in range, then try again.")
        XCTAssertTrue(bs.autoApplyFrequency(926))
        XCTAssertEqual(bs.frequencyMove, BLEDevice.FrequencyMove(targetMHz: 926))
        bs.onDisconnect()
        XCTAssertNil(bs.frequencyMove)
    }

    // ------------------------------------------------------------------
    // A typed frequency (Android asserts the same)
    // ------------------------------------------------------------------

    private func code(_ id: String) -> UInt8 { LoraRegionTable.profiles.first { $0.id == id }!.code }

    func test_a_typed_frequency_is_read_with_a_point_or_a_comma() {
        XCTAssertEqual(ScanChannelPick.parseMHz("918.2"), 918.2)
        XCTAssertEqual(ScanChannelPick.parseMHz(" 918,2 "), 918.2)
        XCTAssertEqual(ScanChannelPick.parseMHz("918.20049"), 918.2, "whole kHz")
        for text in ["", "abc", "9.1.8", "-915", "0", "nan", "inf", "99999"] {
            XCTAssertNil(ScanChannelPick.parseMHz(text), text)
        }
    }

    func test_what_may_be_typed_is_the_region_less_half_the_bandwidth() {
        XCTAssertEqual(ScanChannelPick.entryNote(bwKHz: 250, region: 0),
                       "Frequencies at 250 kHz: 902.125\u{2013}927.875 MHz.")
        XCTAssertEqual(ScanChannelPick.entryNote(bwKHz: 500, region: code("IC")),
                       "Frequencies for IREC at 500 kHz: 902.25\u{2013}911.75, 912.25\u{2013}912.75, 913.25\u{2013}924.75 MHz.")
        XCTAssertEqual(ScanChannelPick.entryNote(bwKHz: 125, region: code("IC")),
                       "No frequency for IREC fits at 125 kHz.")
        XCTAssertEqual(ScanChannelPick.entryNote(bwKHz: 125, region: code("JP")),
                       "Frequencies for Japan at 125 kHz: 922.363\u{2013}928.037 MHz, every 200 kHz from 922.5 MHz.")
        // Every end of every range is one that the send takes.
        for p in LoraRegionTable.profiles where p.gridStepMHz == 0 {
            for r in ScanChannelPick.centerRanges(bwKHz: Float(p.maxBwKHz), region: p.code) {
                for f in [r.lowerBound, r.upperBound] {
                    XCTAssertTrue(ScanChannelPick.fitsBand(freqMHz: Float(f), bwKHz: Float(p.maxBwKHz), region: p.code),
                                  "\(p.id) \(f)")
                }
            }
        }
    }

    func test_why_a_typed_frequency_cannot_be_used() {
        func problem(_ text: String, _ region: UInt8 = 0) -> String? {
            ScanChannelPick.entryProblem(text, bwKHz: region == 0 ? 250 : 500, region: region, currentMHz: 912.6)
        }
        XCTAssertEqual(problem(""), "Enter a frequency in MHz, such as 915.5.")
        XCTAssertEqual(problem("912.6"), ScanChannelPick.alreadyOnChannel)
        XCTAssertEqual(problem("868"), "868.00 MHz can\u{2019}t be used here.")
        XCTAssertEqual(problem("912", code("IC")), "912.00 MHz can\u{2019}t be used in IREC.")
        XCTAssertNil(problem("918.2", code("IC")))
        XCTAssertEqual(ScanChannelPick.switchLabel(918.2), "Switch to 918.20 MHz")
    }

    func test_apply_refuses_when_no_rocket_was_heard() {
        var sent: [(UInt8, Data)] = []
        let bs = liveBaseStation { sent.append(($0, $1)) }
        bs.remoteRockets[0].lastSeen = Date().addingTimeInterval(-11)
        XCTAssertEqual(bs.autoApplyRefusalReason(), .noRocketPresent)
        XCTAssertFalse(bs.autoApplyFrequency(920.5))
        XCTAssertTrue(sent.isEmpty)
    }
}

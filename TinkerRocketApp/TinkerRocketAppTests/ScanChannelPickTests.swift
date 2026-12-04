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

import XCTest
@testable import TinkerRocketApp

/// A relayed rocket on the ground in a region with an hourly airtime limit
/// spaces its frames out (one every ~32 s in India, ~41 s in China, ~81 s in
/// Israel at SF8).  The app must show it as paced between those frames, not
/// stale, and not lost; and never loosen anything in flight.  Android twin:
/// LoraPadPacingTest.kt.
final class LoraPadPacingTests: XCTestCase {

    private let israel: UInt8 = 12, china: UInt8 = 15, india: UInt8 = 14
    private let eu: UInt8 = 9, us: UInt8 = 1

    private func duty(_ code: UInt8) -> Int { LoraRegion.profile(code)!.dutyPermille }

    /// My Devices with nothing in it.
    private let noDevices = KnownDeviceStore(defaults: UserDefaults(suiteName: "LoraPadPacingTests")!)

    // MARK: - The firmware's numbers

    /// Printed from the firmware's own loraTimeOnAirMs / loraRegionPadGapMs
    /// (RocketComputerTypes.h, LoraRegion.h) for the 55-byte FAST and 25-byte
    /// SLOW frames, CR 4/5, 12-symbol preamble.
    func testTimeOnAir_matchesFirmware() {
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 8, bwKHz: 250, cr: 5), 102)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 25, sf: 8, bwKHz: 250, cr: 5), 61)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 7, bwKHz: 125, cr: 5), 112)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 25, sf: 7, bwKHz: 125, cr: 5), 66)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 8, bwKHz: 125, cr: 5), 203)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 10, bwKHz: 250, cr: 5), 386)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 25, sf: 10, bwKHz: 250, cr: 5), 243)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 11, bwKHz: 500, cr: 5), 304)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 9, bwKHz: 125, cr: 5), 366)
        XCTAssertEqual(LoraPadPacing.timeOnAirMs(payloadLen: 55, sf: 10, bwKHz: 125, cr: 5), 690)
    }

    func testPadGap_matchesFirmware() {
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(eu), sf: 8, bwKHz: 250, cr: 5), 1211)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(eu), sf: 10, bwKHz: 250, cr: 5), 9731)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(israel), sf: 8, bwKHz: 125, cr: 5), 81200)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(israel), sf: 7, bwKHz: 125, cr: 5), 44800)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(israel), sf: 10, bwKHz: 125, cr: 5), 276000)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(india), sf: 8, bwKHz: 125, cr: 5), 32480)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(china), sf: 8, bwKHz: 250, cr: 5), 40800)
        XCTAssertEqual(LoraPadPacing.padGapMs(dutyPermille: duty(us), sf: 8, bwKHz: 250, cr: 5), 0)
    }

    /// In flight nothing is spaced; landed, at most 10 s; a state the app
    /// cannot name loosens nothing.
    func testExpectedGap_byState() {
        func gap(_ state: String, _ code: UInt8 = 12) -> Int {
            LoraPadPacing.expectedGapMs(dutyPermille: duty(code), sf: 8, bwKHz: 125, cr: 5, state: state)
        }
        XCTAssertEqual(gap("READY"), 81200)
        XCTAssertEqual(gap("PRELAUNCH"), 81200)
        XCTAssertEqual(gap("INIT"), 81200)
        XCTAssertEqual(gap("INFLIGHT"), 0)
        XCTAssertEqual(gap("LANDED"), 10_000)
        XCTAssertEqual(gap("UNKNOWN"), 0)
        XCTAssertEqual(gap(""), 0)
        XCTAssertEqual(LoraPadPacing.expectedGapMs(dutyPermille: duty(eu), sf: 8, bwKHz: 250, cr: 5,
                                                   state: "LANDED"), 1211,
                       "landed keeps the pad's spacing when it is under the 10 s floor")
    }

    // MARK: - A relayed rocket

    private func telemetry(region: Int?, state: String) -> TelemetryData {
        var t = TelemetryData()
        t.lora_region = region
        t.state = state
        return t
    }

    func testRelayGap_usesTheRocketsRegionThenTheBaseStations() {
        // No base-station readback: the region's rendezvous preset (Israel 125 kHz) at SF8.
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: 12, state: "READY"),
                                                baseStation: nil, sendingFast: false), 81200)
        // The base station's own modulation wins over the preset.
        var cfg = RocketConfig()
        cfg.loraSF = 7; cfg.loraBwKHz = 125; cfg.loraCR = 5
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: 12, state: "READY"),
                                                baseStation: cfg, sendingFast: false), 44800)
        // No report from the rocket yet: the region the base station heard ("lrr"), then its own.
        cfg.loraRocketRegion = china
        cfg.loraSF = 8; cfg.loraBwKHz = 250
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: nil, state: "READY"),
                                                baseStation: cfg, sendingFast: false), 40800)
        cfg.loraRocketRegion = 0
        cfg.loraRegion = india
        cfg.loraBwKHz = 125
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: nil, state: "READY"),
                                                baseStation: cfg, sendingFast: false), 32480)
        // Nothing known: the usual rate.
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: nil, state: "READY"),
                                                baseStation: nil, sendingFast: false), 0)
        // No limit, flight, and a rocket seen sending at the full rate: the usual rate.
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: 1, state: "READY"),
                                                baseStation: nil, sendingFast: false), 0)
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: 12, state: "INFLIGHT"),
                                                baseStation: nil, sendingFast: false), 0)
        XCTAssertEqual(LoraPadPacing.relayGapMs(telemetry: telemetry(region: 12, state: "READY"),
                                                baseStation: nil, sendingFast: true), 0)
    }

    // MARK: - Full rate seen on the air

    func testRecentFrames_fourFramesInOneStateWithin2_5s_isFullRate() {
        let t0 = Date()
        var f = LoraPadPacing.RecentFrames()
        for i in 0..<4 { f.note(at: t0.addingTimeInterval(Double(i) * 0.5), state: "READY") }
        XCTAssertTrue(f.sendingFast)
    }

    /// One paced packet reaches the app up to three times inside 3 s (the
    /// packet, then the base station's 2 s re-push while it is still live).
    func testRecentFrames_pacedPacketAndRePushes_isNotFullRate() {
        let t0 = Date()
        var f = LoraPadPacing.RecentFrames()
        for dt in [0.0, 0.1, 2.1] { f.note(at: t0.addingTimeInterval(dt), state: "READY") }
        XCTAssertFalse(f.sendingFast, "three frames are one packet at most")
        f.note(at: t0.addingTimeInterval(81.2), state: "READY")
        XCTAssertFalse(f.sendingFast)
        f.note(at: t0.addingTimeInterval(81.3), state: "READY")
        f.note(at: t0.addingTimeInterval(83.3), state: "READY")
        XCTAssertFalse(f.sendingFast)
    }

    func testRecentFrames_aStateChangeIsNotFullRate() {
        let t0 = Date()
        var f = LoraPadPacing.RecentFrames()
        for i in 0..<3 { f.note(at: t0.addingTimeInterval(Double(i) * 0.5), state: "INFLIGHT") }
        f.note(at: t0.addingTimeInterval(1.5), state: "LANDED")
        XCTAssertFalse(f.sendingFast, "the first landed frame starts the landed spacing")
    }

    // MARK: - Thresholds

    func testThresholds() {
        XCTAssertEqual(LoraPadPacing.staleAfterMs(gapMs: 0), 3000)
        XCTAssertEqual(LoraPadPacing.staleAfterMs(gapMs: 1211), 3000, "10 % at SF8: the usual 3 s")
        XCTAssertEqual(LoraPadPacing.staleAfterMs(gapMs: 40800), 43800)
        XCTAssertEqual(LoraPadPacing.lostAfterMs(gapMs: 0), 60000)
        XCTAssertEqual(LoraPadPacing.lostAfterMs(gapMs: 10000), 60000)
        XCTAssertEqual(LoraPadPacing.lostAfterMs(gapMs: 81200), 243600)
    }

    /// The case alone: ages come back through Date arithmetic, so they are
    /// compared with a tolerance where they matter.
    private func kind(_ f: RocketFreshness) -> String {
        switch f {
        case .live:   return "live"
        case .paced:  return "paced"
        case .stale:  return "stale"
        case .lost:   return "lost"
        }
    }

    func testFreshness_pacedBetweenFrames_thenStale_thenLost() {
        let now = Date()
        func at(_ age: TimeInterval) -> RocketFreshness {
            RocketFreshness.from(lastSeen: now.addingTimeInterval(-age), now: now, padGapMs: 81200)
        }
        XCTAssertEqual(kind(at(1)), "paced")
        XCTAssertEqual(kind(at(60)), "paced")
        XCTAssertEqual(kind(at(84)), "paced")
        XCTAssertEqual(kind(at(85)), "stale", "3 s past the due frame")
        XCTAssertEqual(kind(at(243)), "stale")
        XCTAssertEqual(kind(at(244)), "lost", "three missed frames")
        guard case .paced(let age, let every) = at(60) else { return XCTFail("expected paced") }
        XCTAssertEqual(age, 60, accuracy: 0.001)
        XCTAssertEqual(every, 81.2, accuracy: 0.0001)
    }

    func testFreshness_usualRateIsUnchanged() {
        let now = Date()
        func at(_ age: TimeInterval, _ gap: Int) -> String {
            kind(RocketFreshness.from(lastSeen: now.addingTimeInterval(-age), now: now, padGapMs: gap))
        }
        XCTAssertEqual(at(2, 0), "live")
        XCTAssertEqual(at(4, 0), "stale")
        XCTAssertEqual(at(4, 1211), "stale", "10 % at SF8 keeps the usual 3 s")
        XCTAssertEqual(at(59, 0), "stale")
        XCTAssertEqual(at(61, 0), "lost")
    }

    func testPaced_isNotHeldAndNotDimmed() {
        let paced = RocketFreshness.paced(age: 30, every: 41)
        XCTAssertNil(paced.staleAgeSec())
        XCTAssertEqual(paced.cardOpacity, 1.0)
    }

    // MARK: - Words

    func testWords() {
        XCTAssertEqual(LoraPadPacing.gapText(ms: 40800), "~41 s")
        XCTAssertEqual(LoraPadPacing.gapText(ms: 276000), "~5 min")
        XCTAssertEqual(LoraPadPacing.bannerTitle(gapMs: 40800), "Packets every ~41 s")
        XCTAssertEqual(LoraPadPacing.bannerDetail(ageMs: 12000, gapMs: 40800, regionName: "China"),
                       "Last 12 s ago, next in about 29 s. "
                        + "The China airtime limit spaces packets while the rocket is on the ground.")
        XCTAssertEqual(LoraPadPacing.bannerDetail(ageMs: 42000, gapMs: 40800, regionName: nil),
                       "Last 42 s ago, next one due now. "
                        + "The region's airtime limit spaces packets while the rocket is on the ground.")
    }

    // MARK: - Through a base station

    private func relayed(rid: Int, state: String = "READY", region: Int? = 12) -> Data {
        var json = #"{"rid":\#(rid),"run":"R\#(rid)","st":"\#(state)""#
        if let region { json += #","lrg":\#(region)"# }
        return (json + "}").data(using: .utf8)!
    }

    func testRoster_relayedRocketOnAPacedPad_isPacedNotStale() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.isConnected = true
        bs.parseTelemetryData(relayed(rid: 1))
        let remote = bs.remoteRockets.first { $0.rocketID == 1 }!
        remote.lastSeen = Date().addingTimeInterval(-30)
        let subject = RocketRoster.build(devices: [bs], knownDevices: noDevices).first { $0.key?.rocketID == 1 }!
        guard case .paced(let age, let every) = subject.freshness() else {
            return XCTFail("expected paced, got \(subject.freshness())")
        }
        XCTAssertEqual(age, 30, accuracy: 1)
        XCTAssertEqual(every, 81.2, accuracy: 0.01)
    }

    func testRoster_sameRocketInFlight_keepsTheUsualRule() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.isConnected = true
        bs.parseTelemetryData(relayed(rid: 1, state: "INFLIGHT"))
        let remote = bs.remoteRockets.first { $0.rocketID == 1 }!
        remote.lastSeen = Date().addingTimeInterval(-5)
        let subject = RocketRoster.build(devices: [bs], knownDevices: noDevices).first { $0.key?.rocketID == 1 }!
        guard case .stale = subject.freshness() else {
            return XCTFail("a flight dropout must show after 3 s, got \(subject.freshness())")
        }
    }

    /// The dashboard's banner reads `focusedPadPacing`; the pyro gates read
    /// `effectiveDataStatus`, which keeps the 3 s rule.
    func testFocusedRocket_pacedForTheBanner_strictForPyro() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.parseTelemetryData(relayed(rid: 1))
        bs.refreshFocusedRelayFreshness(now: Date().addingTimeInterval(30))
        let pacing = bs.focusedPadPacing
        XCTAssertNotNil(pacing)
        XCTAssertEqual(pacing?.gapMs, 81200)
        XCTAssertEqual(pacing?.regionName, "Israel")
        XCTAssertEqual(bs.effectiveDataStatus, .stale, "the pyro gates keep the 3 s rule")

        bs.refreshFocusedRelayFreshness(now: Date().addingTimeInterval(90))
        XCTAssertNil(bs.focusedPadPacing, "the next frame is late: stale again")
        // The map's colors still know the spacing (#2157, T05-S1): aging, not
        // the red of a rocket nobody hears.
        XCTAssertEqual(bs.focusedPadGapMs, 81200)
        XCTAssertEqual(AgeGrade.of(ageS: 90, padGapMs: bs.focusedPadGapMs), .aging)
    }

    func testFocusedRocket_noLimit_noPacing() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.parseTelemetryData(relayed(rid: 1, region: 1))
        bs.refreshFocusedRelayFreshness(now: Date().addingTimeInterval(10))
        XCTAssertNil(bs.focusedPadPacing)
        XCTAssertEqual(bs.focusedPadGapMs, 0)
        XCTAssertEqual(bs.effectiveDataStatus, .stale)
    }

    /// Two paced rockets: the pinned one keeps the focus between its frames.
    func testFocusPin_holdsAcrossAPacedGap() {
        // The heal moves the focus through the fleet (setFocus).
        let suite = "LoraPadPacingTests-\(UUID().uuidString)"
        let defaults = UserDefaults(suiteName: suite)!
        defer { defaults.removePersistentDomain(forName: suite) }
        let fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.fleet = fleet
        bs.parseTelemetryData(relayed(rid: 1))
        bs.parseTelemetryData(relayed(rid: 2))
        XCTAssertEqual(bs.focusRocketID, 1)
        let pinned = bs.remoteRockets.first { $0.rocketID == 1 }!
        pinned.lastSeen = Date().addingTimeInterval(-40)        // past the usual 15 s, inside 81 s
        bs.focusPinGraceUntil = Date().addingTimeInterval(-1)
        bs.parseTelemetryData(relayed(rid: 2))
        XCTAssertEqual(bs.focusRocketID, 1, "a paced rocket between frames is not gone")

        pinned.lastSeen = Date().addingTimeInterval(-90)        // its frame is late
        bs.parseTelemetryData(relayed(rid: 2))
        XCTAssertEqual(bs.focusRocketID, 2)
    }
}

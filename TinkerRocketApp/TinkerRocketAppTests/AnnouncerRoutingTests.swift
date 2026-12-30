import XCTest
@testable import TinkerRocketApp

/// Regression tests for the callouts going silent mid-flight when the operator
/// switched to another app (2026-08-29 range session), and for the callouts
/// following the direct rocket link instead of the base station.
///
/// The announcer used to be routed onto a link from `DashboardView`'s
/// `.onChange(of:)` handlers.  SwiftUI does not run those while the app is
/// backgrounded, and every reconnect builds a NEW `BLEDevice` whose
/// `flightAnnouncer` starts nil — so a link drop while the operator was filming
/// the launch left the announcer wired to a dead object, and it never
/// recovered: once the reconnect ladder had refilled `devices` the value read
/// the same as before, so the `onChange` never fired on resume either.
///
/// Routing lives on `BLEFleet` now, and it routes to the foreground base
/// station.  A direct rocket link used to be preferred, which tied voice to a
/// link that always leaves range at launch: it holds the announcer only while
/// no base station is connected, and only a simulated flight is called out over
/// it (2026-12-30).  Every test here drives the routing the way the radio does —
/// device state changes, no view anywhere.
final class AnnouncerRoutingTests: XCTestCase {

    /// Stands in for `FlightAnnouncer` without touching AVFoundation.
    final class SpyAnnouncer: TelemetryAnnouncer {
        var received: [TelemetryData] = []
        /// The baseline of each hand-over.
        var handOvers: [TelemetryData?] = []
        var resets = 0
        var streamRocketID: UInt8?
        func processTelemetry(_ telemetry: TelemetryData) { received.append(telemetry) }
        func reset() { resets += 1 }
        func followStream(baseline: TelemetryData?) { handOvers.append(baseline) }
    }

    // MARK: - Helpers

    /// "TR-R-" / "TR-B-" prefixes drive `BLEDeviceType.from(name:)`.
    private func makeRocket() -> BLEDevice { BLEDevice(peripheral: nil, name: "TR-R-Test") }
    private func makeBaseStation() -> BLEDevice { BLEDevice(peripheral: nil, name: "TR-B-Test") }

    /// What `BLEFleet.adopt` does, minus CoreBluetooth.  Order matters: the
    /// device must be in the roster before `isConnected` flips, because that
    /// setter is what re-routes.
    private func join(_ device: BLEDevice, to fleet: BLEFleet, connected: Bool = true) {
        device.fleet = fleet
        fleet.devices.append(device)
        device.isConnected = connected
    }

    private func relayedJSON(rocketID: Int, state: String = "INFLIGHT", flags: Int = 0) -> Data {
        """
        {"rid":\(rocketID),"run":"Atlas","st":"\(state)","fs":\(flags),"palt":120.5,"mspd":85.0}
        """.data(using: .utf8)!
    }

    private func directJSON(state: String = "INFLIGHT", flags: Int = 0) -> Data {
        """
        {"st":"\(state)","fs":\(flags),"palt":120.5,"mspd":85.0}
        """.data(using: .utf8)!
    }

    private let sim = 0x100, simLaunched = 0x101

    // MARK: - Tests

    /// THE regression.  With the rocket paired directly on the pad as well as
    /// the base station, voice must stay on the base station.
    func testDirectRocketConnected_VoiceStaysOnTheBaseStation() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        let rocket = makeRocket()
        join(bs, to: fleet)
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy

        XCTAssertTrue(bs.flightAnnouncer === spy,
                      "The base station speaks even while a direct rocket link is up")
        XCTAssertNil(rocket.flightAnnouncer)
    }

    /// Connect order must not matter: a rocket paired first and a base station
    /// joining later still ends with the base station holding voice.
    func testBaseStationJoiningAfterTheRocket_TakesVoice() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let rocket = makeRocket()
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy
        XCTAssertTrue(rocket.flightAnnouncer === spy, "for its simulated flights")

        let bs = makeBaseStation()
        join(bs, to: fleet)

        XCTAssertTrue(bs.flightAnnouncer === spy)
        XCTAssertNil(rocket.flightAnnouncer)
    }

    /// No base station, no callouts: a real flight of a rocket on its own is not
    /// called out, and leaves the announcer as it was.
    func testRocketOnly_ARealFlightIsNotCalledOut() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let rocket = makeRocket()
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy

        XCTAssertNil(fleet.voiceDevice)

        for state in ["READY", "PRELAUNCH", "INFLIGHT", "LANDED"] {
            rocket.parseTelemetryData(directJSON(state: state))
        }
        XCTAssertTrue(spy.received.isEmpty)
        XCTAssertTrue(spy.handOvers.isEmpty)
        XCTAssertNil(fleet.voiceRocketKey)

        rocket.onDisconnect()
        XCTAssertNil(rocket.voiceStreamRocketID)
    }

    /// THE regression of 2026-12-30: a simulated flight with the rocket alone
    /// on Bluetooth was silent, with the voice on.
    func testRocketOnly_ASimulatedFlightIsCalledOut() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let rocket = makeRocket()
        rocket.rocketID = 7
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy

        rocket.parseTelemetryData(directJSON(state: "READY"))
        XCTAssertNil(fleet.voiceRocketKey)
        rocket.parseTelemetryData(directJSON(state: "READY", flags: sim))
        XCTAssertEqual(fleet.voiceRocketKey?.rocketID, 7, "its row has the speaker")
        rocket.parseTelemetryData(directJSON(flags: simLaunched))
        rocket.parseTelemetryData(directJSON(state: "LANDED", flags: simLaunched))
        // Stop: this frame ends it, and the ones after are not the announcer's.
        rocket.parseTelemetryData(directJSON(state: "READY"))
        rocket.parseTelemetryData(directJSON(state: "READY"))

        XCTAssertEqual(spy.received.map(\.state), ["READY", "INFLIGHT", "LANDED", "READY"])
        XCTAssertEqual(spy.received.map(\.sim_active), [true, true, true, false])
        XCTAssertEqual(spy.handOvers.map { $0?.state }, ["READY"], "once, with the frame before the simulation")
        XCTAssertEqual(spy.streamRocketID, 7)
        XCTAssertNil(fleet.voiceRocketKey)
    }

    /// The words, through the real announcer: two in a row, the way a board
    /// indoors reports them.
    func testRocketOnly_WhatTwoSimulatedFlightsSay() {
        let fleet = BLEFleet()
        let rocket = makeRocket()
        rocket.rocketID = 7
        join(rocket, to: fleet)
        let speech = FlightAnnouncerPolicyTests.SpySpeech()
        let announcer = FlightAnnouncer(speech: speech, unitSystem: { .metric }, persistEnabled: false)
        fleet.flightAnnouncer = announcer
        announcer.isEnabled = true

        rocket.parseTelemetryData(directJSON(state: "READY"))
        for _ in 1...2 {
            rocket.parseTelemetryData(directJSON(state: "READY", flags: sim))
            rocket.parseTelemetryData(directJSON(flags: simLaunched))
            rocket.parseTelemetryData(directJSON(state: "LANDED", flags: simLaunched | 0x08))
            rocket.parseTelemetryData(directJSON(state: "READY"))
        }
        XCTAssertEqual(speech.texts.first, "Voice ready. Flight callouts need a base station.")
        XCTAssertEqual(speech.texts.filter { $0 == "Liftoff" }.count, 2)
        XCTAssertEqual(speech.texts.filter { $0.hasPrefix("Landed") }.count, 2)
    }

    func testVoiceReady_WithABaseStation() {
        let fleet = BLEFleet()
        join(makeBaseStation(), to: fleet)
        let speech = FlightAnnouncerPolicyTests.SpySpeech()
        let announcer = FlightAnnouncer(speech: speech, unitSystem: { .metric }, persistEnabled: false)
        fleet.flightAnnouncer = announcer
        announcer.isEnabled = true
        XCTAssertEqual(speech.texts, ["Voice ready"])
    }

    /// A base station that connects in the middle of one goes on with it.
    func testBaseStationJoiningASimulatedFlight_GoesOnWithIt() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let rocket = makeRocket()
        rocket.rocketID = 7
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy
        rocket.parseTelemetryData(directJSON(state: "READY", flags: sim))
        rocket.parseTelemetryData(directJSON(flags: simLaunched))
        let before = spy.handOvers.count

        let bs = makeBaseStation()
        join(bs, to: fleet)
        bs.parseTelemetryData(relayedJSON(rocketID: 7, flags: simLaunched))
        rocket.parseTelemetryData(directJSON(flags: simLaunched))

        XCTAssertEqual(spy.received.count, 3, "only the base station's from there on")
        XCTAssertEqual(spy.handOvers.count, before, "the same rocket: no hand-over")

        // Its own link going is no longer the voice's.
        fleet.linkDidDrop(UUID(), name: "nobody") {}
        XCTAssertTrue(bs.flightAnnouncer === spy)
    }

    /// The base station dropped in a real flight, and the rocket is on
    /// Bluetooth too: its frames leave the flight where it was.
    func testBaseStationDropping_TheRocketsOwnLinkTouchesNothing() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        let rocket = makeRocket()
        rocket.rocketID = 7
        join(bs, to: fleet)
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy
        bs.parseTelemetryData(relayedJSON(rocketID: 7))
        let (received, handOvers) = (spy.received.count, spy.handOvers.count)

        bs.isConnected = false
        XCTAssertTrue(rocket.flightAnnouncer === spy)
        rocket.parseTelemetryData(directJSON())
        rocket.parseTelemetryData(directJSON())

        XCTAssertEqual(spy.received.count, received)
        XCTAssertEqual(spy.handOvers.count, handOvers)
        XCTAssertEqual(spy.streamRocketID, 7)
    }

    /// The direct link always drops at launch (the rocket flies out of BLE
    /// range), and it flaps back in whenever the rocket is briefly close.
    /// Neither edge may move voice off the base station.
    func testDirectRocketDroppingAndReconnecting_NeverMovesVoice() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        let rocket = makeRocket()
        join(bs, to: fleet)
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy

        rocket.isConnected = false
        XCTAssertTrue(bs.flightAnnouncer === spy)

        fleet.devices.removeAll { $0 === rocket }
        let reconnected = makeRocket()
        join(reconnected, to: fleet)

        XCTAssertTrue(bs.flightAnnouncer === spy,
                      "A rocket reconnecting mid-flight must not take voice")
        XCTAssertNil(reconnected.flightAnnouncer)
    }

    /// The symptom end to end: with a direct link up, only the relayed frames
    /// reach the announcer, never the direct link's own.
    func testOnlyRelayedTelemetryReachesTheAnnouncer() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        let rocket = makeRocket()
        join(bs, to: fleet)
        join(rocket, to: fleet)
        fleet.flightAnnouncer = spy

        rocket.parseTelemetryData(directJSON())
        bs.parseTelemetryData(relayedJSON(rocketID: 7))

        XCTAssertEqual(spy.received.count, 1)
        XCTAssertEqual(spy.received.first?.source_rocket_id, 7)
    }

    /// `BLEFleet.didConnect` builds a fresh `BLEDevice` on every reconnect
    /// (#375), so the announcer reference on the old object is worthless.
    func testBaseStationReconnect_RoutesToTheNewDeviceObject() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        join(bs, to: fleet)
        fleet.flightAnnouncer = spy
        XCTAssertTrue(bs.flightAnnouncer === spy)

        // Drop, then the ladder reconnects — a different object entirely.
        bs.isConnected = false
        XCTAssertNil(bs.flightAnnouncer)
        fleet.devices.removeAll { $0 === bs }
        let reconnected = makeBaseStation()
        join(reconnected, to: fleet)

        XCTAssertTrue(reconnected.flightAnnouncer === spy,
                      "The replacement object must be routed, not the dead one")
    }

    /// A device joins as `.unknown` and only resolves its role when the
    /// config_identity readback lands ~1 s later (#375).  A renamed rocket
    /// resolving its role must leave voice where it is.
    func testRocketTypeResolvingAfterJoin_LeavesVoiceOnTheBaseStation() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        join(bs, to: fleet)
        fleet.flightAnnouncer = spy

        // Renamed rocket: no TR- prefix, so the name parse yields .unknown.
        let renamed = BLEDevice(peripheral: nil, name: "Atlas")
        XCTAssertEqual(renamed.deviceType, .unknown)
        join(renamed, to: fleet)
        renamed.deviceType = .rocket    // config_identity "dt":"R"

        XCTAssertTrue(bs.flightAnnouncer === spy)
        XCTAssertNil(renamed.flightAnnouncer)
    }

    /// A renamed base station joins as `.unknown` too; voice arrives once its
    /// role resolves, with no view update.
    func testBaseStationTypeResolvingAfterJoin_TakesVoice() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let renamed = BLEDevice(peripheral: nil, name: "Hilltop")
        XCTAssertEqual(renamed.deviceType, .unknown)
        join(renamed, to: fleet)
        fleet.flightAnnouncer = spy
        XCTAssertNil(renamed.flightAnnouncer, "An unresolved link does not speak")

        renamed.deviceType = .baseStation    // config_identity "dt":"B"

        XCTAssertTrue(renamed.flightAnnouncer === spy)
    }

    /// Only one link may hold the announcer — two would interleave callouts
    /// from two rockets.
    func testExactlyOneLinkHoldsTheAnnouncer() {
        let fleet = BLEFleet()
        let spy = SpyAnnouncer()
        let bs = makeBaseStation()
        let first = makeRocket()
        let second = makeRocket()
        join(first, to: fleet)
        join(bs, to: fleet)
        join(second, to: fleet)
        fleet.flightAnnouncer = spy

        let holders = fleet.devices.filter { $0.flightAnnouncer != nil }
        XCTAssertEqual(holders.count, 1)
        XCTAssertTrue(holders.first === bs, "The base station is the only link that speaks")
    }
}

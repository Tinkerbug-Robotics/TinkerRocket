//
//  VoiceDefaultTests.swift
//  TinkerRocketAppTests
//
//  Voice callouts are on until the user turns them off. A phone that never
//  set the switch reads on; a stored off or on keeps its value. Same cases
//  as Android VoicePrefsTest.
//

import XCTest
@testable import TinkerRocketApp

final class VoiceDefaultTests: XCTestCase {

    private let suite = "VoiceDefaultTests"
    private var defaults: UserDefaults!

    override func setUp() {
        super.setUp()
        defaults = UserDefaults(suiteName: suite)
        defaults.removePersistentDomain(forName: suite)
    }

    override func tearDown() {
        defaults.removePersistentDomain(forName: suite)
        defaults = nil
        super.tearDown()
    }

    func testNeverSet_readsOn() {
        XCTAssertTrue(FlightAnnouncer.storedEnabled(in: defaults))
    }

    func testStoredOff_staysOff() {
        defaults.set(false, forKey: FlightAnnouncer.enabledKey)
        XCTAssertFalse(FlightAnnouncer.storedEnabled(in: defaults))
    }

    func testStoredOn_staysOn() {
        defaults.set(true, forKey: FlightAnnouncer.enabledKey)
        XCTAssertTrue(FlightAnnouncer.storedEnabled(in: defaults))
    }

    func testKeyMatchesAndroid() {
        XCTAssertEqual(FlightAnnouncer.enabledKey, "voiceAnnouncementsEnabled")
    }
}

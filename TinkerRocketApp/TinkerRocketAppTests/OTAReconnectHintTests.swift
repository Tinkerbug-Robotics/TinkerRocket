import XCTest
@testable import TinkerRocketApp

/// The line under a failed update once the phone has lost the device.
/// Android twin: OtaReconnectHintTest.kt.
final class OTAReconnectHintTests: XCTestCase {

    func testNothingIsAddedWhileThePhoneIsStillConnected() {
        XCTAssertNil(OTAReconnectHint.forFailedUpdate(isConnected: true))
    }

    func testADroppedLinkSaysToReconnectFirst() {
        let s = OTAReconnectHint.forFailedUpdate(isConnected: false)
        XCTAssertNotNil(s)
        XCTAssertTrue(s!.contains("no longer connected"), s!)
        XCTAssertTrue(s!.contains("does not reconnect by itself"), s!)
        XCTAssertTrue(s!.contains("Connect to it again"), s!)
    }

    func testWordingMatchesAndroid() {
        // Pinned verbatim, as OtaReconnectHintTest.bothPlatformsSayTheSameThing.
        XCTAssertEqual(
            OTAReconnectHint.forFailedUpdate(isConnected: false),
            "Your phone is no longer connected to this device, and the app does not "
                + "reconnect by itself. Connect to it again before you retry the update.")
    }
}

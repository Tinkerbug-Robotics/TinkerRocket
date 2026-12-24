import XCTest
@testable import TinkerRocketApp

/// What the test-fire screen says when the rocket refuses a fire. It said "power
/// is off" for every reason, so a pack too high for the board sent the operator
/// to the wrong place.
///
/// Android twin: PyroTestFireTest, everyRefusalReasonHasItsOwnText; the same
/// strings.
final class PyroTestRefusalTests: XCTestCase {

    func testEveryRefusalReasonHasItsOwnText() {
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 1), "Rocket refused the fire — power is off")
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 2), "Rocket refused the fire — it is in flight")
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 3), "Rocket refused the fire — battery voltage too high")
        // The base station refuses a relayed one with this too, so not "Rocket".
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 4), "Fire refused — the command waited too long")
        // A code this build does not know: its number, never another reason's text.
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 0), "Rocket refused the fire — reason 0")
        XCTAssertEqual(PyroTestRefusal.fireRefusalText(reason: 9), "Rocket refused the fire — reason 9")
    }

    private func refuse(_ d: BLEDevice, cmd: UInt8, channel: UInt8) {
        d.handleFileOpsFrame(Data([0xCE, cmd, channel, 4]))
    }

    /// Both can come in one update of the screen, and then SwiftUI saw only the
    /// last one: "Fire refused" never came up.
    func testARefusedContinuityTestDoesNotHideARefusedFire() {
        let d = BLEDevice(peripheral: nil, name: "TR-B-Test")
        refuse(d, cmd: 36, channel: 2)
        refuse(d, cmd: 35, channel: 2)
        XCTAssertEqual(d.pyroTestRefusal?.cmd, 36)
        XCTAssertEqual(d.pyroTestRefusal?.channel, 2)
        XCTAssertEqual(d.pyroTestRefusal?.reason, 4)
        XCTAssertEqual(d.contTestRefusal?.cmd, 35)
        XCTAssertEqual(d.contTestRefusal?.channel, 2)
    }

    func testARefusedContinuityTestEndsItsOwnTestingWindow() {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        d.commandTap = { _, _ in }
        d.parseTelemetryData(#"{"st":"READY"}"#.data(using: .utf8)!)
        d.sendPyroContTest(channel: 1)
        d.sendPyroContTest(channel: 3)
        refuse(d, cmd: 35, channel: 3)
        XCTAssertFalse(d.contTestPending(channel: 3), "no reading is coming")
        XCTAssertTrue(d.contTestPending(channel: 1))
        XCTAssertNil(d.pyroTestRefusal, "the test-fire screen would show it as a refused fire")
    }

    /// The re-test after a fire was refused: the rocket goes on reporting the
    /// reading from before the fire. It said "continuity still present" after a
    /// good fire, and would say "charge fired" for a channel that read open.
    ///
    /// Android twin: PyroTestFireTest, relay_aRefusedReTest_leavesNoReadingToGoBy.
    func testTheVerdictDoesNotUseAReadingFromBeforeTheFire() {
        for reported in [BLEDevice.PyroContinuity.present, .open, .untested, .noData] {
            XCTAssertEqual(PyroTestView.readingAfterFire(reported, retestRefused: true), .noData)
            XCTAssertEqual(PyroTestView.readingAfterFire(reported, retestRefused: false), reported)
        }
    }
}

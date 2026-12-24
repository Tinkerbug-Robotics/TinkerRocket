import Combine
import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// The rocket did not start a simulation, a ground test or a servo test: the
/// command waited too long (0xD6). Before it said so, the app went on showing
/// SIM MODE or GROUND TEST for a test that never ran.
///
/// Android twin: StartRefusalTest; the same strings.
@MainActor
final class StartRefusalTests: XCTestCase {

    private func rocket() -> BLEDevice {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.commandTap = { _, _ in }
        return d
    }

    private func refuse(_ d: BLEDevice, _ test: StartRefusal.Test) {
        d.handleFileOpsFrame(Data([0xD6, test.rawValue, 4]))
    }

    func testTheTextSaysWhichTestDidNotStart() {
        let d = rocket()
        d.handleFileOpsFrame(Data([0xD6, 6, 4]))
        XCTAssertEqual(d.startRefusal?.text, "Simulation not started — the command waited too long")
        d.handleFileOpsFrame(Data([0xD6, 15, 4]))
        XCTAssertEqual(d.startRefusal?.text, "Ground test not started — the command waited too long")
        d.handleFileOpsFrame(Data([0xD6, 24, 4]))
        XCTAssertEqual(d.startRefusal?.text, "Servo test not started — the command waited too long")
        // A code this build does not know: its number, never another reason's text.
        d.handleFileOpsFrame(Data([0xD6, 24, 2]))
        XCTAssertEqual(d.startRefusal?.text, "Servo test not started — reason 2")
    }

    func testTheBannerOfTheRefusedTestGoes_andOnlyThatOne() {
        let d = rocket()
        d.markSimLaunched()
        d.groundTestActive = true
        refuse(d, .servoTest)
        XCTAssertTrue(d.simLaunched)
        XCTAssertTrue(d.groundTestActive)
        refuse(d, .simulation)
        XCTAssertFalse(d.simLaunched)
        XCTAssertTrue(d.groundTestActive)
        d.markSimLaunched()
        refuse(d, .groundTest)
        XCTAssertTrue(d.simLaunched)
        XCTAssertFalse(d.groundTestActive)
    }

    func testTheTextGoesWithTheNextTest() {
        let d = rocket()
        d.receive(BoardPower.on.rawValue)
        refuse(d, .groundTest)
        d.markSimLaunched()
        XCTAssertNil(d.startRefusal)
        refuse(d, .simulation)
        d.sendServoTestAngles([10, 0, 0, 0])
        XCTAssertNil(d.startRefusal)
    }

    /// Angles that wait (the board sends no telemetry) ask for nothing yet, so
    /// what did not start still stands.
    func testAnglesThatWaitLeaveTheText() {
        let d = rocket()
        refuse(d, .simulation)
        d.sendServoTestAngles([10, 0, 0, 0])
        XCTAssertEqual(d.servoTestHold, BLEDevice.silentText)
        XCTAssertEqual(d.startRefusal?.test, .simulation)
    }

    func testLeavingTheServoTestTakesItsOwnTextAlong() {
        let d = rocket()
        refuse(d, .servoTest)
        d.sendServoTestStop()
        XCTAssertNil(d.startRefusal)
        refuse(d, .simulation)
        d.sendServoTestStop()
        XCTAssertEqual(d.startRefusal?.test, .simulation)
    }

    func testTheTextGoesWithTheConnection() {
        let d = rocket()
        refuse(d, .groundTest)
        d.onDisconnect()
        XCTAssertNil(d.startRefusal)
    }

    /// A test only a later firmware knows, and a frame that was cut short.
    func testAnUnknownTestChangesNothing() {
        let d = rocket()
        d.markSimLaunched()
        d.handleFileOpsFrame(Data([0xD6, 29, 4]))
        d.handleFileOpsFrame(Data([0xD6, 6]))
        XCTAssertNil(d.startRefusal)
        XCTAssertTrue(d.simLaunched)
    }

    /// It sends up to 60 commands a second, and every screen of the rocket
    /// redraws when the device publishes.
    func testAServoSliderPublishesNothing() {
        let d = rocket()
        d.receive(BoardPower.on.rawValue)
        XCTAssertNil(d.servoTestHold)
        var published = 0
        let watch = d.objectWillChange.sink { published += 1 }
        for i in 0..<20 { d.sendServoTestAngles([Double(i), 0, 0, 0]) }
        XCTAssertEqual(published, 0)
        watch.cancel()
    }

    /// The whole text, on the narrowest phone (375 pt, less the dashboard's
    /// padding): two lines at the default text size.
    func testTheBannerShowsTheWholeText() throws {
        for test in [StartRefusal.Test.simulation, .groundTest, .servoTest] {
            let text = StartRefusal(test: test, reason: 4).text
            let renderer = ImageRenderer(content: StartRefusedBannerView(text: text) {}.frame(width: 343))
            renderer.scale = 3
            let image = try XCTUnwrap(renderer.uiImage)
            XCTAssertGreaterThan(image.size.height, 50)
            XCTAssertLessThan(image.size.height, 62, "wrapped to a third line")
            let attachment = XCTAttachment(image: image)
            attachment.name = "start_refused_\(test)"
            attachment.lifetime = .keepAlways
            add(attachment)
        }
    }
}

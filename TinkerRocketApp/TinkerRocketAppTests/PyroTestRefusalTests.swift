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
}

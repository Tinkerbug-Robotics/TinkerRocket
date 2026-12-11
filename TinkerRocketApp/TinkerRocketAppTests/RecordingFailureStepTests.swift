import XCTest
@testable import TinkerRocketApp

/// A recording that failed after the fire used to end the pyro test on the
/// spot. That skipped the end of the 5 s post-fire window, which is where the
/// base-station continuity re-test is sent and the rocket logging T-5 started
/// is stopped. The re-test is the stand-back check: without it the done
/// screen could not say whether the charge fired.
final class RecordingFailureStepTests: XCTestCase {

    /// THE regression: a failure inside the post-fire window lets it run out.
    func testFailureAfterTheFireFinishesTheWindow() {
        for secondsLeft in 1...5 {
            XCTAssertEqual(
                RecordingFailureStep.forFailure(in: .recording,
                                                postFireSecondsLeft: secondsLeft),
                .finishPostFireWindow,
                "a failure with \(secondsLeft) s left ended the test early")
        }
    }

    /// Before T-0 the test still ends with no fire.
    func testFailureBeforeTheFireEndsTheTest() {
        for secondsLeft in 0...5 {
            XCTAssertEqual(
                RecordingFailureStep.forFailure(in: .countdown,
                                                postFireSecondsLeft: secondsLeft),
                .endBeforeFire)
        }
    }

    /// Once the window has ended, the screen was waiting on this recording.
    func testFailureAfterTheWindowShowsDone() {
        XCTAssertEqual(
            RecordingFailureStep.forFailure(in: .recording, postFireSecondsLeft: 0),
            .showDone)
    }

    /// A recording stopped by SAFE (idle) or after done still goes to done,
    /// as it did before.
    func testFailureOutsideATestShowsDone() {
        XCTAssertEqual(
            RecordingFailureStep.forFailure(in: .idle, postFireSecondsLeft: 0),
            .showDone)
        XCTAssertEqual(
            RecordingFailureStep.forFailure(in: .done, postFireSecondsLeft: 0),
            .showDone)
    }
}

import XCTest
import AVFoundation
@testable import TinkerRocketApp

/// The pyro ground test crashed at T-5 in the iOS Simulator: the slow-motion
/// recorder started with no camera. configure() returns early when there is
/// no camera input (the simulator, or camera access denied), so the movie
/// output never joins the session, and
/// AVCaptureMovieFileOutput.startRecording(to:recordingDelegate:) raised
/// "No active/enabled connections" — an Objective-C exception that aborted
/// the app. startRecording now checks canRecord first and returns false.
final class SlowMoCameraManagerTests: XCTestCase {

    /// Before configure(), the output is not in the session.
    func testUnconfiguredManagerDoesNotRecord() {
        let camera = SlowMoCameraManager()
        XCTAssertFalse(camera.canRecord)
        var completionCalled = false
        let started = camera.startRecording { _, _ in completionCalled = true }
        XCTAssertFalse(started)
        XCTAssertFalse(completionCalled,
                       "a recording that never started reported a result")
        // Stopping a recording that never started is a no-op.
        camera.stopRecording()
    }

    #if targetEnvironment(simulator)
    /// The crash itself: the simulator has no back camera, so configure()
    /// leaves the session without the movie output.
    func testConfiguredWithNoCameraDoesNotRecord() {
        let camera = SlowMoCameraManager()
        camera.configure()
        XCTAssertFalse(camera.session.outputs.contains { $0 is AVCaptureMovieFileOutput })
        XCTAssertFalse(camera.canRecord)
        XCTAssertFalse(camera.startRecording { _, _ in })
        camera.stopRecording()
        camera.stop()
    }
    #endif
}

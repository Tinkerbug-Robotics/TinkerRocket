import XCTest
import Combine
@testable import TinkerRocketApp

/// When a pyro command may go out on a direct rocket link.
///
/// While the out computer streams a file it handles no command and sends no
/// telemetry, and nothing stops the stream. The path counted as ready whenever
/// the link was up, so a test fire sent meanwhile waited in the board's queue
/// and went off at the end of the file, long after the countdown.
///
/// Android twin: PyroTestFireTest, the pathBlock tests; the same rules and texts.
final class PyroPathBlockTests: XCTestCase {

    private var now = Date()

    /// A direct link that has just sent a frame, on a clock the test moves.
    private func rocket(heard: Bool = true) -> (BLEDevice, () -> [(UInt8, Data)]) {
        let d = BLEDevice(peripheral: nil, name: "TR-R-Test")
        d.isConnected = true
        d.nowProvider = { [unowned self] in self.now }
        if heard { frame(d) }
        var sent: [(UInt8, Data)] = []
        d.commandTap = { sent.append(($0, $1)) }
        return (d, { sent })
    }

    private func frame(_ d: BLEDevice) {
        d.parseTelemetryData(#"{"st":"READY"}"#.data(using: .utf8)!)
        now = d.lastTelemetryAt!
    }

    private func pass(_ seconds: TimeInterval) { now += seconds }

    func testAFreshLinkIsReady() {
        let (d, sent) = rocket()
        XCTAssertNil(d.pyroPathBlock)
        XCTAssertTrue(d.pyroCommandPathReady)
        d.sendPyroContTest(channel: 3)
        d.sendPyroFire(channel: 2)
        XCTAssertEqual(sent().map { $0.0 }, [35, 36])
        XCTAssertEqual(sent().map { [UInt8]($0.1) }, [[3], [2]])
        XCTAssertTrue(d.contTestPending(channel: 3))
    }

    /// The hazard itself: a download runs, and the last frame is still fresh.
    func testNothingGoesOutWhileThisAppDownloads() {
        let (d, sent) = rocket()
        d.beginDownloadForTesting(filename: "flight.bin") { _ in }
        XCTAssertEqual(d.pyroPathBlock, .sendingFile)
        XCTAssertFalse(d.pyroCommandPathReady)
        d.sendPyroContTest(channel: 3)
        d.sendPyroFire(channel: 2)
        XCTAssertTrue(sent().isEmpty, "it would wait on the board until the end of the file")
        XCTAssertFalse(d.contTestPending(channel: 3), "no TESTING for a test that did not go out")
    }

    /// A download the app gave up on goes on: only the silence tells.
    func testNothingGoesOutOnASilentLink() {
        let (d, sent) = rocket()
        pass(Double(BLEDevice.telemetryStaleThresholdMs) / 1000)
        XCTAssertTrue(d.pyroCommandPathReady, "3 s old is the last age that still counts")
        pass(0.1)
        XCTAssertEqual(d.pyroPathBlock, .noTelemetry)
        XCTAssertFalse(d.pyroCommandPathReady)
        d.sendPyroContTest(channel: 3)
        d.sendPyroFire(channel: 2)
        XCTAssertTrue(sent().isEmpty)
        XCTAssertFalse(d.contTestPending(channel: 3))

        frame(d)
        XCTAssertTrue(d.pyroCommandPathReady, "the next frame clears it")
    }

    func testNothingGoesOutBeforeTheFirstFrame() {
        let (d, sent) = rocket(heard: false)
        XCTAssertEqual(d.pyroPathBlock, .noTelemetry)
        XCTAssertFalse(d.pyroCommandPathReady)
        d.sendPyroFire(channel: 1)
        XCTAssertTrue(sent().isEmpty)
    }

    /// A base station handles commands while it sends a file, and its own check
    /// is the relayed rocket's last frame, as before.
    func testTheBaseStationLinkIsUnchanged() {
        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.isConnected = true
        bs.nowProvider = { [unowned self] in self.now }
        XCTAssertFalse(bs.pyroCommandPathReady, "no rocket heard")
        bs.parseTelemetryData(#"{"rid":1,"st":"READY","run":"Booster"}"#.data(using: .utf8)!)
        var sent: [UInt8] = []
        bs.commandTap = { cmd, _ in sent.append(cmd) }

        bs.beginDownloadForTesting(filename: "lora.bin") { _ in }
        pass(60)
        XCTAssertNil(bs.pyroPathBlock)
        XCTAssertTrue(bs.pyroCommandPathReady)
        bs.sendPyroFire(channel: 2)
        XCTAssertEqual(sent, [50])

        bs.remoteRockets[0].lastSeen = Date().addingTimeInterval(-3.5)
        XCTAssertFalse(bs.pyroCommandPathReady)
        XCTAssertNil(bs.pyroPathBlock)
    }

    // MARK: - What the screens say

    func testT0SaysWhyNoFireWasSent() {
        let (d, _) = rocket()
        d.beginDownloadForTesting(filename: "flight.bin") { _ in }
        XCTAssertEqual(PyroTestView.pathNotReadyText(d),
                       "Rocket is sending a file — no fire command sent")
        d.isDownloading = false
        pass(3.1)
        XCTAssertEqual(PyroTestView.pathNotReadyText(d),
                       "No telemetry from the rocket — no fire command sent")
        // "Link lost" is for a link that is down.
        d.isConnected = false
        XCTAssertNil(d.pyroPathBlock)
        XCTAssertEqual(PyroTestView.pathNotReadyText(d),
                       "Link lost before fire — no fire command sent")

        let bs = BLEDevice(peripheral: nil, name: "TR-B-Test")
        bs.isConnected = true
        XCTAssertEqual(PyroTestView.pathNotReadyText(bs),
                       "Rocket LoRa link not ready — no fire command sent")
    }

    func testTheTextAtADisabledButton() {
        XCTAssertEqual(PyroPathBlock.sendingFile.text, "Rocket is sending a file")
        XCTAssertEqual(PyroPathBlock.noTelemetry.text, "No telemetry from the rocket")
    }

    /// Nothing is published while a link is silent, so FIRE stayed red until
    /// something else redrew the screen. The 2 s tick says it once.
    func testALinkGoneQuietRedrawsTheScreens() {
        let (d, _) = rocket()
        d.refreshPyroPathBlock()
        var redraws = 0
        let watch = d.objectWillChange.sink { _ in redraws += 1 }
        d.refreshPyroPathBlock()
        XCTAssertEqual(redraws, 0, "nothing changed")
        pass(3.1)
        d.refreshPyroPathBlock()
        d.refreshPyroPathBlock()
        XCTAssertEqual(redraws, 1)
        XCTAssertEqual(d.pyroPathBlockAtTick, .noTelemetry)
        watch.cancel()
    }
}

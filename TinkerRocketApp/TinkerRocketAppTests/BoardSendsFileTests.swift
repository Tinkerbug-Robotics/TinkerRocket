import XCTest
@testable import TinkerRocketApp

/// A rocket that sends a file takes no commands until its end: it acknowledges
/// them, keeps 16 and drops any more. No command stops it, so a download the
/// app gave up goes on just the same.
@MainActor
final class BoardSendsFileTests: XCTestCase {

    private var rig: BoardRig!
    private var peripheral: StandInPeripheral!
    /// What the downloads came to, in order.
    private var results: [URL?] = []

    override func setUp() async throws {
        rig = BoardRig()
        peripheral = StandInPeripheral()
        results = []
    }

    override func tearDown() async throws {
        rig = nil
        peripheral = nil
        UserDefaults.standard.removeObject(forKey: "FileCache.shortDownloads")
    }

    private var state: ActiveRocketSyncer.SyncState { rig.syncer.syncState }

    /// In a rocket whose settings it has, with a flight to download.
    private func connect() {
        rig.rocket(own: [.pid], delivered: true)
        rig.connectAndReport(peripheral: peripheral)
        rig.device.files = [FileInfo(name: "flight.bin", size: 4_000_000)]
        rig.takeWrites()   // its calibrations were asked for
        XCTAssertEqual(state, .synced)
    }

    private func download() {
        rig.device.downloadFile("flight.bin") { [unowned self] in results.append($0) }
        settleMainQueue()
    }

    private func piece(_ offset: UInt32, count: Int = 100, eof: Bool = false, abort: Bool = false) {
        var data = withUnsafeBytes(of: offset.littleEndian) { Data($0) }
        data += withUnsafeBytes(of: UInt16(count).littleEndian) { Data($0) }
        data.append((eof ? 1 : 0) | (abort ? 2 : 0))
        rig.device.handleFileChunkForTesting(data + Data(count: count))
        settleMainQueue()
    }

    /// A download the app gives up, because one of the pieces is lost.
    private func giveUpADownload() {
        download()
        piece(0)
        piece(200)
        XCTAssertEqual(results, [nil])
        XCTAssertFalse(rig.device.isDownloading)
    }

    // MARK: - Settings

    /// The board is moved to another rocket and an edit is made: more than the
    /// board would keep.
    func testADownloadGivenUpHoldsTheSettingsUntilItsEnd() {
        connect()
        giveUpADownload()
        rig.rocket("Borealis", own: Set(ConfigGroup.allCases))
        rig.edit { $0.pidKp = 0.55 }
        for i in 3..<20 { piece(UInt32(i) * 100) }
        XCTAssertEqual(rig.sent, [])
        XCTAssertEqual(state, .waitingForDownload(ConfigGroup.allCases))

        piece(2000, eof: true)
        XCTAssertEqual(rig.sent, ConfigGroup.allCases)
        XCTAssertEqual(rig.settings.pidKp, 0.55)
    }

    /// The last piece can be lost, too. A board's telemetry says as much, but
    /// not one frame of it: one gets out between two files.
    func testTwoTelemetryFramesInARowSayThatNoFileComesAnyMore() {
        connect()
        giveUpADownload()
        rig.edit { $0.pidKp = 0.55 }
        rig.pass(1.25)
        piece(300)
        rig.pass(1.25)
        XCTAssertEqual(rig.sent, [])
        rig.pass(1.25)
        XCTAssertEqual(rig.sent, [.pid])
        rig.takeWrites()
        XCTAssertEqual(state, .synced)
    }

    /// A file nobody asked for: the app had given up waiting for its start.
    func testAFileThatComesUnaskedHoldsTheSettings() {
        connect()
        piece(0)
        rig.edit { $0.pidKp = 0.55 }
        XCTAssertEqual(state, .waitingForDownload([.pid]))
        rig.disconnect()
        XCTAssertFalse(rig.device.sendsFile)
    }

    // MARK: - Another download

    /// It would get to the board only at the end of the first, and what comes
    /// until then would be taken for its answer.
    func testNoOtherFileIsAskedForUntilThen() {
        connect()
        giveUpADownload()
        download()
        download()
        XCTAssertEqual(results, [nil, nil, nil])
        XCTAssertEqual(peripheral.count(of: 4), 1)

        piece(300, eof: true)
        download()
        XCTAssertEqual(peripheral.count(of: 4), 2)
        piece(0, eof: true)
        XCTAssertNotNil(results.last ?? nil)
        XCTAssertFalse(rig.device.sendsFile)
    }

    /// The write of the request fails: nothing comes, and the app does not wait
    /// for it.
    func testADownloadWhoseRequestFailsIsOver() {
        connect()
        peripheral.refused = [4]
        download()
        XCTAssertEqual(results, [nil])
        XCTAssertFalse(rig.device.isDownloading)
        rig.edit { $0.pidKp = 0.55 }
        rig.pass(2.5)
        XCTAssertEqual(rig.sent, [.pid])
        rig.takeWrites()
        XCTAssertEqual(state, .synced)

        peripheral.refused = []
        download()
        XCTAssertEqual(peripheral.count(of: 4), 2)
        XCTAssertTrue(rig.device.isDownloading)
    }

    /// The board has the request and sends nothing.
    func testADownloadThatNeverStartsIsGivenUp() {
        connect()
        rig.device.files = []
        download()
        rig.edit { $0.pidKp = 0.55 }
        rig.pass(60)
        XCTAssertEqual(state, .waitingForDownload([.pid]))
        rig.device.downloadTimesOutForTesting()
        settleMainQueue()
        XCTAssertEqual(results, [nil], "not an empty file")
        XCTAssertEqual(rig.sent, [.pid])
    }

    // MARK: - The servo test

    /// The angles come many a second. They would fill the board's memory, and
    /// the stop after them would be lost.
    func testTheServoTestSendsNoAnglesMeanwhile() {
        connect()
        rig.device.sendServoTestAngles([10, 0, 0, 0])
        XCTAssertEqual(peripheral.count(of: 24), 1)
        download()
        for _ in 0..<240 { rig.device.sendServoTestAngles([20, 0, 0, 0]) }
        piece(0)
        piece(200)
        for _ in 0..<240 { rig.device.sendServoTestAngles([20, 0, 0, 0]) }
        rig.device.sendServoTestStop()
        XCTAssertEqual(peripheral.count(of: 24), 1)
        XCTAssertEqual(peripheral.count(of: 25), 1)
        piece(300, eof: true)
        rig.device.sendServoTestAngles([10, 0, 0, 0])
        XCTAssertEqual(peripheral.count(of: 24), 2)
    }

    /// The same for a rocket that is not heard: it may be busy with something
    /// else.
    func testTheServoTestSendsNoAnglesToASilentRocket() {
        connect()
        rig.pass(3, silent: true)
        rig.device.sendServoTestAngles([10, 0, 0, 0])
        XCTAssertEqual(peripheral.count(of: 24), 1)
        rig.pass(0.5, silent: true)
        rig.device.sendServoTestAngles([20, 0, 0, 0])
        XCTAssertEqual(peripheral.count(of: 24), 1)
        rig.pass(1)
        rig.device.sendServoTestAngles([20, 0, 0, 0])
        XCTAssertEqual(peripheral.count(of: 24), 2)
    }

    // MARK: - The writes

    /// Each is counted as it is written, and the board's answer to it is
    /// passed on, for better or worse.
    func testTheAnswerToAWriteIsTheBoards() {
        connect()
        rig.edit { $0.pidKp = 0.55 }
        XCTAssertEqual(peripheral.written.last?.first, 13)
        XCTAssertEqual(rig.device.settingsLink.writes, rig.device.settingsLink.acknowledged)
        rig.takeWrites()
        XCTAssertEqual(state, .synced)

        peripheral.refused = [13]
        rig.edit { $0.pidKp = 0.77 }
        XCTAssertEqual(state, .failed(ActiveRocketSyncer.writeFailedText([.pid])))
        XCTAssertEqual(rig.owed, [.pid])
    }
}

import XCTest
@testable import TinkerRocketApp

/// What every prompt says before a board is put in a rocket
/// (`RocketChoice.text`): the words are BoardText's (BoardTextCasesTests), and
/// these are the values that go into them.
@MainActor
final class MoveQuestionTests: XCTestCase {

    private var directory: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var store: RocketProfileStore!
    private let syncer = ActiveRocketSyncer()

    override func setUp() async throws {
        directory = FileManager.default.temporaryDirectory
            .appendingPathComponent("MoveQuestionTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "MoveQuestionTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        store = RocketProfileStore(directory: directory, defaults: defaults)
    }

    override func tearDown() async throws {
        syncer.detach()
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    /// It names what is sent and what is not, and why. Not the channels, which
    /// the board does not get.
    func testWhatTheRocketWouldRefuseIsNotPromised() {
        let atlas = store.addRocket(name: "Atlas").id
        store.edit(atlas, own: ConfigGroup.applying(to: .beetle)) {
            $0.pyro1Enabled = true
            $0.pyro1TriggerValue = 200
        }
        XCTAssertEqual(text(.existing(atlas), .beetle),
                       "Atlas's settings are sent to the board the next time it is connected and powered on: IMU "
                           + "mounting, IMU rate, GNSS log, Battery type. Pyro settings not sent: channel 1's trigger is outside "
                           + "what the rocket accepts. Change it in the rocket's settings. Until then the board keeps "
                           + "its own, pyro channels included.")
        store.edit(atlas) { $0.pyro1TriggerValue = 2 }
        XCTAssertEqual(text(.existing(atlas), .beetle),
                       "Atlas's settings are sent to the board the next time it is connected and powered on: IMU "
                           + "mounting, IMU rate, GNSS log, Battery type, Pyro. Pyro: CH1 2.0s after apogee, CH2 off, CH3 off, CH4 "
                           + "off.")
    }

    /// A Beetle has neither a camera nor fins: it is sent none.
    func testItGoesByWhatTheBoardIs() {
        let atlas = store.addRocket(name: "Atlas").id
        store.edit(atlas, own: [.camera, .pid]) { _ in }
        XCTAssertEqual(text(.existing(atlas), .beetle),
                       "The board's settings, pyro channels included, are read into Atlas the next time it is "
                           + "connected and powered on.")
        XCTAssertEqual(text(.existing(atlas), .mantis)?.contains("PID gains, Camera."), true)
    }

    func testAltitudesAreInTheUsersUnits() {
        let atlas = store.addRocket(name: "Atlas").id
        store.edit(atlas) {
            $0.pyro2Enabled = true
            $0.pyro2TriggerMode = PyroTriggerRule.modeAltitudeOnDescent
            $0.pyro2TriggerValue = 150
        }
        XCTAssertEqual(text(.existing(atlas), .beetle, units: .metric)?.contains("CH2 150m AGL on descent"), true)
        XCTAssertEqual(text(.existing(atlas), .beetle, units: .imperial)?.contains("CH2 492ft AGL on descent"), true)
    }

    /// Its magnetometer calibration comes along, and was made with another
    /// rocket around the board. A new rocket is always another one.
    func testTheCalibrationIsToBeMadeAgain() {
        let atlas = store.addRocket(name: "Atlas").id, comet = store.addRocket(name: "Comet").id
        store.moveBoard("BOARD1", to: atlas)
        let read = "The board's settings, pyro channels included, are read into "
        let when = " the next time it is connected and powered on."
        XCTAssertEqual(text(.existing(comet), .beetle), read + "Comet" + when)
        store.saveMagCal(MagCalData(offsetX: 1, offsetY: 2, offsetZ: 3, fieldR_uT: 48, residualUT: 1,
                                    calibratedOnUnitID: "BOARD1", calibratedAt: Date(), rocketId: atlas), for: "BOARD1")
        XCTAssertEqual(text(.existing(comet), .beetle), read + "Comet" + when
                       + " The board's magnetometer was calibrated in Atlas: calibrate it again in Comet.")
        XCTAssertEqual(text(.new, .beetle), read + "the new rocket" + when
                       + " The board's magnetometer was calibrated in Atlas: calibrate it again in the new rocket.")
        store.moveBoard("BOARD1", to: comet)
        XCTAssertEqual(text(.existing(atlas), .beetle), read + "Atlas" + when)
        store.deleteRocket(atlas)
        XCTAssertEqual(text(.new, .beetle), read + "the new rocket" + when
                       + " Calibrate the board's magnetometer again in the new rocket.")
    }

    // MARK: - Helpers

    private func text(_ choice: RocketChoice, _ family: BoardFamily?, units: UnitSystem = .metric) -> String? {
        choice.text(for: BoardToMove(unitID: "BOARD1", givenName: "Bench 2", family: family, link: nil),
                    store: store, syncer: syncer, units: units)
    }
}

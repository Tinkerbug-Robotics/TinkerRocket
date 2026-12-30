import CoreLocation
import XCTest
@testable import TinkerRocketApp

/// Which rocket is on the dashboard, and that a tap on another one's row
/// switches the whole of it: the cards, the arrow, voice, the pyro test and the
/// rocket that the base station's radio follows (owner, 2026-12-27).
@MainActor
final class ShownRocketTests: XCTestCase {

    private var suiteName: String!
    private var defaults: UserDefaults!
    private var store: RocketProfileStore!
    private var fleet: BLEFleet!
    private var directory: URL!

    override func setUp() async throws {
        suiteName = "ShownRocketTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
        directory = FileManager.default.temporaryDirectory.appendingPathComponent(suiteName, isDirectory: true)
        store = RocketProfileStore(directory: directory, defaults: defaults)
        fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
    }

    override func tearDown() async throws {
        fleet.disconnectAll()
        try? FileManager.default.removeItem(at: directory)
        defaults.removePersistentDomain(forName: suiteName)
    }

    // MARK: - Setup

    private func connect(_ name: String) -> BLEDevice {
        let link = UUID()
        let device = FirmwareUpdateLiveDeviceTests.LinkedDevice(link, name: name)
        fleet.linkDidConnect(device, link: link, name: name)
        return device
    }

    /// A base station on network 5. `sf`: its spreading factor, at 250 kHz and
    /// 4/5; nil while its settings are not read.
    private func station(sf: Int? = 8) -> BLEDevice {
        let bs = connect("TR-B-Test")
        bs.receive(report: "config_identity", ["uid": "BASE1", "un": "Base", "nid": 5, "dt": "B"])
        if let sf { bs.receive(report: "config", ["lsf": sf, "lbw": 250, "lcr": 5]) }
        return bs
    }

    private func board(_ id: Int, _ name: String) -> BLEDevice {
        let board = connect("TR-R-Test")
        board.receive(BoardPower.on.rawValue)
        board.receive(report: "config_identity", ["uid": "BOARD\(id)", "un": name, "nid": 5, "rid": id])
        return board
    }

    private func hears(_ bs: BLEDevice, _ id: Int, _ name: String, _ state: String = "READY", flags: Int = 0) {
        bs.receive(#"{"rid":\#(id),"run":"\#(name)","st":"\#(state)","fs":\#(flags),"h":1}"#)
    }

    private func subject(_ id: UInt8) throws -> RocketSubject {
        try XCTUnwrap(fleet.scopedRockets.first { $0.key?.rocketID == id })
    }

    private var shown: UInt8? { fleet.shownRocket?.key?.rocketID }

    // MARK: - Which one is on screen

    func testThroughABaseStationItIsTheOneItFollows() throws {
        let bs = station()
        XCTAssertNil(fleet.shownRocket, "none was heard")
        hears(bs, 1, "Booster")
        hears(bs, 2, "Dart")
        XCTAssertEqual(bs.focusRocketID, 1)
        XCTAssertEqual(shown, 1)
        XCTAssertTrue(fleet.rocket(on: bs)?.id == fleet.shownRocket?.id)
    }

    /// The followed one has not been heard, another has: nothing is on screen,
    /// and the other one has its row.
    func testARocketThatIsNotFollowedDoesNotTakeTheScreen() throws {
        let bs = station()
        fleet.setFocus(baseStation: bs, rocketID: 7)
        hears(bs, 2, "Dart")
        guard bs.focusRocketID == 7 else { return XCTFail("the pin moved to \(bs.focusRocketID ?? 0)") }
        XCTAssertNil(fleet.shownRocket)
        XCTAssertEqual(fleet.dashboardRockets.map { $0.key?.rocketID }, [2])
        fleet.show(try subject(2))
        XCTAssertEqual(shown, 2)
    }

    func testABoardThatConnectsDoesNotTakeTheScreen() throws {
        let bs = station()
        hears(bs, 1, "Booster")
        let dart = board(2, "Dart")
        XCTAssertEqual(shown, 1)
        fleet.show(try subject(2))
        XCTAssertTrue(fleet.activeDevice === dart)
        XCTAssertEqual(shown, 2)
        XCTAssertEqual(bs.focusRocketID, 1, "it does not hear Dart")
        fleet.show(try subject(1))
        XCTAssertTrue(fleet.activeDevice === bs)
        XCTAssertEqual(shown, 1)
    }

    // MARK: - A tap switches everything

    func testATapMovesTheRadioAndWhatFollowsIt() throws {
        let bs = station()
        hears(bs, 1, "Booster")
        hears(bs, 2, "Dart", "LANDED")
        var sent: [(UInt8, Data)] = []
        bs.commandTap = { command, payload in sent.append((command, payload ?? Data())) }
        XCTAssertEqual(fleet.tap(on: try subject(2)), .select)
        fleet.show(try subject(2))
        XCTAssertEqual(shown, 2)
        XCTAssertEqual(bs.focusRocketID, 2)
        XCTAssertEqual(bs.telemetry.state, "LANDED", "the cards are Dart's at once")
        XCTAssertEqual(sent.filter { $0.0 == 45 }.count, 1, "the base station is told: \(sent)")
        // Again: nothing to switch.
        fleet.show(try subject(2))
        XCTAssertEqual(sent.filter { $0.0 == 45 }.count, 1)
    }

    /// Of a rocket on its own link that the base station hears too, both.
    func testARocketOnItsOwnLinkTakesTheRadioWithIt() throws {
        let bs = station()
        hears(bs, 1, "Booster")
        hears(bs, 2, "Dart")
        let dart = board(2, "Dart")
        fleet.show(try subject(2))
        XCTAssertTrue(fleet.activeDevice === dart)
        XCTAssertTrue(fleet.shownRocket?.direct === dart)
        XCTAssertEqual(bs.focusRocketID, 2)
    }

    /// It asks first only where the radio would let go of a rocket in the air.
    func testATapAsksWhileTheFollowedOneFliesAndTheRadioFollowsOne() throws {
        for (sf, flying, expected) in [(8, true, RowTap.select), (9, true, .confirm), (nil, true, .confirm),
                                       (9, false, .select)] {
            fleet.disconnectAll()
            fleet = BLEFleet(knownDevices: KnownDeviceStore(defaults: defaults))
            let bs = station(sf: sf)
            hears(bs, 1, "Booster", flying ? "INFLIGHT" : "READY", flags: flying ? 1 : 0)
            hears(bs, 2, "Dart")
            XCTAssertEqual(fleet.tap(on: try subject(2)), expected, "SF\(sf ?? 0), flying \(flying)")
            XCTAssertEqual(fleet.tap(on: try subject(1)), .select, "it is followed already")
        }
    }

    // MARK: - Hidden rows

    func testTheRocketOnScreenIsNeverHidden() throws {
        let bs = station()
        hears(bs, 1, "Booster")
        hears(bs, 2, "Dart")
        fleet.hiddenRocketKeys = Set(fleet.scopedRockets.compactMap(\.key))
        XCTAssertEqual(fleet.dashboardRockets.map { $0.key?.rocketID }, [1])
        fleet.show(try subject(2))
        XCTAssertEqual(fleet.dashboardRockets.map { $0.key?.rocketID }, [2])
        XCTAssertFalse(fleet.hiddenRocketKeys.contains(RocketKey(networkID: 5, rocketID: 2)))
    }

    // MARK: - A rocket flies out of Bluetooth range

    func testTheBaseStationTakesOverTheRocketWhoseLinkDrops() throws {
        let bs = station(sf: 9)
        hears(bs, 1, "Booster")
        let dart = board(2, "Dart")
        hears(bs, 2, "Dart")
        // On screen by its own link, while the radio follows the other one.
        fleet.activeDeviceID = dart.peripheralID
        XCTAssertEqual(shown, 2)
        fleet.linkDidDrop(dart.peripheralID!, name: "Dart") {}
        XCTAssertTrue(fleet.activeDevice === bs)
        XCTAssertEqual(bs.focusRocketID, 2)
        XCTAssertEqual(shown, 2, "the same rocket, now over LoRa")
    }

    /// Not when the radio would let go of another one in the air.
    func testTheBaseStationKeepsARocketInTheAir() throws {
        let bs = station(sf: 9)
        hears(bs, 1, "Booster", "INFLIGHT", flags: 1)
        let dart = board(2, "Dart")
        hears(bs, 2, "Dart")
        fleet.activeDeviceID = dart.peripheralID
        fleet.linkDidDrop(dart.peripheralID!, name: "Dart") {}
        XCTAssertEqual(bs.focusRocketID, 1)
        XCTAssertEqual(shown, 1)
    }

    /// The link of a board that is not on screen changes nothing.
    func testAnotherBoardsDropLeavesTheScreenAlone() throws {
        let bs = station()
        hears(bs, 1, "Booster")
        let dart = board(2, "Dart")
        hears(bs, 2, "Dart")
        XCTAssertEqual(shown, 1)
        fleet.linkDidDrop(dart.peripheralID!, name: "Dart") {}
        XCTAssertEqual(shown, 1)
        XCTAssertEqual(bs.focusRocketID, 1)
    }

    /// Before the phone walks away from a rocket on its own link: the base
    /// station's line says whether the radio will carry it.
    func testWhetherTheBaseStationHearsTheRocketOnItsOwnLink() throws {
        let bs = station()
        let dart = board(2, "Dart")
        func says(after: TimeInterval = 0) throws -> PinnedRow.Slot? {
            try subject(2).heardSlot(by: bs, now: Date().addingTimeInterval(after))
        }
        XCTAssertEqual(try says(), .init("Not Connected", .caution))
        hears(bs, 1, "Booster")
        XCTAssertEqual(try says(), .init("Not Connected", .caution), "it hears another one")
        XCTAssertNil(try subject(1).heardSlot(by: bs, now: Date()), "its row is the base station's already")
        hears(bs, 2, "Dart")
        XCTAssertEqual(try says(), .init("Connected", .ok))
        XCTAssertEqual(try says(after: 20.5), .init("Last Heard 20 s Ago", .caution))
        XCTAssertEqual(try says(after: 130), .init("Last Heard 2 min Ago", .caution))
        XCTAssertNotNil(try subject(2).radioFrame(by: bs, now: Date()))
        XCTAssertNil(try subject(2).radioFrame(by: bs, now: Date().addingTimeInterval(20.5)), "old")
        // Off, it sends no telemetry.
        dart.receive(BoardPower.off.rawValue)
        XCTAssertNil(try says(after: 20))
    }

    /// The LoRa dot, the base station's line and the LoRa bar never contradict
    /// each other: the dot is green exactly while the line says "Connected" and
    /// the bar has a frame.
    func testTheLoraDotAgreesWithTheLineAndTheBar() throws {
        let bs = station()
        let dart = board(2, "Dart")
        func dot(_ id: UInt8 = 2, after: TimeInterval = 0) throws -> LoraDot {
            let rocket = try subject(id), now = Date().addingTimeInterval(after)
            let dot = rocket.loraDot(by: bs, now: now), hears = rocket.radioFrame(by: bs, now: now) != nil
            if let line = rocket.heardSlot(by: bs, now: now) {
                XCTAssertEqual(line.level == .ok, dot == .hears, "\(line.text), \(dot)")
                XCTAssertEqual(hears, dot == .hears, "\(dot)")
            }
            return dot
        }
        func lastHeard(_ dot: LoraDot) -> Int? { if case .lastHeard(let sec) = dot { return Int(sec) } else { return nil } }

        XCTAssertEqual(try dot(), .neverHeard)
        hears(bs, 1, "Booster")
        XCTAssertEqual(try dot(), .neverHeard, "it hears another one")
        // On the radio alone, where the line has nothing to say.
        XCTAssertEqual(try dot(1), .hears)
        XCTAssertEqual(lastHeard(try dot(1, after: 20.5)), 20)

        hears(bs, 2, "Dart")
        XCTAssertEqual(try dot(), .hears)
        XCTAssertEqual(try dot(after: 2), .hears)
        XCTAssertEqual(lastHeard(try dot(after: 20.5)), 20)

        // Switched off, it is not heard any more: a few seconds later for all three.
        dart.receive(report: "config", ["ltxd": true])
        XCTAssertEqual(try dot(), .hears)
        XCTAssertEqual(try dot(after: 4), .switchedOff)
        dart.receive(report: "config", ["ltxd": false])
        XCTAssertEqual(lastHeard(try dot(after: 4)), 4)
        // With no region it sends nothing (T10-S6). One that says nothing of
        // regions has a radio that is on.
        dart.receive(report: "config_region", ["lrg": 0])
        XCTAssertEqual(try dot(), .hears)
        XCTAssertEqual(try dot(after: 4), .noRegion)
        dart.receive(report: "config_region", ["lrg": 1])
        XCTAssertEqual(lastHeard(try dot(after: 4)), 4)

        // While it looks for noise it hears none, and nobody can say.
        bs.receive(#"{"st":"READY","bscn":12}"#)
        XCTAssertEqual(try dot(after: 20), .scanning)
        bs.receive(#"{"st":"READY"}"#)
        XCTAssertEqual(lastHeard(try dot(after: 20)), 20)

        // Off, it sends no telemetry.
        dart.receive(BoardPower.off.rawValue)
        XCTAssertEqual(try dot(after: 20), .flightComputerOff)
    }

    /// `T05-S7`: the base station's own readings go into the line of a rocket
    /// lost on a chosen channel; the rule itself is in the shared cases.
    func testARocketLostOnAChosenChannelHasALine() throws {
        let bs = station()
        func fixed(at mhz: Double) {
            bs.receive(report: "config", ["lf": mhz, "lbw": 250, "lhd": true])
            bs.receive(report: "config_region", ["lrg": 1])
        }
        func line(after: TimeInterval = 90) -> String? {
            let now = Date().addingTimeInterval(after)
            bs.remoteRockets.first { $0.rocketID == 1 }?.lastSeen = now.addingTimeInterval(-2)
            return bs.lostOnChannelLine(rocketID: 2, now: now)
        }
        fixed(at: 911.5)
        XCTAssertNil(line(), "it never heard this one")
        hears(bs, 1, "Booster")
        hears(bs, 2, "Dart")
        XCTAssertEqual(line()?.contains("922.5 MHz"), true, line() ?? "no line")
        XCTAssertNil(line(after: 30), "not lost yet")
        hears(bs, 1, "Booster", "INFLIGHT")
        XCTAssertNil(line(), "the other one flies")
        hears(bs, 1, "Booster")
        XCTAssertNotNil(line())
        fixed(at: 922.5)
        XCTAssertNil(line(), "it listens where a restarted rocket waits")
        bs.receive(report: "config", ["lf": 911.5, "lbw": 250, "lhd": false])
        XCTAssertNil(line(), "it changes channels by itself")
    }

    /// Before it has said which one it is, nobody can say whether it is heard.
    func testTheLoraDotOfABoardThatHasNotSaidWhichItIs() throws {
        let bs = station()
        let new = connect("TR-R-Test")
        new.receive(BoardPower.on.rawValue)
        let rocket = try XCTUnwrap(fleet.scopedRockets.first { $0.direct === new })
        XCTAssertNil(rocket.heardSlot(by: bs, now: Date()))
        XCTAssertEqual(rocket.loraDot(by: bs, now: Date()), .notIdentified)
    }

    /// The bar's files are the rocket's on screen. The settings are one page for
    /// it and the base station, with whichever is connected.
    func testTheBarIsTheRocketsOnScreen() throws {
        let bs = station()
        XCTAssertTrue(fleet.barDevice === bs, "no rocket is on screen")
        XCTAssertTrue(fleet.settingsDevice === bs)
        hears(bs, 1, "Booster")
        XCTAssertEqual(shown, 1)
        XCTAssertNil(fleet.barDevice, "only on the radio")
        XCTAssertTrue(fleet.settingsDevice === bs)
        let dart = board(2, "Dart")
        fleet.show(try subject(2))
        XCTAssertTrue(fleet.barDevice === dart)
        XCTAssertTrue(fleet.settingsDevice === dart)
        XCTAssertTrue(fleet.mapDevice === bs, "the map keeps the link that outlasts it")
        fleet.show(try subject(1))
        XCTAssertNil(fleet.barDevice)
    }

    func testTheRadioOnlyQuestion() {
        let files = RadioOnlyPrompt(rocket: "Atlas")
        XCTAssertEqual(files.title, "Connect to Atlas?")
        XCTAssertEqual(files.message, "The app only has Atlas over the radio. Its flights open once its board is connected by Bluetooth.")
        XCTAssertEqual(RadioOnlyPrompt.baseStation, "Base Station Logs")
    }

    func testTheQuestionNamesEachBoard() {
        let one = DisconnectPrompt(names: ["Beetle"])
        XCTAssertEqual([one.title] + one.buttons, ["Disconnect Beetle?", "Disconnect"])
        XCTAssertNil(one.all)
        let two = DisconnectPrompt(names: ["Beetle", "Field Base"])
        XCTAssertEqual([two.title] + two.buttons, ["Disconnect?", "Disconnect Beetle", "Disconnect Field Base"])
        XCTAssertEqual(two.all, "Disconnect all")
    }

    // MARK: - What a row is made from

    /// An out computer that goes on sending while its flight computer is silent
    /// has old data on a live link (#831).
    func testValuesAreAsOldAsTheBoardSays() throws {
        let dart = board(2, "Dart")
        let now = Date()
        XCTAssertEqual(try subject(2).shownFreshness(now: now), .live)
        dart.receive(BoardPower.stale.rawValue)
        XCTAssertEqual(try subject(2).shownFreshness(now: now), .stale(age: 5))
    }

    func testWhetherTheBoardHasThePyroSettings() {
        let atlas = store.addRocket(name: "Atlas").id
        var frame = TelemetryData()
        store.moveBoard("BOARD1", to: atlas)
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: nil), .onBoard, "nobody has set them")
        store.edit(atlas) { $0.pyro1Enabled = true; $0.pyro1TriggerMode = 0; $0.pyro1TriggerValue = 2 }
        XCTAssertTrue(store.owed(to: "BOARD1").contains(.pyro))
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: nil), .notSent, "a base station can send it none")
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: .sending([.pyro])), .sending)
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: .failed("")), .notSent)
        // What the rocket would refuse is not on its way.
        store.edit(atlas) { $0.pyro1TriggerValue = 200 }
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: .sending([.pyro])), .notSent)
        XCTAssertEqual(store.pyroSettings(of: "BOARD9", frame: frame, state: nil), .onBoard, "a board in no rocket")
        // A rocket that flies without charges misses nothing.
        store.edit(atlas) { $0.pyro1Enabled = false }
        XCTAssertTrue(store.owed(to: "BOARD1").contains(.pyro))
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: nil), .onBoard)
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: .sending([.pyro])), .onBoard)
        // The board still has channel 2 enabled, and would fire it.
        frame.sensor_health = 1 << 14
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: nil), .notSent)
        XCTAssertEqual(store.pyroSettings(of: "BOARD1", frame: frame, state: .sending([.pyro])), .sending)
    }

    /// What no frame says: two boards on one Board ID, of a rocket on the
    /// radio, and a firmware update left unfinished, of one on its own link.
    func testTheVerdictHasWhatThePhoneKnowsOfTheBoard() throws {
        let syncer = ActiveRocketSyncer()
        func reasons() -> [String] {
            fleet.namedRows(store: store, syncer: syncer, phone: nil, now: Date()).first?.row.verdict.reasons.map(\.short) ?? []
        }
        let frame = #""st":"PRELAUNCH","fs":16,"vol":8.1,"nsat":12,"h":\#(0x100555)"#
        let bs = station()
        syncer.settingsHold = { _ in true }
        bs.receive("{\"rid\":1,\"run\":\"Main\",\(frame)}")
        XCTAssertEqual(reasons(), [])
        bs.receive("{\"rid\":1,\"run\":\"Main\",\"dup\":1,\(frame)}")
        XCTAssertEqual(reasons(), ["two boards, one ID"])
        let main = board(1, "Main")
        main.receive("{\(frame)}")
        XCTAssertEqual(reasons(), ["update not finished"])
        syncer.settingsHold = { _ in false }
        XCTAssertEqual(reasons(), [])
    }

    /// Two boards in one rocket: the row with one name to show has the board's.
    func testTwoRowsOfOneRocketAreToldApartByTheirBoards() {
        let atlas = store.addRocket(name: "Atlas").id
        for unit in ["BOARD1", "BOARD2"] { store.moveBoard(unit, to: atlas) }
        _ = board(1, "Main")
        func names() -> [String] {
            fleet.namedRows(store: store, syncer: ActiveRocketSyncer(), phone: nil, now: Date()).map(\.shortName)
        }
        XCTAssertEqual(names(), ["Atlas"])
        _ = board(2, "Backup")
        XCTAssertEqual(names().sorted(), ["Backup", "Main"])
    }

    /// Heard over the radio it has to be found; on its own link it is in hand,
    /// where a charge that did not fire comes first.
    func testALandedRowSaysHowFarOnlyOverTheRadio() throws {
        let bs = station()
        hears(bs, 1, "Main", "LANDED", flags: 255)
        let key = RocketKey(networkID: 5, rocketID: 1)
        fleet.lastValidRocketFixes[key] = LastValidRocketFix(
            rocketID: 1, latitude: 33.1, longitude: -118, numSats: 9, fixDate: Date())
        func headline() throws -> PinnedRow.Headline {
            let phone = CLLocationCoordinate2D(latitude: 33, longitude: -118)
            return try XCTUnwrap(
                fleet.namedRows(store: store, syncer: ActiveRocketSyncer(), phone: phone, now: Date()).first).row.headline
        }
        guard case .recovery(let away) = try headline() else { return XCTFail("\(try headline())") }
        XCTAssertEqual(away.distanceM, 11_120, accuracy: 100)
        let main = board(1, "Main")
        main.receive(#"{"st":"LANDED","fs":255,"h":1}"#)
        if case .recovery = try headline() { XCTFail("it is on its own link") }
    }
}

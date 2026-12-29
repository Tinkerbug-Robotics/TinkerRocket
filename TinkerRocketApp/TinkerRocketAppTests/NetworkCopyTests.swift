import XCTest
@testable import TinkerRocketApp

/// The network-ID words (NetworkCopy): the base station's drop line on the
/// dashboard's Signal card and the footer of Settings ▸ Network.
///
/// 2026-12-11: a rocket on network ID 153 and a base station on 240. The line
/// said only "Network ID mismatch … Check Settings ▸ Network", and the fix sat
/// under the last LoRa section, so it now names the ID the base station hears
/// ("nidh"), its own, and the fix. The words are pinned verbatim here and in
/// Android NetidDropsLineTest: change both or neither.
final class NetworkCopyTests: XCTestCase {

    private func line(_ drops: Int?, heard: Int? = nil, baseID: Int = 0, appID: Int = 0,
                      trackingHealthy: Bool = false) -> (text: String, warn: Bool)? {
        NetworkCopy.dropLine(drops: drops, heard: heard, baseID: baseID, appID: appID,
                             trackingHealthy: trackingHealthy)
    }

    func testNothingDropped_NoLine() {
        XCTAssertNil(line(nil))
        XCTAssertNil(line(0, heard: 153, baseID: 240, appID: 240))
    }

    func testWhileTracking_ItIsInformation() throws {
        let l = try XCTUnwrap(line(4, trackingHealthy: true))
        XCTAssertFalse(l.warn)
        XCTAssertEqual(l.text, "Hearing 4 packets from other networks. Normal if another pair is nearby.")
    }

    func testWhileTracking_ItNamesTheNetworkItHears() throws {
        let l = try XCTUnwrap(line(1, heard: 77, baseID: 240, appID: 240, trackingHealthy: true))
        XCTAssertFalse(l.warn)
        XCTAssertEqual(l.text, "Hearing 1 packet from network ID 77. Normal if another pair is nearby.")
    }

    /// The 2026-12-11 bench, with the base station on the app's network.
    func testTheBoardIsOffTheNetwork_ConnectToIt() throws {
        let l = try XCTUnwrap(line(37, heard: 153, baseID: 240, appID: 240))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. "
            + "Connect to that board and tap \"Set Rocket to …\" in Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    /// The same bench the other way round: the base station is the stray.
    func testTheBaseStationIsOffTheNetwork_MoveIt() throws {
        let l = try XCTUnwrap(line(37, heard: 153, baseID: 240, appID: 153))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 37 packets from ID 153. "
            + "To move this base station to ID 153, tap \"Set Base Station to …\" in Settings ▸ Network, "
            + "or tap \"Move all devices to ID 153\" in My Devices.")
    }

    /// Older base station firmware sends the count without the ID.
    func testOlderFirmware_NoHeardID() throws {
        let l = try XCTUnwrap(line(4, baseID: 240, appID: 240))
        XCTAssertTrue(l.warn)
        XCTAssertEqual(l.text,
            "Network ID mismatch: 4 packets dropped. "
            + "Connect to the board and tap \"Set Rocket to …\" in Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    /// No identity readback yet: say what it heard, not a guessed own ID.
    func testOwnIDNotReadYet() throws {
        let l = try XCTUnwrap(line(2, heard: 0, baseID: 0, appID: 240))
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station dropped 2 packets from ID 0. "
            + "Connect to that board and tap \"Set Rocket to …\" in Settings ▸ Network, "
            + "or tap \"Move all devices to ID 240\" in My Devices.")
    }

    func testNoAppNetwork_PointsAtMyDevices() throws {
        let l = try XCTUnwrap(line(5, heard: 153, baseID: 240, appID: 0))
        XCTAssertEqual(l.text,
            "Network ID mismatch: this base station is on ID 240 and dropped 5 packets from ID 153. "
            + "Give all your devices one network in My Devices.")
    }

    func testSettingsFooter_SameWordsAsAndroid() {
        XCTAssertEqual(NetworkCopy.settingsFooter(rocketIsOff: true, stationIsOff: false),
            "The rocket is on a different network ID and can't hear your other devices. "
            + "Tap \"Set Rocket to …\" to move it to your network.")
        XCTAssertEqual(NetworkCopy.settingsFooter(rocketIsOff: false, stationIsOff: true),
            "The base station is on a different network ID and can't hear your other devices. "
            + "Tap \"Set Base Station to …\" to move it to your network.")
        XCTAssertEqual(NetworkCopy.settingsFooter(rocketIsOff: true, stationIsOff: true),
            "The rocket and the base station are not on your network ID. "
            + "Tap \"Set Rocket to …\" and \"Set Base Station to …\" to move them to it.")
        XCTAssertEqual(NetworkCopy.settingsFooter(rocketIsOff: false, stationIsOff: false),
            "Devices only hear each other on the same network ID. "
            + "If another flyer at the field uses the same ID, pick another under Change Network.")
    }

    func testTheRowsInSettings_SameWordsAsAndroid() {
        XCTAssertEqual(NetworkCopy.nameAndID("Tinkerbug", id: 153), "Tinkerbug · 153")
        XCTAssertEqual(NetworkCopy.nameAndID("", id: 153), "ID 153")
        XCTAssertEqual(NetworkCopy.nameAndID("Tinkerbug", id: 0), "Tinkerbug")
        XCTAssertEqual(NetworkCopy.nameAndID("", id: 0), "Not Set")
        XCTAssertEqual(NetworkCopy.moveBoard("Rocket", to: "Tinkerbug", id: 153), "Set Rocket to \"Tinkerbug\" (ID 153)")
        XCTAssertEqual(NetworkCopy.moveBoard("Base Station", to: "", id: 153), "Set Base Station to ID 153")
    }

    // MARK: - The Network page (user 2026-12-27)

    func testThePagesRows_SameWordsAsAndroid() {
        XCTAssertEqual(NetworkCopy.changeNetwork, "Change Network")
        XCTAssertEqual(NetworkCopy.pageTitle, "Network")
        XCTAssertEqual(NetworkCopy.rowName, "Name")
        XCTAssertEqual(NetworkCopy.rowID, "ID")
        XCTAssertEqual(NetworkCopy.notSet, "Not Set")
        XCTAssertEqual(NetworkCopy.yourNetwork, "Your Network")
        XCTAssertEqual(NetworkCopy.thisDevice, "This Device")
        XCTAssertEqual(NetworkCopy.changeNameOrID, "Change name or ID…")
        XCTAssertEqual(NetworkCopy.pickAnotherID, "Pick another ID")
        XCTAssertEqual(NetworkCopy.idInvalid, "The ID is a number from 1 to 255.")
        XCTAssertEqual(NetworkCopy.devicesHeader, "Devices")
        XCTAssertEqual(NetworkCopy.noDevices, "No devices yet.")
        XCTAssertEqual(NetworkCopy.moveAll(appID: 42), "Move all devices to ID 42")
    }

    func testThePagesFooter_SaysWhatSavingAnotherIDDoes() {
        let base = "Devices only hear each other on the same network ID. "
            + "The name is this app's label for it; another phone you fly with needs the same ID."
        let pick = base + " If another flyer at the field uses the same ID, pick another."
        XCTAssertEqual(NetworkCopy.networkFooter(savedID: 42, typedID: nil), pick)
        XCTAssertEqual(NetworkCopy.networkFooter(savedID: 42, typedID: 42), pick, "the saved one, typed again")
        XCTAssertEqual(NetworkCopy.networkFooter(savedID: 0, typedID: 9), pick, "no network yet: no devices on one")
        XCTAssertEqual(NetworkCopy.networkFooter(savedID: 42, typedID: 9),
            base + " Saving changes this app only: your devices keep the ID they have until you move them below.")
    }

    func testABoardsLine() {
        XCTAssertEqual(NetworkCopy.boardState(.on), "On this network")
        XCTAssertEqual(NetworkCopy.boardState(.other(7)), "On ID 7")
        XCTAssertEqual(NetworkCopy.boardState(.other(0)), "Not on a network yet")
        XCTAssertEqual(NetworkCopy.boardState(.queued(from: 7)), "On ID 7 until its next Bluetooth connection")
        XCTAssertEqual(NetworkCopy.boardState(.queued(from: 0)), "Moves here at its next Bluetooth connection")
        XCTAssertEqual(NetworkCopy.boardState(.leaving(to: 9)), "Set to move to ID 9 at its next Bluetooth connection")
        XCTAssertEqual(NetworkCopy.boardState(.unread), "Not read yet")
        XCTAssertEqual(NetworkCopy.boardState(.anothers(7)), "On ID 7, its owner's network")
        XCTAssertEqual(NetworkCopy.boardState(.anothers(0)), "Not on a network yet")
    }

    func testTheLineUnderTheBoards() {
        let relay = "A base station can't pass a new network ID on to a rocket, so connect each one once."
        XCTAssertEqual(NetworkCopy.devicesFooter(toMove: 0, queued: 0, total: 0),
                       "Connect to a board or base station and set it up to add it here.")
        XCTAssertEqual(NetworkCopy.devicesFooter(toMove: 0, queued: 0, total: 3),
                       "All your devices are on this network.")
        XCTAssertEqual(NetworkCopy.devicesFooter(toMove: 1, queued: 0, total: 3),
            "1 device is on a different network ID and can't hear the others. "
            + "Connected ones move now; the rest at their next connect.")
        XCTAssertEqual(NetworkCopy.devicesFooter(toMove: 0, queued: 1, total: 3),
                       "1 device moves at its next Bluetooth connection. " + relay)
        XCTAssertEqual(NetworkCopy.devicesFooter(toMove: 2, queued: 2, total: 5),
            "2 devices are on a different network ID and can't hear the others. "
            + "Connected ones move now; the rest at their next connect. "
            + "2 devices move at their next Bluetooth connection. " + relay)
    }
}

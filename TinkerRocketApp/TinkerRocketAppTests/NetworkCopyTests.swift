import XCTest
@testable import TinkerRocketApp

/// The network-ID words of Settings › Network and its page (NetworkCopy),
/// pinned verbatim here and in Android NetworkCopyTest: change both or neither.
/// The base station's line for another network's packets is in RadioLinesTests.
final class NetworkCopyTests: XCTestCase {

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

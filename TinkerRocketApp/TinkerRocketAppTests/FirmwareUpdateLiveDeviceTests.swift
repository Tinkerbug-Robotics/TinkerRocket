import XCTest
import Combine
@testable import TinkerRocketApp

/// 2026-10-16, a V9 updated over BLE: the out computer flashed fine, but then
/// "Flash Flight Computer" stayed grayed out with a matching FC image picked,
/// until the operator left Settings and came back in.
///
/// The firmware screen held the BLEDevice that Settings was opened with. The
/// OC reboots after its own flash, and BLEFleet replaces the BLEDevice on every
/// disconnect/reconnect, so the held one went dead: `isConnected` false for
/// good, which is one of the Flash button's disable terms. The screen now runs
/// on `BLEFleet.liveDevice(for:)`. These tests drive the fleet the way the radio
/// does, no view anywhere.
@MainActor
final class FirmwareUpdateLiveDeviceTests: XCTestCase {

    /// A BLEDevice standing in for one on a real link. A CBPeripheral can't be
    /// built in a test, so the peripheral identity is injected instead.
    final class LinkedDevice: BLEDevice {
        private let linkID: UUID
        init(_ linkID: UUID, name: String = "TR-R-Test") {
            self.linkID = linkID
            super.init(peripheral: nil, name: name)
        }
        override var peripheralID: UUID? { linkID }
    }

    /// What `BLEFleet.didConnect` does, minus CoreBluetooth.
    private func connect(_ device: BLEDevice, to fleet: BLEFleet) {
        fleet.devices.append(device)
        device.isConnected = true
    }

    /// What `BLEFleet.didDisconnectPeripheral` does: the instance goes dead and
    /// leaves the roster. The reconnect, if any, builds a new one.
    private func drop(_ device: BLEDevice, from fleet: BLEFleet) {
        device.isConnected = false
        fleet.devices.removeAll { $0 === device }
    }

    // MARK: - Tests

    /// THE regression. Open the screen on the OC, let its flash reboot it, and
    /// the instance the screen runs on must be the rebuilt, connected one.
    func testAfterTheOcReboots_theScreenRunsOnTheRebuiltInstance() {
        let fleet = BLEFleet()
        let oc = UUID()
        let opened = LinkedDevice(oc)
        connect(opened, to: fleet)
        XCTAssertTrue(fleet.liveDevice(for: opened) === opened)

        // The reboot. Until the OC is back there is nothing live to follow,
        // and the opened instance, now disconnected, is what the screen shows.
        drop(opened, from: fleet)
        XCTAssertTrue(fleet.liveDevice(for: opened) === opened)
        XCTAssertFalse(fleet.liveDevice(for: opened).isConnected)

        let rebuilt = LinkedDevice(oc)
        connect(rebuilt, to: fleet)

        let live = fleet.liveDevice(for: opened)
        XCTAssertTrue(live === rebuilt, "The screen must follow the reconnect, not keep the dead copy")
        XCTAssertTrue(live.isConnected,
                      "The Flash button is disabled while this reads false — the reported symptom")
        XCTAssertFalse(opened.isConnected, "The opened instance never comes back")
    }

    /// The identity rows and the FC image verdict read the device too. They
    /// must come off the rebuilt instance, which carries what the OC published
    /// after the reboot, not the values frozen in the dead one.
    func testIdentityIsReadOffTheRebuiltInstance() {
        let fleet = BLEFleet()
        let oc = UUID()
        let opened = LinkedDevice(oc)
        connect(opened, to: fleet)
        opened.firmwareVersion = "oc-before"
        opened.fcFirmwareVersion = "fc-before"

        drop(opened, from: fleet)
        let rebuilt = LinkedDevice(oc)
        connect(rebuilt, to: fleet)
        rebuilt.firmwareVersion = "oc-after"
        rebuilt.fcFirmwareVersion = "fc-relayed"
        rebuilt.fcBoardRev = "v9"

        let live = fleet.liveDevice(for: opened)
        XCTAssertEqual(live.firmwareVersion, "oc-after")
        XCTAssertEqual(live.fcFirmwareVersion, "fc-relayed")
        XCTAssertEqual(live.fcBoardRev, "v9")
    }

    /// 2026-12-20, a V9 rocket update: "Rocket updated" listed both computers
    /// on the new version, but the Device card above it still read the old
    /// one. The check had read the rebuilt instance; then the phone dropped,
    /// and with nothing live the screen fell back to the instance Settings
    /// opened it with, from before the update. It must fall back to the last
    /// instance the fleet held: what the rocket last said.
    func testAfterTheLinkDropsAgain_theScreenKeepsTheLastVersionsHeard() {
        let fleet = BLEFleet()
        let oc = UUID()
        let opened = LinkedDevice(oc)
        connect(opened, to: fleet)
        opened.firmwareVersion = "oc-before"
        opened.fcFirmwareVersion = "fc-before"

        drop(opened, from: fleet)
        let rebuilt = LinkedDevice(oc)
        connect(rebuilt, to: fleet)
        rebuilt.firmwareVersion = "oc-after"
        rebuilt.fcFirmwareVersion = "fc-after"
        drop(rebuilt, from: fleet)

        let shown = fleet.liveDevice(for: opened)
        XCTAssertTrue(shown === rebuilt, "The last instance held, not the one the screen was opened on")
        XCTAssertFalse(shown.isConnected)
        XCTAssertEqual(shown.firmwareVersion, "oc-after")
        XCTAssertEqual(shown.fcFirmwareVersion, "fc-after")

        // and another rocket's last instance never stands in
        let other = LinkedDevice(UUID())
        XCTAssertTrue(fleet.liveDevice(for: other) === other)
    }

    /// The other half of the screen: the OTA session, and the "Updated
    /// successfully" result it holds, must be the same object on both sides of
    /// the swap — that is why it lives on the fleet. And it must flash through
    /// the instance the screen gates on, so the button and the flash agree.
    func testTheSessionAndItsResultCarryAcrossTheSwap() {
        let fleet = BLEFleet()
        let oc = UUID()
        let opened = LinkedDevice(oc)
        connect(opened, to: fleet)
        let session = fleet.otaSession(for: opened)
        XCTAssertTrue(session.device === opened)

        drop(opened, from: fleet)
        XCTAssertNil(session.device, "Between the drop and the reconnect there is no link")
        let rebuilt = LinkedDevice(oc)
        connect(rebuilt, to: fleet)

        let live = fleet.liveDevice(for: opened)
        XCTAssertTrue(fleet.otaSession(for: live) === session,
                      "A new session here would wipe the OC flash's result off the screen")
        XCTAssertTrue(session.device === live, "The flash goes out over the link the button reads")
    }

    /// A base station and a rocket connected together: each screen follows its
    /// own peripheral, and a dropped one is never stood in for by the other.
    func testAnotherPeripheralIsNeverPickedUp() {
        let fleet = BLEFleet()
        let bs = LinkedDevice(UUID(), name: "TR-B-Test")
        let oc = LinkedDevice(UUID())
        connect(bs, to: fleet)
        connect(oc, to: fleet)
        XCTAssertTrue(fleet.liveDevice(for: bs) === bs)
        XCTAssertTrue(fleet.liveDevice(for: oc) === oc)

        drop(oc, from: fleet)
        XCTAssertTrue(fleet.liveDevice(for: oc) === oc,
                      "Still connected, the base station must not stand in for the dropped rocket")
        XCTAssertFalse(fleet.liveDevice(for: oc).isConnected)
    }

    /// The virtual rocket has no peripheral, so there is nothing to resolve by.
    /// Its one instance lives as long as the demo; it resolves to itself.
    func testAPeripheralLessDeviceResolvesToItself() {
        let fleet = BLEFleet()
        let virtual = BLEDevice(peripheral: nil, name: "TR-B-Virtual")
        let other = BLEDevice(peripheral: nil, name: "TR-R-Test")
        connect(other, to: fleet)
        XCTAssertTrue(fleet.liveDevice(for: virtual) === virtual)
        connect(virtual, to: fleet)
        XCTAssertTrue(fleet.liveDevice(for: virtual) === virtual,
                      "Two nil identities must not match each other")
    }

    // MARK: - The Virtual Rocket hang (2026-12-04)

    // Settings > Firmware > Update firmware… froze the app at ~98 % CPU on the
    // Virtual Rocket. A device with no peripheral got a session keyed by a
    // fresh UUID, so every call made a new one and wrote it into a published
    // map. The screen's body makes that call, the write re-ran the body, and
    // the loop never ended.

    /// The same session on every call, and one per device, not one shared by
    /// all the devices that have no peripheral.
    func testAPeripheralLessDeviceKeepsOneSession() {
        let fleet = BLEFleet()
        let virtual = BLEDevice(peripheral: nil, name: "TR-B-Virtual")
        let standIn = BLEDevice(peripheral: nil, name: "TR-R-Offline")
        connect(virtual, to: fleet)

        let session = fleet.otaSession(for: virtual)
        XCTAssertTrue(fleet.otaSession(for: virtual) === session,
                      "A new session per call is the loop that hung the screen")
        XCTAssertTrue(fleet.otaSession(for: fleet.liveDevice(for: virtual)) === session,
                      "The screen asks with the instance liveDevice gives back")
        XCTAssertFalse(fleet.otaSession(for: standIn) === session,
                       "Two nil identities must not share a session")
        XCTAssertTrue(fleet.otaSessions.isEmpty,
                      "The per-peripheral map is for links that come back after a reconnect")
    }

    /// The screen's body asks for the session, so asking must never publish,
    /// for either kind of device, the first time or after.
    func testGettingASessionNeverPublishes() {
        let fleet = BLEFleet()
        let linked = LinkedDevice(UUID())
        let virtual = BLEDevice(peripheral: nil, name: "TR-B-Virtual")
        connect(linked, to: fleet)
        connect(virtual, to: fleet)

        var publishes = 0
        let watch = fleet.objectWillChange.sink { _ in publishes += 1 }
        defer { watch.cancel() }
        for _ in 0..<3 {
            _ = fleet.otaSession(for: linked)
            _ = fleet.otaSession(for: virtual)
        }
        XCTAssertEqual(publishes, 0, "A publish here re-runs the body that asked")
    }

    /// No peripheral, no radio link: a flash on the Virtual Rocket fails at
    /// OTA_BEGIN with nothing sent, rather than waiting out a timeout.
    func testAPeripheralLessSessionFailsBeforeSendingAnything() async throws {
        let fleet = BLEFleet()
        let virtual = BLEDevice(peripheral: nil, name: "TR-B-Virtual")
        connect(virtual, to: fleet)
        var sent: [UInt8] = []
        virtual.commandTap = { cmd, _ in sent.append(cmd) }

        let session = fleet.otaSession(for: virtual)
        XCTAssertNil(session.device)
        session.start(data: Data(repeating: 0, count: 600))

        let deadline = Date().addingTimeInterval(3)
        while Date() < deadline {
            if case .failed = session.state { break }
            try await Task.sleep(nanoseconds: 2_000_000)
        }
        guard case .failed(let reason, _) = session.state else {
            return XCTFail("still \(session.state) after 3 s")
        }
        // #2157, GAP-U7: once "Device disconnected before OTA_BEGIN".
        XCTAssertEqual(reason, UpdateFailureText.notConnected(.outComputer).message)
        XCTAssertTrue(sent.isEmpty, "Sent \(sent) to a device with no link")
    }
}

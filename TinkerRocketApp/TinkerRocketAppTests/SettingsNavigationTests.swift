import SwiftUI
import XCTest
@testable import TinkerRocketApp

/// Settings follows the fleet's live BLEDevice through a reconnect
/// (DashboardSheetLiveDeviceTests), and its Form picks a different layout from
/// device state: base station, board in no rocket, not read yet, rocket off,
/// flight computer not running, flight computer running. So a reconnect, or the
/// flight computer rebooting, changes the layout under a screen pushed from it, and
/// the firmware screen always meets one of them, because every flash ends in a
/// reboot. Its row sits in a different branch of the Form in each layout, and a
/// destination NavigationLink whose row moves is popped: the update would
/// vanish from under the operator at the reboot. (They are values since, and a
/// board stays on the page while its link is down.)
///
/// These host the real SettingsView, push the firmware screen, and rebuild the
/// device the way the reboot does. They are async so that the teardown which
/// releases the hosted screens runs inside a task: on iOS 26.2 (CI's runtime)
/// a main-actor object with an isolated deinit, the fleet's OTASession among
/// them, aborts the process when it is released outside one
/// (swiftlang/swift#87316).
@MainActor
final class SettingsNavigationTests: XCTestCase {

    private typealias LinkedDevice = FirmwareUpdateLiveDeviceTests.LinkedDevice

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("SettingsNavTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "SettingsNavTests-\(UUID().uuidString)"
        defaults = UserDefaults(suiteName: suiteName)
    }

    override func tearDown() async throws {
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        try? FileManager.default.removeItem(at: tempDir)
        defaults.removePersistentDomain(forName: suiteName)
    }

    /// What `BLEFleet.didConnect` does, minus CoreBluetooth.
    private func connect(_ device: BLEDevice, to fleet: BLEFleet) {
        fleet.devices.append(device)
        device.isConnected = true
    }

    /// What `BLEFleet.didDisconnectPeripheral` does.
    private func drop(_ device: BLEDevice, from fleet: BLEFleet) {
        device.isConnected = false
        fleet.devices.removeAll { $0 === device }
    }

    /// A telemetry frame; fs bit 0x10 is the FC power rail (pwr_pin_on).
    private func feed(_ device: BLEDevice, railOn: Bool, state: String = "READY") {
        device.receive("""
            {"st":"\(state)","fs":\(railOn ? 16 : 0)}
            """)
    }

    /// Board BOARD1 reports its settings and says who it is, as at every
    /// connect with its flight computer running: it is matched to its rocket
    /// then, and Settings shows the rocket's settings.
    private func report(_ device: BLEDevice) {
        device.receive(report: "config")
        device.receive(report: "config_pyro")
        device.receive(report: "config_identity", ["uid": "BOARD1"])
    }

    /// Rocket Atlas with board BOARD1 in it.
    private func makeStoreWithBoard() -> RocketProfileStore {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        store.moveBoard("BOARD1", to: store.addRocket(name: "Atlas").id)
        return store
    }

    /// Settings over BOARD1, connected, running and matched to Atlas.
    private func hostSettings(of board: BLEDevice, _ fleet: BLEFleet, _ store: RocketProfileStore,
                              _ syncer: ActiveRocketSyncer) async -> UIViewController {
        connect(board, to: fleet)
        syncer.attach(device: board, store: store)
        feed(board, railOn: true)
        report(board)
        await settle(0.1)
        XCTAssertTrue(syncer.isMatched(board))
        return await host(SettingsView(device: board)
            .environmentObject(fleet)
            .environmentObject(store)
            .environmentObject(syncer))
    }

    // MARK: - Tests

    /// A base station's flash. It reboots, and the rebuilt BLEDevice is named
    /// from the peripheral's cached name, which iOS can lose across a flash:
    /// "Unknown", so `.unknown` until the identity readback lands. Settings
    /// reads it as not a base station and swaps the base-station layout for
    /// the "not read yet" one, then back when the readback says "B".
    func testABaseStationReboot_keepsTheFirmwareScreenUp() async throws {
        let fleet = BLEFleet()
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let link = UUID()
        let opened = LinkedDevice(link, name: "TR-B-Test")
        connect(opened, to: fleet)
        XCTAssertTrue(opened.isBaseStation)

        let root = await host(SettingsView(device: opened)
            .environmentObject(fleet)
            .environmentObject(store)
            .environmentObject(ActiveRocketSyncer()))
        try await open("Base Station, Not Reported", expecting: "Firmware update", in: root)

        drop(opened, from: fleet)
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update", "Up through the drop")

        let rebuilt = LinkedDevice(link, name: "Unknown")
        connect(rebuilt, to: fleet)
        XCTAssertEqual(rebuilt.deviceType, .unknown)
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update",
                       "The rebuilt device changed Settings' layout; the screen must stay")

        rebuilt.deviceType = .baseStation   // the identity readback
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update")
    }

    /// An out-computer flash on a board in a rocket. The OC reboots and the
    /// rebuilt BLEDevice's first frame reports the flight computer's rail off,
    /// which puts the rocket-off notice over the rocket's rows, then takes it away
    /// when the rail comes on and the board has been read. (It came back with
    /// the rail; now the settings are not shown as the board's before that.)
    func testAnOutComputerReboot_keepsTheFirmwareScreenUp() async throws {
        let fleet = BLEFleet()
        let store = makeStoreWithBoard()
        let syncer = ActiveRocketSyncer()
        let link = UUID()
        let opened = LinkedDevice(link)
        let root = await hostSettings(of: opened, fleet, store, syncer)
        try await open("Rocket, Not Reported", expecting: "Firmware update", in: root)

        drop(opened, from: fleet)
        let rebuilt = LinkedDevice(link)
        connect(rebuilt, to: fleet)
        syncer.attach(device: rebuilt, store: store)   // the dashboard's part
        feed(rebuilt, railOn: false)
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update",
                       "The rail-off frame changed Settings' layout; the screen must stay")

        feed(rebuilt, railOn: true)
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update", "The board is being read again")

        report(rebuilt)
        await settle(animation)
        XCTAssertTrue(syncer.isMatched(rebuilt))
        XCTAssertEqual(pushedTitle(root), "Firmware update")
    }

    /// A flight computer flash. The out computer and the link stay up, so
    /// there is no new BLEDevice, but the FC reboots into its setup, and while
    /// the OC reports INITIALIZATION Settings locks the FC's settings
    /// (SettingsAccess) and says so over them, until the FC runs.
    func testAFlightComputerReboot_keepsTheFirmwareScreenUp() async throws {
        let fleet = BLEFleet()
        let oc = LinkedDevice(UUID())
        let syncer = ActiveRocketSyncer(), store = makeStoreWithBoard()
        let root = await hostSettings(of: oc, fleet, store, syncer)
        try await open("Rocket, Not Reported", expecting: "Firmware update", in: root)

        feed(oc, railOn: true, state: "INITIALIZATION")
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update",
                       "The FC's boot changed Settings' layout; the screen must stay")

        feed(oc, railOn: true)
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), "Firmware update")
    }

    /// Back out of the firmware screen. That releases its FirmwareCatalogSession,
    /// whose isolated deinit aborted the app on iOS 26.2 (swiftlang/swift#87316):
    /// every time the operator left the screen. The pop is dispatched, so the
    /// release happens in SwiftUI's own update outside any task, as after a
    /// Back tap.
    func testBackingOutOfTheFirmwareScreen() async throws {
        let fleet = BLEFleet()
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let bs = LinkedDevice(UUID(), name: "TR-B-Test")
        connect(bs, to: fleet)

        let root = await host(SettingsView(device: bs)
            .environmentObject(fleet)
            .environmentObject(store)
            .environmentObject(ActiveRocketSyncer()))
        try await open("Base Station, Not Reported", expecting: "Firmware update", in: root)

        let nav = try XCTUnwrap(navigation(root))
        DispatchQueue.main.async { _ = nav.popViewController(animated: true) }
        await settle(animation)
        XCTAssertNil(pushedTitle(root), "Back must land on Settings, with the app still running")
    }

    /// The calibrations are destination links, on a page pushed by value. They
    /// must still open.
    func testTheDestinationLinksStillOpen() async throws {
        let fleet = BLEFleet()
        let syncer = ActiveRocketSyncer(), store = makeStoreWithBoard()
        let root = await hostSettings(of: LinkedDevice(UUID()), fleet, store, syncer)
        // The board's four status rows (#1629), each the link to its calibration.
        try await root.open(.calibration)
        try await open("Gyro", expecting: "Gyro Calibration", in: root)
    }

    /// The six-face accelerometer calibration (#1629) opens from the
    /// Accelerometer status row, for a rocket that is connected and powered.
    func testTheAccelerometerCalibrationOpens() async throws {
        let fleet = BLEFleet()
        let syncer = ActiveRocketSyncer(), store = makeStoreWithBoard()
        let root = await hostSettings(of: LinkedDevice(UUID()), fleet, store, syncer)
        try await root.open(.calibration)
        try await open("Accelerometer", expecting: "Accelerometer Calibration", in: root)
    }

    /// The Calibration section's Magnetometer row opens its calibration. The
    /// high-g alignment has no row: the six faces store it, so Accelerometer
    /// (above) is its way in.
    func testTheMagnetometerRowOpens() async throws {
        let fleet = BLEFleet()
        let syncer = ActiveRocketSyncer(), store = makeStoreWithBoard()
        let root = await hostSettings(of: LinkedDevice(UUID()), fleet, store, syncer)
        try await root.open(.calibration)
        try await open("Magnetometer", expecting: "Mag Calibration", in: root)
    }

    // MARK: - Hosting

    private func host<V: View>(_ view: V) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        // Tall enough that every row of Settings has a cell.
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 2400)
        let controller = UIHostingController(rootView: view)
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle(animation)
        return controller
    }

    /// Long enough for a push or pop animation to finish.
    private let animation: TimeInterval = 1.5

    private func controllers(_ root: UIViewController) -> [UIViewController] {
        [root] + root.children.flatMap(controllers)
            + (root.presentedViewController.map(controllers) ?? [])
    }

    private func navigation(_ root: UIViewController) -> UINavigationController? {
        controllers(root).compactMap { $0 as? UINavigationController }.first
    }

    /// The title of the screen pushed over Settings, nil while none is.
    private func pushedTitle(_ root: UIViewController) -> String? {
        guard let nav = navigation(root), nav.viewControllers.count > 1 else { return nil }
        return nav.topViewController?.navigationItem.title ?? "(untitled)"
    }

    /// Tap the row with this label, then wait for the screen titled `title` to
    /// be pushed.
    private func open(_ row: String, expecting title: String, in root: UIViewController) async throws {
        try await root.tap(row)
        let deadline = Date().addingTimeInterval(5)
        while pushedTitle(root) != title, Date() < deadline { await settle(0.1) }
        await settle(animation)
        XCTAssertEqual(pushedTitle(root), title)
    }
}

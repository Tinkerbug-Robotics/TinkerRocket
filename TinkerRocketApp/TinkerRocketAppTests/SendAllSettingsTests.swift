//
//  SendAllSettingsTests.swift
//  TinkerRocketAppTests
//
//  Send All Settings to Board appears only when it has a job (user,
//  2026-12-05: "can we only have it appear when needed?"): beside settings
//  the connected board doesn't report back, once the app knows what the board
//  holds. What the board can't take at the moment goes out when it can. A
//  board that reports everything needs no push: it is sent what its rocket
//  owns, and read for the rest.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class SendAllSettingsTests: XCTestCase {

    private static let sendAll = "Send All Settings to Board"
    /// How the line beside it starts. (It read "Can't verify: <names>. …".)
    private static let unreported = "This board doesn't report them: "

    private var tempDir: URL!
    private var suiteName: String!
    private var defaults: UserDefaults!
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUpWithError() throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        tempDir = FileManager.default.temporaryDirectory
            .appendingPathComponent("SendAllSettingsTests-\(UUID().uuidString)", isDirectory: true)
        suiteName = "SendAllSettingsTests-\(UUID().uuidString)"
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

    // MARK: - Tests

    func testARocketThatReportsEverythingHasNoSendAll() async throws {
        let c = await connect(cameraKeys: Self.flightComputersCamera)
        XCTAssertEqual(c.syncer.unreportedGroups, [], "this rocket reports every setting")

        let shown = labels(await host(RocketSyncSection(device: c.device), c))
        XCTAssertFalse(shown.isEmpty, "the section drew nothing at all: \(shown)")
        XCTAssertFalse(shown.contains(Self.sendAll), "nothing to send: \(shown)")
        XCTAssertFalse(shown.contains { $0.hasPrefix(Self.unreported) }, "\(shown)")
    }

    func testASettingTheAppCantCheckBringsSendAllBesideIt() async throws {
        let c = await connect(cameraKeys: "")   // an out computer that predates "camsrc"
        XCTAssertEqual(c.syncer.unreportedGroups, ["Camera"])

        let root = await host(RocketSyncSection(device: c.device), c)
        let shown = labels(root)
        XCTAssertTrue(shown.contains(Self.unreported + "Camera"), "\(shown)")
        let button = try XCTUnwrap(elements(root.view).first { $0.accessibilityLabel == Self.sendAll },
                                   "no Send All beside the setting it can't check: \(shown)")

        c.device.tapAnswersWrites = false
        var sent: [UInt8] = []
        c.device.commandTap = { command, _ in sent.append(command) }
        XCTAssertTrue(button.accessibilityActivate(), "Send All did not take the tap")
        await settle()
        XCTAssertEqual(sent.compactMap { ConfigGroup.ofCommand[$0] }, ConfigGroup.allCases)
        XCTAssertEqual(c.syncer.syncState, .sending(ConfigGroup.allCases), "the whole set is on its way to the board")
    }

    /// The board may yet report the setting, and its own would be overwritten
    /// unread.
    func testBeforeTheFlightComputerHasAnsweredThereIsNoSendAll() async throws {
        let c = await connect(cameraKeys: "", power: .off)
        XCTAssertEqual(c.syncer.syncState, .waitingForPower([]))

        let shown = labels(await host(RocketSyncSection(device: c.device), c))
        XCTAssertTrue(shown.contains(Self.unreported + "Camera"), "\(shown)")
        XCTAssertFalse(shown.contains(Self.sendAll), "\(shown)")
    }

    /// The flight computer has answered and is off now: everything is owed, and
    /// goes out once it runs.
    func testSendAllWithTheFlightComputerOffIsForItsNextStart() async throws {
        let c = await connect(cameraKeys: "")
        c.device.receive(BoardPower.off.rawValue)
        let root = await host(RocketSyncSection(device: c.device), c)
        let button = try XCTUnwrap(elements(root.view).first { $0.accessibilityLabel == Self.sendAll },
                                   "\(labels(root))")
        c.device.tapAnswersWrites = false
        var sent: [UInt8] = []
        c.device.commandTap = { command, _ in sent.append(command) }
        XCTAssertTrue(button.accessibilityActivate(), "Send All did not take the tap")
        await settle()
        XCTAssertEqual(c.syncer.syncState, .waitingForPower(ConfigGroup.allCases))
        XCTAssertEqual(sent.compactMap { ConfigGroup.ofCommand[$0] }, [])

        c.device.receive(BoardPower.on.rawValue)
        await settle()
        XCTAssertEqual(sent.compactMap { ConfigGroup.ofCommand[$0] }, ConfigGroup.allCases)
    }

    // MARK: - Setup

    private struct Connected {
        let store: RocketProfileStore
        let syncer: ActiveRocketSyncer
        let device: BLEDevice
    }

    /// `config_pyro`'s camera keys from a current pair: the flight computer's
    /// own camera type, so the camera is verified.
    private static let flightComputersCamera = #","camt":1,"camsrc":"fc","camfnv":true"#

    /// Board "boardA" connected in rocket Atlas, its flight computer running
    /// unless `power` says otherwise, after the connect-time frames: every
    /// group reported except, with `cameraKeys` empty, the camera (as
    /// CameraReadbackProvenanceTests feeds them).
    private func connect(cameraKeys: String, power: BoardPower = .on) async -> Connected {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = store.addRocket(name: "Atlas")
        store.edit(atlas.id) { $0.cameraType = 1 }
        store.moveBoard("boardA", to: atlas.id)
        store.delivered([.camera], to: "boardA")

        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        device.receive(power.rawValue)
        let source = power == .on ? #""src":"fc","fnv":true"# : #""src":"oc""#
        for frame in [
            #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":1,"irate":0}"#,
            #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,"# + source + cameraKeys + "}",
            #"{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R","fw":"test"}"#,
            #"{"type":"config_servo","sb2":0,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0}"#,
            #"{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":600.0,"gkp":0.80,"gkd":1.50,"glw":0}"#,
            #"{"type":"config_roll","n":0,"wp":[]}"#,
        ] {
            device.receive(frame)
        }
        await settle()
        return Connected(store: store, syncer: syncer, device: device)
    }

    // MARK: - Helpers

    private func host<V: View>(_ view: V, _ c: Connected) async -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 844)
        let controller = UIHostingController(rootView: List { view }
            .environmentObject(c.store)
            .environmentObject(c.syncer))
        w.rootViewController = controller
        w.makeKeyAndVisible()
        window = w
        await settle()
        return controller
    }

    private func labels(_ root: UIViewController) -> [String] {
        elements(root.view).compactMap(\.accessibilityLabel)
    }

    private func elements(_ element: Any) -> [NSObject] {
        guard let o = element as? NSObject else { return [] }
        let children = (o.accessibilityElements ?? []) + ((o as? UIView)?.subviews ?? [])
        return (o.isAccessibilityElement ? [o] : []) + children.flatMap(elements)
    }

    private func settle(_ seconds: TimeInterval = 0.25) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}

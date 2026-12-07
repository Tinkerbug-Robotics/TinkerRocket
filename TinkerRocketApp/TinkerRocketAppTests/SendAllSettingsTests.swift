//
//  SendAllSettingsTests.swift
//  TinkerRocketAppTests
//
//  Send All Settings to Rocket appears only when it has a job (user,
//  2026-12-05: "can we only have it appear when needed?"): beside settings
//  the connected rocket doesn't report back, and only while the flight
//  computer is up to take them. A rocket that reports everything needs no
//  push: its settings are read on connect and edits go as they are made.
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class SendAllSettingsTests: XCTestCase {

    private static let sendAll = "Send All Settings to Rocket"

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

        let shown = labels(await host(RocketSyncSection(), c))
        XCTAssertFalse(shown.isEmpty, "the section drew nothing at all: \(shown)")
        XCTAssertFalse(shown.contains(Self.sendAll), "nothing to send: \(shown)")
        XCTAssertFalse(shown.contains { $0.hasPrefix("Can't verify") }, "\(shown)")
    }

    func testASettingTheAppCantCheckBringsSendAllBesideIt() async throws {
        let c = await connect(cameraKeys: "")   // an out computer that predates "camsrc"
        XCTAssertEqual(c.syncer.unreportedGroups, ["Camera"])

        let root = await host(RocketSyncSection(), c)
        let shown = labels(root)
        XCTAssertTrue(shown.contains { $0.hasPrefix("Can't verify: Camera.") }, "\(shown)")
        let button = try XCTUnwrap(elements(root.view).first { $0.accessibilityLabel == Self.sendAll },
                                   "no Send All beside the setting it can't check: \(shown)")

        XCTAssertTrue(button.accessibilityActivate(), "Send All did not take the tap")
        XCTAssertEqual(c.syncer.syncState, .syncing, "the whole set is on its way to the board")
    }

    func testWithTheFlightComputerDownThereIsNoSendAll() async throws {
        let c = await connect(cameraKeys: "")
        XCTAssertEqual(c.syncer.unreportedGroups, ["Camera"])

        let shown = labels(await host(RocketSyncSection(flightComputerUp: false), c))
        XCTAssertTrue(shown.contains { $0.hasPrefix("Can't verify: Camera.") }, "still says what it can't check: \(shown)")
        XCTAssertFalse(shown.contains(Self.sendAll), "nothing on the board to take it: \(shown)")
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

    /// Board "boardA" connected in rocket Atlas, after the connect-time
    /// frames: every group reported except, with `cameraKeys` empty, the
    /// camera (as CameraReadbackProvenanceTests feeds them).
    private func connect(cameraKeys: String) async -> Connected {
        let store = RocketProfileStore(directory: tempDir, defaults: defaults)
        let atlas = store.add(name: "Atlas")
        store.update(atlas.id) { $0.lastUsedUnitID = "boardA"; $0.cameraType = 1 }
        store.setActive(atlas.id)

        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.isConnected = true
        let syncer = ActiveRocketSyncer()
        syncer.attach(device: device, store: store)
        for frame in [
            #"{"type":"config","sb1":0,"shz":333,"smn":1000,"smx":2000,"kp":0.1200,"ki":0.0100,"kd":0.0000,"pmn":-20.0,"pmx":20.0,"sen":true,"gs":true,"ac":false,"rdly":0,"rcap":60.0,"kpang":2.00,"iwind":200.0,"ge":false,"camt":1,"irate":0}"#,
            #"{"type":"config_pyro","p1e":false,"p1m":0,"p1v":1.0,"p2e":false,"p2m":0,"p2v":100.0,"p3e":false,"p3m":0,"p3v":0.0,"p4e":false,"p4m":0,"p4v":0.0,"src":"fc","fnv":true"# + cameraKeys + "}",
            #"{"type":"config_identity","uid":"boardA","un":"Atlas","nid":5,"rid":1,"dt":"R","fw":"test"}"#,
            #"{"type":"config_servo","sb2":0,"sb3":0,"sb4":0,"fmn":-60.00,"fmx":60.00,"faz":[0.0,90.0,180.0,270.0],"frv":0,"frrv":0}"#,
            #"{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}"#,
            #"{"type":"config_roll","n":0,"wp":[]}"#,
        ] {
            device.parseTelemetryData(frame.data(using: .utf8))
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

    private func settle(_ seconds: TimeInterval = 0.5) async {
        try? await Task.sleep(nanoseconds: UInt64(seconds * 1_000_000_000))
    }
}

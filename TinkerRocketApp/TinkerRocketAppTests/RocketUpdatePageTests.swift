//
//  RocketUpdatePageTests.swift
//  TinkerRocketAppTests
//
//  "Update the board" on the firmware page. It is the board that is updated:
//  its rocket can have another one, which is not
//  (docs/plans/rockets-and-devices.md). Android twin: RocketUpdateCardTest.kt.
//  Hosted, and async for the teardown (iOS 26.2, see SettingsNavigationTests).
//

import SwiftUI
import XCTest
@testable import TinkerRocketApp

@MainActor
final class RocketUpdatePageTests: XCTestCase {

    private let oldOC = "0ld00000-v10+20261201-0900", oldFC = "0ld00000-v10+20261201-0901"
    private let newOC = "c0ffee12-v10+20261211-1200", newFC = "c0ffee12-v10+20261211-1201"

    private var board: BLEDevice!
    private var rocket: RocketUpdateSessionFlowTests.FakeRocket!
    private var window: UIWindow?
    private var automationWas: Int32?

    override func setUp() async throws {
        automationWas = try XCTUnwrap(AccessibilityAutomation.get(), "no accessibility automation setting")
        AccessibilityAutomation.set(1)
        rocket = RocketUpdateSessionFlowTests.FakeRocket(oc: oldOC, fc: oldFC)
        board = BLEDevice(peripheral: nil, name: "TR-R-Test")
        board.isConnected = true
        board.receive(BoardPower.on.rawValue)
        runs(oldOC, oldFC)
    }

    override func tearDown() async throws {
        window?.rootViewController?.presentedViewController?.dismiss(animated: false)
        window?.isHidden = true
        window = nil
        if let was = automationWas { AccessibilityAutomation.set(was) }
        automationWas = nil
        board = nil
        rocket = nil
    }

    func testItIsTheBoardThatIsUpdated() async throws {
        let session = session()
        let page = host(session, pick: try picked())
        try await waits(for: "Update the board", on: page)
        XCTAssertTrue(page.labels.contains("Matches this board"), "\(page.labels)")
        try await page.tap("Update board")
        let question = try await page.alert()
        XCTAssertEqual(question.title, "Update the board?")
        try await question.press("Update")
        try await waits(for: "Board updated", on: page)
        XCTAssertEqual(session.phase, .done(RocketUpdateTarget(ocVersion: newOC, fcVersion: newFC)))
    }

    /// By the board's revision, which the firmware it runs names here.
    func testAReleaseIsForTheBoardOrNot() async throws {
        let page = host(session(), release: RocketReleaseSession(
            repository: FirmwareRepository(fetch: { [published = Self.published] in published[$0] }), cache: nil))
        for (oc, fc, text) in [
            (newOC, newFC, "This board already runs this pair, so this is a re-flash, not an update."),
            ("0ld00000-v9+1", "0ld00000-v9+2", "This release has no firmware for this board. Use files instead."),
            ("0ld00000", "0ld00000", "This board hasn't reported its revision, so the release's pair can't be chosen."
                                     + " Use files instead."),
        ] {
            runs(oc, fc)
            try await waits(for: "Check for a published release…", on: page)
            try await page.tap("Check for a published release…")
            try await waits(for: text, on: page)
            try await page.tap("Cancel")
        }
    }

    /// Until then the board is sent no settings.
    func testARunThatStoppedCanBeDiscarded() async throws {
        board.receive(report: "config_identity", ["uid": "PAGETEST"])
        let updates = RocketUpdateStore.shared, pair = try XCTUnwrap(picked().pair)
        defer { updates.clear(unitID: "PAGETEST") }
        XCTAssertTrue(updates.begin(unitID: "PAGETEST", target: pair.target, oc: pair.oc, fc: pair.fc))
        let page = host(session(store: updates))
        try await waits(for: "Update not finished", on: page)
        try await page.tap("Discard")
        let question = try await page.alert()
        XCTAssertEqual(question.message, "Settings are sent to the board again. Its two computers may still be on"
                       + " different firmware: don't fly it until they match.")
        try await question.press("Discard")
        XCTAssertNil(updates.record(for: "PAGETEST"))
    }

    // MARK: - Setup

    private func runs(_ oc: String, _ fc: String) {
        board.firmwareVersion = oc
        board.fcFirmwareVersion = fc
    }

    /// The new pair, from a .trfw.
    private func picked() throws -> RocketUpdatePick {
        let package = WireFixtures.root.deletingLastPathComponent()
            .appendingPathComponent("app_behavior/rocket_package/ok.trfw")
        let pick = RocketUpdatePick()
        pick.loadPackage(try Data(contentsOf: package), name: "mantis.trfw", device: board)
        return pick
    }

    /// The production waits, at 1/200 of their time.
    private func session(store: RocketUpdateStore? = nil) -> RocketUpdateSession {
        let ota = OTASession(linkLookup: { [weak self] in self?.rocket?.link })
        let session = RocketUpdateSession(ota: ota, store: store ?? RocketUpdateStore(directory: nil),
                                          linkLookup: { [weak self] in self?.rocket?.link })
        ota.timeScale = 1.0 / 200.0
        session.timeScale = 1.0 / 200.0
        return session
    }

    private func host(_ session: RocketUpdateSession, pick: RocketUpdatePick? = nil,
                      release: RocketReleaseSession? = nil) -> UIViewController {
        let scene = UIApplication.shared.connectedScenes.compactMap { $0 as? UIWindowScene }.first
        let w = scene.map { UIWindow(windowScene: $0) } ?? UIWindow()
        w.frame = CGRect(x: 0, y: 0, width: 390, height: 1200)
        let page = UIHostingController(rootView: ScrollView {
            RocketUpdateSection(device: board, session: session, ota: OTASession(linkLookup: { nil }),
                                pick: pick ?? RocketUpdatePick(), choosePair: {},
                                release: release ?? RocketReleaseSession())
        })
        w.rootViewController = page
        w.makeKeyAndVisible()
        window = w
        return page
    }

    private func waits(for text: String, on page: UIViewController) async throws {
        for _ in 0..<100 where !page.labels.contains(text) { try await Task.sleep(nanoseconds: 50_000_000) }
        XCTAssertTrue(page.labels.contains(text), "\(page.labels)")
    }

    /// The release list and the manifest of the new pair, for a V10 board, by
    /// their URLs.
    private static let published: [String: Data] = {
        func image(_ file: String, _ project: String, _ version: String) -> String {
            """
            {"file":"\(file)","project":"\(project)","version":"\(version)","chip_id":9,"chip":"ESP32-S3",\
            "size":300,"sha256":"\(String(repeating: "0", count: 64))","board":"v10"}
            """
        }
        let list = """
            [{"tag_name":"fw-v1.4.0","prerelease":false,"assets":[\
            {"name":"manifest.json","browser_download_url":"https://x.test/m.json"}]}]
            """
        let manifest = """
            {"manifest_version":1,"tag":"fw-v1.4.0","images":[\
            \(image("oc.bin", "out_computer", "c0ffee12-v10+20261211-1200")),\
            \(image("fc.bin", "flight_computer", "c0ffee12-v10+20261211-1201"))],\
            "bundles":[{"product":"tinker-mantis","board":"v10","oc":"oc.bin","fc":"fc.bin"}]}
            """
        return [FirmwareReleaseLocator.releasesURL: Data(list.utf8), "https://x.test/m.json": Data(manifest.utf8)]
    }()
}

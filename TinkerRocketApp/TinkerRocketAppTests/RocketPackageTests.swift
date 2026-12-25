import XCTest
@testable import TinkerRocketApp

/// A rocket's two images as one thing: the release manifest's `bundles` list
/// and the .trfw file (docs/plans/rocket-firmware-bundle.md, Phase 2).
/// Android twin: RocketPackageTest.kt. The .trfw cases are the shared table
/// tests_cpp/fixtures/app_behavior/rocket_package.json.
final class RocketPackageTests: XCTestCase {

    // MARK: - The manifest's bundles

    private let images = [
        "{\"file\":\"oc9.bin\",\"project\":\"out_computer\",\"version\":\"abc12345-v9+1\",\"chip_id\":9,\"chip\":\"ESP32-S3\",\"size\":100,\"sha256\":\"\(String(repeating: "a", count: 64))\",\"board\":\"v9\"}",
        "{\"file\":\"fc9.bin\",\"project\":\"flight_computer\",\"version\":\"abc12345-v9+2\",\"chip_id\":18,\"chip\":\"ESP32-P4\",\"size\":100,\"sha256\":\"\(String(repeating: "b", count: 64))\",\"board\":\"v9\"}",
        "{\"file\":\"ocm2.bin\",\"project\":\"out_computer\",\"version\":\"abc12345-m2+1\",\"chip_id\":9,\"chip\":\"ESP32-S3\",\"size\":100,\"sha256\":\"\(String(repeating: "c", count: 64))\",\"board\":\"m2\"}",
        "{\"file\":\"fcm2.bin\",\"project\":\"flight_computer\",\"version\":\"abc12345-m2+2\",\"chip_id\":9,\"chip\":\"ESP32-S3\",\"size\":100,\"sha256\":\"\(String(repeating: "d", count: 64))\",\"board\":\"m2\"}",
        "{\"file\":\"fcold.bin\",\"project\":\"flight_computer\",\"version\":\"0ld00000-v9+2\",\"chip_id\":18,\"chip\":\"ESP32-P4\",\"size\":100,\"sha256\":\"\(String(repeating: "e", count: 64))\",\"board\":\"v9\"}",
    ]

    private func manifest(bundles: String?) -> FirmwareManifest? {
        let b = bundles.map { ",\"bundles\":\($0)" } ?? ""
        return FirmwareManifest.parse(
            "{\"manifest_version\":1,\"tag\":\"fw-v1.4.0\",\"images\":[\(images.joined(separator: ","))]\(b)}")
    }

    private func entry(_ product: String, _ board: String, _ oc: String, _ fc: String) -> String {
        "{\"product\":\"\(product)\",\"board\":\"\(board)\",\"oc\":\"\(oc)\",\"fc\":\"\(fc)\"}"
    }

    func testAManifestWithoutBundlesHasNone() throws {
        XCTAssertEqual(try XCTUnwrap(manifest(bundles: nil)).bundles, [])
    }

    func testABundleResolvesToItsTwoImages() throws {
        let m = try XCTUnwrap(manifest(bundles: "[\(entry("tinker-mantis", "V9", "oc9.bin", "fc9.bin"))]"))
        XCTAssertEqual(m.bundles.count, 1)
        let b = m.bundles[0]
        XCTAssertEqual(b.board, "v9", "lowercased, as image boards are")
        XCTAssertEqual(b.oc.file, "oc9.bin")
        XCTAssertEqual(b.fc.sha256, String(repeating: "b", count: 64))
    }

    func testABundleThatCannotBeTrustedIsDropped() throws {
        let m = try XCTUnwrap(manifest(bundles: "[" + [
            entry("tinker-mantis", "v9", "oc9.bin", "missing.bin"),   // not in images
            entry("tinker-mantis", "v9", "fc9.bin", "oc9.bin"),       // sides swapped
            entry("tinker-mantis", "v9", "oc9.bin", "fcold.bin"),     // two commits
            "{\"product\":\"tinker-mantis\",\"oc\":\"oc9.bin\",\"fc\":\"fc9.bin\"}",  // no board
            entry("tinker-beetle", "m2", "ocm2.bin", "fcm2.bin"),     // the good one
        ].joined(separator: ",") + "]"))
        XCTAssertEqual(m.bundles.map(\.board), ["m2"])
    }

    func testThePairIsLookedUpByTheOutComputersBoard() throws {
        let m = try XCTUnwrap(manifest(bundles: "[" + [
            entry("tinker-mantis", "v9", "oc9.bin", "fc9.bin"),
            entry("tinker-beetle", "m2", "ocm2.bin", "fcm2.bin"),
        ].joined(separator: ",") + "]"))
        XCTAssertEqual(FirmwareCatalog.bundle(m, ocBoard: "v9", edition: .dev)?.oc.file, "oc9.bin")
        XCTAssertEqual(FirmwareCatalog.bundle(m, ocBoard: " M2 ", edition: .dev)?.fc.file, "fcm2.bin")
        XCTAssertNil(FirmwareCatalog.bundle(m, ocBoard: "v10", edition: .dev),
                     "no pair for this board")
        XCTAssertNil(FirmwareCatalog.bundle(m, ocBoard: nil, edition: .dev),
                     "an unknown board is not guessed at")
        // The store edition offers the Beetle's firmware only.
        XCTAssertNil(FirmwareCatalog.bundle(m, ocBoard: "v9", edition: .store))
        XCTAssertNotNil(FirmwareCatalog.bundle(m, ocBoard: "m2", edition: .store))
    }

    // MARK: - The .trfw file (shared cases)

    private var fixtures: URL {
        URL(fileURLWithPath: #filePath)
            .deletingLastPathComponent()   // TinkerRocketAppTests
            .deletingLastPathComponent()   // TinkerRocketApp
            .deletingLastPathComponent()   // repo root
            .appendingPathComponent("tests_cpp/fixtures/app_behavior")
    }

    func testTheSharedCases() throws {
        let table = try JSONSerialization.jsonObject(
            with: Data(contentsOf: fixtures.appendingPathComponent("rocket_package.json")))
            as? [String: Any]
        let cases = try XCTUnwrap(table?["cases"] as? [[String: Any]])
        XCTAssertGreaterThanOrEqual(cases.count, 10)
        for c in cases {
            let file = try XCTUnwrap(c["file"] as? String)
            let data = try Data(contentsOf: fixtures.appendingPathComponent("rocket_package/\(file)"))
            let got = RocketPackage.read(data)
            if let ok = c["ok"] as? [String: Any] {
                guard case .success(let p) = got else {
                    XCTFail("\(file): expected a package, got \(got)"); continue
                }
                XCTAssertEqual(p.tag, ok["tag"] as? String, file)
                XCTAssertEqual(p.bundle.product, ok["product"] as? String, file)
                XCTAssertEqual(p.bundle.board, ok["board"] as? String, file)
                XCTAssertEqual(EspImage.parse(p.oc)?.version, ok["oc_version"] as? String, file)
                XCTAssertEqual(EspImage.parse(p.fc)?.version, ok["fc_version"] as? String, file)
                XCTAssertEqual(p.oc.count, ok["oc_size"] as? Int, file)
                XCTAssertEqual(p.fc.count, ok["fc_size"] as? Int, file)
            } else {
                let want = try XCTUnwrap(c["error"] as? String, file)
                guard case .failure(let why) = got else {
                    XCTFail("\(file): expected \(want), got a package"); continue
                }
                XCTAssertEqual(why.rawValue, want, file)
            }
        }
    }

    /// A good package's images pair the same way as two picked files.
    func testAPackagesImagesPairLikeTwoPickedFiles() throws {
        let data = try Data(contentsOf: fixtures.appendingPathComponent("rocket_package/v11.trfw"))
        guard case .success(let p) = RocketPackage.read(data) else { return XCTFail("not read") }
        XCTAssertTrue(RocketPackage.looksLikePackage(data))
        let images = [p.fc, p.oc].map(EspImage.parse)
        XCTAssertEqual(RocketUpdatePlan.pair(projects: images.map { $0?.projectName },
                                             versions: images.map { $0?.version }),
                       .pair(oc: 1, fc: 0))
    }

    func testARawImageIsNotTakenForAPackage() throws {
        let data = try Data(contentsOf: fixtures.appendingPathComponent("rocket_package/not_a_zip.trfw"))
        XCTAssertFalse(RocketPackage.looksLikePackage(data))
    }

    // MARK: - Opened from another app, and picked on the card

    private func copyToTemp(_ fixture: String, as name: String) throws -> URL {
        let dir = FileManager.default.temporaryDirectory
            .appendingPathComponent("trfw-\(UUID().uuidString)")
        try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
        addTeardownBlock { try? FileManager.default.removeItem(at: dir) }
        let url = dir.appendingPathComponent(name)
        try FileManager.default.copyItem(
            at: fixtures.appendingPathComponent("rocket_package/\(fixture)"), to: url)
        return url
    }

    @MainActor
    func testAnOpenedFileWaitsForTheFirmwareScreen() throws {
        let inbox = RocketPackageInbox()
        inbox.receive(try copyToTemp("ok.trfw", as: "mantis.trfw"))
        XCTAssertEqual(inbox.pending?.name, "mantis.trfw")
        XCTAssertEqual(inbox.notice, "Firmware for a Tinker-Mantis V10 (local-c0ffee12) is ready. Connect to the board"
                       + " and tap Update firmware in its Settings to install it.")
        XCTAssertNotNil(inbox.take())
        XCTAssertNil(inbox.take(), "handed over once")

        inbox.receive(try copyToTemp("damaged.trfw", as: "bad.trfw"))
        XCTAssertNil(inbox.pending)
        XCTAssertEqual(inbox.notice, RocketPackage.Failure.damaged.message)

        inbox.notice = nil
        inbox.receive(try copyToTemp("ok.trfw", as: "not-firmware.pdf"))
        XCTAssertNil(inbox.pending, "only .trfw files are taken")
        XCTAssertNil(inbox.notice)
    }

    @MainActor
    func testAPackageOnTheCardIsCheckedLikeTwoFiles() throws {
        let device = BLEDevice(peripheral: nil, name: "TR-R-Test")
        device.firmwareVersion = "0ld00000-v10+20261201-0900"
        device.fcFirmwareVersion = "0ld00000-v10+20261201-0901"
        let pick = RocketUpdatePick()
        let data = try Data(contentsOf: fixtures.appendingPathComponent("rocket_package/ok.trfw"))

        pick.loadPackage(data, name: "mantis.trfw", device: device)
        let pair = try XCTUnwrap(pick.pair, pick.error ?? "")
        XCTAssertEqual(pair.source, "mantis.trfw (local-c0ffee12)")
        XCTAssertEqual(pair.target, RocketUpdateTarget(ocVersion: "c0ffee12-v10+20261211-1200",
                                                       fcVersion: "c0ffee12-v10+20261211-1201"))

        let bad = try Data(contentsOf: fixtures.appendingPathComponent("rocket_package/compressed.trfw"))
        pick.loadPackage(bad, name: "zipped.trfw", device: device)
        XCTAssertNil(pick.pair)
        XCTAssertEqual(pick.error, RocketPackage.Failure.compressed.message)

        // A release's pair goes through the same checks.
        pick.adopt(releaseTag: "fw-v1.4.0", oc: pair.oc, fc: pair.fc, device: device)
        XCTAssertEqual(pick.pair?.source, "Release fw-v1.4.0")
    }

    func testEveryFailureHasAMessage() {
        for f in [RocketPackage.Failure.notPackage, .compressed, .noManifest, .notOneBundle,
                  .missingImage, .damaged] {
            XCTAssertFalse(f.message.isEmpty)
        }
    }
}

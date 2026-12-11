import CryptoKit
import XCTest
@testable import TinkerRocketApp

/// The published release's pair for a rocket (docs/plans/rocket-firmware-bundle.md,
/// Phase 2). Android twin: RocketReleaseSessionTest.kt.
@MainActor
final class RocketReleaseSessionTests: XCTestCase {

    private let ocBytes = Data((0..<300).map { UInt8($0 % 251) })
    private let fcBytes = Data((0..<400).map { UInt8(($0 * 3) % 251) })
    private let ocVersion = "abc12345-v10+20261211-1000"
    private let fcVersion = "abc12345-v10+20261211-1001"

    private nonisolated func sha(_ d: Data) -> String {
        SHA256.hash(data: d).map { String(format: "%02x", $0) }.joined()
    }

    private var listing: String {
        "[{\"tag_name\":\"fw-v1.4.0\",\"prerelease\":false,\"assets\":["
        + "{\"name\":\"manifest.json\",\"browser_download_url\":\"https://x.test/m.json\"},"
        + "{\"name\":\"oc.bin\",\"browser_download_url\":\"https://x.test/oc.bin\"},"
        + "{\"name\":\"fc.bin\",\"browser_download_url\":\"https://x.test/fc.bin\"}]}]"
    }

    private func manifest(bundleBoard: String = "v10") -> String {
        func img(_ file: String, _ project: String, _ version: String, _ d: Data) -> String {
            "{\"file\":\"\(file)\",\"project\":\"\(project)\",\"version\":\"\(version)\","
            + "\"chip_id\":9,\"chip\":\"ESP32-S3\",\"size\":\(d.count),\"sha256\":\"\(sha(d))\","
            + "\"board\":\"v10\"}"
        }
        return "{\"manifest_version\":1,\"tag\":\"fw-v1.4.0\",\"images\":["
            + img("oc.bin", "out_computer", ocVersion, ocBytes) + ","
            + img("fc.bin", "flight_computer", fcVersion, fcBytes) + "],"
            + "\"bundles\":[{\"product\":\"tinker-mantis\",\"board\":\"\(bundleBoard)\","
            + "\"oc\":\"oc.bin\",\"fc\":\"fc.bin\"}]}"
    }

    private func tmpDir() -> URL {
        let u = FileManager.default.temporaryDirectory
            .appendingPathComponent("rocketrel-\(UUID().uuidString)")
        try? FileManager.default.createDirectory(at: u, withIntermediateDirectories: true)
        addTeardownBlock { try? FileManager.default.removeItem(at: u) }
        return u
    }

    /// A session whose network answers from `table` (nil = unreachable) and
    /// which keeps downloads in `cache`.
    private func session(_ table: [String: Data?], cache: FirmwareCache?) -> RocketReleaseSession {
        RocketReleaseSession(
            repository: FirmwareRepository(fetch: { table[$0] ?? nil },
                                           sha256: { self.sha($0) }),
            cache: cache)
    }

    private func online(manifest m: String? = nil, fc: Data? = nil) -> [String: Data?] {
        [FirmwareReleaseLocator.releasesURL: Data(listing.utf8),
         "https://x.test/m.json": Data((m ?? manifest()).utf8),
         "https://x.test/oc.bin": ocBytes,
         "https://x.test/fc.bin": fc ?? fcBytes]
    }

    private func settle(_ s: RocketReleaseSession) async throws {
        for _ in 0..<400 {
            switch s.state {
            case .checking, .downloading: try await Task.sleep(nanoseconds: 5_000_000)
            default: return
            }
        }
        XCTFail("never settled")
    }

    // MARK: - Finding the pair

    func testThePairForThisRocketsBoardIsOffered() async throws {
        let s = session(online(), cache: nil)
        s.check(ocBoard: "v10", runningOC: "old-v10+1", runningFC: "old-v10+2")
        try await settle(s)
        guard case .ready(let rel, let bundle, let boardKnown, let offline, _, let running) = s.state
        else { return XCTFail("\(s.state)") }
        XCTAssertEqual(rel.tag, "fw-v1.4.0")
        XCTAssertEqual(bundle?.oc.version, ocVersion)
        XCTAssertEqual(bundle?.fc.version, fcVersion)
        XCTAssertTrue(boardKnown)
        XCTAssertFalse(offline)
        XCTAssertFalse(running)
    }

    func testTheBoardComesFromTheRunningVersionWhenNotProvisioned() async throws {
        let s = session(online(), cache: nil)
        s.check(ocBoard: nil, runningOC: ocVersion, runningFC: fcVersion)
        try await settle(s)
        guard case .ready(_, let bundle, _, _, _, let running) = s.state
        else { return XCTFail("\(s.state)") }
        XCTAssertNotNil(bundle)
        XCTAssertTrue(running, "both computers already run the pair")
    }

    func testNoPairForThisBoard_andAnUnknownBoard_saySo() async throws {
        let s = session(online(), cache: nil)
        s.check(ocBoard: "m2", runningOC: "x-m2+1", runningFC: "")
        try await settle(s)
        guard case .ready(_, let none, let known, _, _, _) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertNil(none)
        XCTAssertTrue(known)

        s.check(ocBoard: nil, runningOC: "unknown", runningFC: "")
        try await settle(s)
        guard case .ready(_, let none2, let known2, _, _, _) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertNil(none2)
        XCTAssertFalse(known2)
    }

    func testOfflineTheSavedCatalogIsUsed_andWithNothingSavedItSaysSo() async throws {
        let cache = FirmwareCache(directory: tmpDir(), sha256: { self.sha($0) })
        let first = session(online(), cache: cache)
        first.check(ocBoard: "v10", runningOC: "", runningFC: "")
        try await settle(first)

        let s = session([:], cache: cache)
        s.check(ocBoard: "v10", runningOC: "", runningFC: "")
        try await settle(s)
        guard case .ready(_, let bundle, _, let offline, _, _) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertNotNil(bundle, "the bundles list survives in the saved manifest")
        XCTAssertTrue(offline)

        let empty = session([:], cache: nil)
        empty.check(ocBoard: "v10", runningOC: "", runningFC: "")
        try await settle(empty)
        guard case .failed(let why) = empty.state else { return XCTFail("\(empty.state)") }
        XCTAssertTrue(why.contains("Could not reach"), why)
    }

    // MARK: - Getting the bytes

    private func ready(_ s: RocketReleaseSession) async throws -> FirmwareBundle {
        s.check(ocBoard: "v10", runningOC: "", runningFC: "")
        try await settle(s)
        guard case .ready(_, let b?, _, _, _, _) = s.state else {
            XCTFail("\(s.state)"); throw CancellationError()
        }
        return b
    }

    func testBothImagesAreDownloadedAndProven() async throws {
        let s = session(online(), cache: nil)
        let b = try await ready(s)
        s.download(b)
        try await settle(s)
        guard case .downloaded(let rel, let got, let oc, let fc) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertEqual(rel.tag, "fw-v1.4.0")
        XCTAssertEqual(got, b)
        XCTAssertEqual(oc, ocBytes)
        XCTAssertEqual(fc, fcBytes)
    }

    func testADamagedDownloadGivesNoBytes() async throws {
        var bad = fcBytes
        bad[10] ^= 0xFF
        let s = session(online(fc: bad), cache: nil)
        let b = try await ready(s)
        s.download(b)
        try await settle(s)
        guard case .failed(let why) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertTrue(why.contains("does not match"), why)
    }

    func testKeptForOfflineUse_thenFlashedWithNoNetwork() async throws {
        let dir = tmpDir()
        let cache = FirmwareCache(directory: dir, sha256: { self.sha($0) })
        // Something from an older release, which keeping this one ages out.
        let stale = FirmwareImage(file: "old.bin", project: "out_computer", version: "old",
                                  chipId: 9, chip: "", sizeBytes: 3, sha256: sha(Data([1, 2, 3])),
                                  board: "v10", idfVersion: "", buildDate: "")
        cache.putImage(stale, Data([1, 2, 3]))

        let s = session(online(), cache: cache)
        let b = try await ready(s)
        s.download(b, keepOnly: true)
        try await settle(s)
        guard case .kept(_, _, let held) = s.state else { return XCTFail("\(s.state)") }
        XCTAssertEqual(held, Int64(ocBytes.count + fcBytes.count))
        XCTAssertNil(cache.image(stale), "a superseded image ages out")

        // At the field: no signal, and both images still come back proven.
        let field = session([:], cache: cache)
        let b2 = try await ready(field)
        field.download(b2)
        try await settle(field)
        guard case .downloaded(_, _, let oc, let fc) = field.state else { return XCTFail("\(field.state)") }
        XCTAssertEqual(oc, ocBytes)
        XCTAssertEqual(fc, fcBytes)
    }
}

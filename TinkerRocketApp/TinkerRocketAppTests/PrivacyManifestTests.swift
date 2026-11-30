import Foundation
import XCTest

/// What App Store Connect checks on upload (docs/app-editions.md, "Before the
/// first store upload"): the privacy manifest ships in the app and names a
/// reason for every required-reason API the source calls, the export key is
/// set, and the app is iPhone only.
///
/// The source scan reads the app's Swift files via #filePath, as WireFixtures
/// does. A new use of an API in a category the manifest does not declare fails
/// here; so does a declared category the source no longer uses.
final class PrivacyManifestTests: XCTestCase {

    /// Apple's required-reason API categories, each with the names that put a
    /// file in it. `attributesOfItem` is listed with the file timestamps because
    /// its answer carries the dates even when the app reads only the size.
    private static let categories: [(category: String, patterns: [String])] = [
        ("NSPrivacyAccessedAPICategoryUserDefaults",
         [#"\bUserDefaults\b"#, #"@AppStorage\b"#]),
        ("NSPrivacyAccessedAPICategoryFileTimestamp",
         [#"\bcreationDate\b"#, #"\bmodificationDate\b"#, #"\bfileModificationDate\b"#,
          #"\bcontentModificationDateKey\b"#, #"\bcreationDateKey\b"#, #"\battributesOfItem\b"#,
          #"\bgetattrlist(bulk|at)?\b"#, #"\bf?l?stat(at)?\("#]),
        ("NSPrivacyAccessedAPICategorySystemBootTime",
         [#"\bsystemUptime\b"#, #"\bmach_absolute_time\b"#]),
        ("NSPrivacyAccessedAPICategoryDiskSpace",
         [#"\bvolume(Available|Total)Capacity"#, #"\bsystemFreeSize\b"#, #"\bsystemSize\b"#,
          #"\battributesOfFileSystem\b"#, #"\bstatv?fs\("#]),
        ("NSPrivacyAccessedAPICategoryActiveKeyboards",
         [#"\bactiveInputModes\b"#]),
    ]

    private static let appSources: URL = {
        // …/TinkerRocketApp/TinkerRocketAppTests/PrivacyManifestTests.swift → …/TinkerRocketApp/TinkerRocketApp
        var url = URL(fileURLWithPath: #filePath)
        url.deleteLastPathComponent()   // PrivacyManifestTests.swift
        url.deleteLastPathComponent()   // TinkerRocketAppTests
        return url.appendingPathComponent("TinkerRocketApp", isDirectory: true)
    }()

    /// The manifest as built into the app (the tests are hosted, so Bundle.main is the app).
    private func manifest() throws -> [String: Any] {
        let url = try XCTUnwrap(Bundle.main.url(forResource: "PrivacyInfo", withExtension: "xcprivacy"),
                                "PrivacyInfo.xcprivacy is not in the app bundle")
        let plist = try PropertyListSerialization.propertyList(from: Data(contentsOf: url), format: nil)
        return try XCTUnwrap(plist as? [String: Any])
    }

    private func declaredReasons() throws -> [String: [String]] {
        let types = try XCTUnwrap(manifest()["NSPrivacyAccessedAPITypes"] as? [[String: Any]])
        var out: [String: [String]] = [:]
        for t in types {
            let category = try XCTUnwrap(t["NSPrivacyAccessedAPIType"] as? String)
            out[category] = try XCTUnwrap(t["NSPrivacyAccessedAPITypeReasons"] as? [String])
        }
        return out
    }

    /// Every Swift file under the app's source folder, comments removed.
    private func sourceFiles() throws -> [(name: String, code: String)] {
        let walker = try XCTUnwrap(FileManager.default.enumerator(at: Self.appSources,
                                                                  includingPropertiesForKeys: nil))
        var files: [(String, String)] = []
        for case let url as URL in walker where url.pathExtension == "swift" {
            var text = try String(contentsOf: url, encoding: .utf8)
            text = text.replacingOccurrences(of: #"/\*[\s\S]*?\*/"#, with: " ", options: .regularExpression)
            text = text.replacingOccurrences(of: #"//[^\n]*"#, with: " ", options: .regularExpression)
            files.append((url.lastPathComponent, text))
        }
        return files
    }

    func testTheManifestShipsAndSaysNoTrackingAndNoCollection() throws {
        let m = try manifest()
        XCTAssertEqual(m["NSPrivacyTracking"] as? Bool, false)
        XCTAssertEqual((m["NSPrivacyTrackingDomains"] as? [String])?.count, 0)
        XCTAssertEqual((m["NSPrivacyCollectedDataTypes"] as? [Any])?.count, 0)
    }

    func testEveryDeclaredCategoryHasAReason() throws {
        for (category, reasons) in try declaredReasons() {
            XCTAssertFalse(reasons.isEmpty, "\(category) has no reason")
        }
    }

    func testTheManifestDeclaresExactlyTheCategoriesTheSourceUses() throws {
        let files = try sourceFiles()
        XCTAssertGreaterThan(files.count, 50, "the source scan found too few files: \(Self.appSources.path)")
        let declared = try declaredReasons()
        for (category, patterns) in Self.categories {
            let users = files.filter { file in
                patterns.contains { file.code.range(of: $0, options: .regularExpression) != nil }
            }.map(\.name)
            if users.isEmpty {
                XCTAssertNil(declared[category], "\(category) is declared but no source file uses it")
            } else {
                XCTAssertNotNil(declared[category],
                                "\(category) is used by \(users.sorted()) but the manifest gives no reason")
            }
        }
        let known = Set(Self.categories.map(\.category))
        for category in declared.keys {
            XCTAssertTrue(known.contains(category), "unknown category \(category)")
        }
    }

    func testTheAppSaysItUsesNoNonExemptEncryption() {
        // SHA-256 (firmware checks) and the system's HTTPS and Bluetooth are all
        // exempt, so App Store Connect asks no export question on upload.
        XCTAssertEqual(Bundle.main.object(forInfoDictionaryKey: "ITSAppUsesNonExemptEncryption") as? Bool, false)
    }

    func testTheAppIsIPhoneOnly() {
        XCTAssertEqual(Bundle.main.object(forInfoDictionaryKey: "UIDeviceFamily") as? [Int], [1])
    }
}

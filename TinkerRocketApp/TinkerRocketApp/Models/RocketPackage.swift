//
//  RocketPackage.swift
//  TinkerRocketApp
//
//  A .trfw file: one rocket's two firmware images in one file, to AirDrop or
//  email (docs/plans/rocket-firmware-bundle.md). Written by
//  tinkerrocket-idf/tools/make_trfw.py. Android twin: RocketPackage.kt in
//  core/protocol. Both read the shared cases in
//  tests_cpp/fixtures/app_behavior/rocket_package.json.
//
//  The file is a zip with no compression holding manifest.json (the release
//  manifest's schema, with exactly one bundle) and the two images it names.
//  No compression is what lets a hundred lines read it without a zip
//  library; the manifest's size and SHA-256 for each image catch anything
//  this reader, or the copy that brought the file, got wrong.
//

import CryptoKit
import Foundation

nonisolated enum RocketPackage {

    static let fileExtension = "trfw"
    /// The exported type in Info.plist.
    static let typeIdentifier = "com.tinkerbug.tinkerrocket.trfw"

    struct Contents: Equatable {
        let tag: String
        let bundle: FirmwareBundle
        let oc: Data
        let fc: Data
    }

    /// Why a file is not a package the app can use. The raw values are the
    /// shared case table's.
    enum Failure: String, Error, Equatable {
        case notPackage = "not_package"
        case compressed = "compressed"
        case noManifest = "no_manifest"
        case notOneBundle = "not_one_bundle"
        case missingImage = "missing_image"
        case damaged = "damaged"

        var message: String {
            switch self {
            case .notPackage:
                return "This is not a rocket firmware file (.trfw), or it was cut short on the way."
            case .compressed:
                return "This file was compressed after it was made, and the app reads only the file "
                    + "make_trfw.py writes. Send the original .trfw."
            case .noManifest:
                return "This file has no firmware list this app can read. It may need a newer app."
            case .notOneBundle:
                return "This file does not hold exactly one rocket's firmware."
            case .missingImage:
                return "An image this file lists is not in it."
            case .damaged:
                return "An image in this file does not match its checksum: the file is damaged. "
                    + "Get a fresh copy."
            }
        }
    }

    /// A zip starts with a local file header. Used to tell a package from a
    /// raw image when a single file is picked.
    static func looksLikePackage(_ data: Data) -> Bool {
        data.count >= 4 && data.prefix(4) == Data([0x50, 0x4B, 0x03, 0x04])
    }

    static func read(_ data: Data) -> Result<Contents, Failure> {
        let entries: [String: Data]
        switch StoredZip.entries(data) {
        case .success(let e): entries = e
        case .failure(let f): return .failure(f)
        }
        guard let raw = entries["manifest.json"],
              let manifest = FirmwareManifest.parse(raw) else { return .failure(.noManifest) }
        // Counted as written, too: a second entry the parser dropped as
        // untrustworthy still makes this not one rocket's file.
        let listed = ((try? JSONSerialization.jsonObject(with: raw)) as? [String: Any])?["bundles"]
            as? [Any]
        guard listed?.count == 1, manifest.bundles.count == 1,
              let bundle = manifest.bundles.first else { return .failure(.notOneBundle) }
        guard let oc = entries[bundle.oc.file], let fc = entries[bundle.fc.file] else {
            return .failure(.missingImage)
        }
        for (bytes, image) in [(oc, bundle.oc), (fc, bundle.fc)] {
            guard Int64(bytes.count) == image.sizeBytes,
                  sha256(bytes) == image.sha256 else { return .failure(.damaged) }
        }
        return .success(Contents(tag: manifest.tag, bundle: bundle, oc: oc, fc: fc))
    }

    private static func sha256(_ d: Data) -> String {
        SHA256.hash(data: d).map { String(format: "%02x", $0) }.joined()
    }
}

/// The entries of a zip whose every entry is stored (method 0), read through
/// the central directory, which gives each entry's size even when its local
/// header defers it to a data descriptor. Zip64 is not read: a package is two
/// images of a few megabytes.
nonisolated enum StoredZip {

    static func entries(_ d: Data) -> Result<[String: Data], RocketPackage.Failure> {
        let b = [UInt8](d)
        func u16(_ o: Int) -> Int? {
            o >= 0 && o + 2 <= b.count ? Int(b[o]) | Int(b[o + 1]) << 8 : nil
        }
        func u32(_ o: Int) -> Int? {
            guard let lo = u16(o), let hi = u16(o + 2) else { return nil }
            return lo | hi << 16
        }
        // The end-of-central-directory record: 22 bytes plus a comment of up
        // to 65,535, so it is searched for from the end.
        var eocd: Int?
        var i = b.count - 22
        while i >= 0 && i >= b.count - 22 - 0xFFFF {
            if u32(i) == 0x0605_4B50 { eocd = i; break }
            i -= 1
        }
        guard let e = eocd, let count = u16(e + 10), let cdOffset = u32(e + 16),
              cdOffset != 0xFFFF_FFFF else { return .failure(.notPackage) }

        var out: [String: Data] = [:]
        var p = cdOffset
        for _ in 0..<count {
            guard u32(p) == 0x0201_4B50, let method = u16(p + 10),
                  let compressed = u32(p + 20), let size = u32(p + 24),
                  let nameLen = u16(p + 28), let extraLen = u16(p + 30),
                  let commentLen = u16(p + 32), let local = u32(p + 42),
                  p + 46 + nameLen <= b.count
            else { return .failure(.notPackage) }
            let name = String(decoding: b[(p + 46)..<(p + 46 + nameLen)], as: UTF8.self)
            p += 46 + nameLen + extraLen + commentLen
            // A directory entry holds nothing.
            if name.hasSuffix("/") { continue }
            guard method == 0, compressed == size else { return .failure(.compressed) }
            guard u32(local) == 0x0403_4B50, let lName = u16(local + 26),
                  let lExtra = u16(local + 28) else { return .failure(.notPackage) }
            let start = local + 30 + lName + lExtra
            guard start + size <= b.count else { return .failure(.notPackage) }
            out[name] = Data(b[start..<(start + size)])
        }
        return .success(out)
    }
}

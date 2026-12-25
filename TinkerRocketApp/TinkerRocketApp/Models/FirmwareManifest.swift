//
//  FirmwareManifest.swift
//  TinkerRocketApp
//
//  The firmware manifest published beside the images on an `fw-v*` release
//  (#773 step 4; the release itself is #773 step 3). Port of core/protocol
//  FirmwareManifest.kt — keep the two in step.
//
//  Written by `tinkerrocket-idf/tools/image_info.py`, which builds it by
//  READING each image's esp_app_desc_t rather than from the build matrix that
//  produced it. So every field here is the image's own account of itself, and
//  the app can check a downloaded file against it byte for byte.
//

import Foundation

nonisolated struct FirmwareImage: Equatable {
    let file: String
    let project: String
    let version: String
    let chipId: Int
    let chip: String
    let sizeBytes: Int64
    let sha256: String
    /// Board revision the image asserts, or nil when the build carries none.
    let board: String?
    let idfVersion: String
    let buildDate: String

    /// A human line for a catalog row: what it is and when it was built.
    var summary: String {
        var s = project
        if let b = board { s += " · \(b)" }
        s += " · \(chip)"
        if !buildDate.isEmpty { s += " · \(buildDate)" }
        return s
    }
}

/// One rocket's two images, to be updated together
/// (docs/plans/rocket-firmware-bundle.md). `board` is the out computer's
/// board, the one a pair is looked up by; the flight computer image may be
/// another board's (a Tinker-Mantis V11 flies the V10 image).
nonisolated struct FirmwareBundle: Equatable {
    let product: String
    let board: String
    let oc: FirmwareImage
    let fc: FirmwareImage
}

nonisolated struct FirmwareManifest: Equatable {
    let manifestVersion: Int
    let tag: String
    let images: [FirmwareImage]
    /// The rocket pairs, from the manifest's `bundles` list; empty for a
    /// manifest written before there were any. An extra key, not a new
    /// manifest version: an app that does not know it reads the rest.
    var bundles: [FirmwareBundle] = []

    /// The version this app understands. A newer manifest is refused rather
    /// than half-read: a field it does not know could be the one that says an
    /// image is unsafe for this unit.
    static let supportedVersion = 1

    /// Parse a manifest, or nil if it is not one we can act on.
    ///
    /// Deliberately strict about the things that decide whether a file may be
    /// flashed — an image with no project, no sha or no size is dropped rather
    /// than shown, because a catalog row the app cannot verify is worse than a
    /// missing one.
    static func parse(_ data: Data) -> FirmwareManifest? {
        guard let root = (try? JSONSerialization.jsonObject(with: data)) as? [String: Any],
              let version = num(root["manifest_version"]).map({ Int($0) }),
              version == supportedVersion,
              let tag = str(root["tag"]),
              let rawImages = root["images"] as? [[String: Any]]
        else { return nil }

        let images: [FirmwareImage] = rawImages.compactMap { o in
            guard let file = str(o["file"]),
                  let project = str(o["project"]),
                  let sha = str(o["sha256"])?.lowercased(), sha.count == 64,
                  let size = num(o["size"]), size > 0
            else { return nil }
            return FirmwareImage(
                file: file,
                project: project,
                version: str(o["version"]) ?? "",
                chipId: num(o["chip_id"]).map { Int($0) } ?? -1,
                chip: str(o["chip"]) ?? "",
                sizeBytes: size,
                sha256: sha,
                board: str(o["board"])?.lowercased(),
                idfVersion: str(o["idf_version"]) ?? "",
                buildDate: str(o["build_date"]) ?? ""
            )
        }
        guard !images.isEmpty else { return nil }
        let rawBundles = root["bundles"] as? [[String: Any]] ?? []
        return FirmwareManifest(manifestVersion: version, tag: tag, images: images,
                                bundles: rawBundles.compactMap { bundle($0, images) })
    }

    /// A bundle entry resolved against the manifest's images, or nil when it
    /// cannot be trusted as a pair: a file the manifest does not list (so has
    /// no size or SHA-256 to check), the wrong project on either side, or two
    /// commits. Dropped rather than shown, as an image with no SHA is.
    private static func bundle(_ o: [String: Any], _ images: [FirmwareImage]) -> FirmwareBundle? {
        guard let product = str(o["product"]),
              let board = str(o["board"])?.lowercased(),
              let ocFile = str(o["oc"]), let fcFile = str(o["fc"]),
              let oc = images.first(where: { $0.file == ocFile }),
              let fc = images.first(where: { $0.file == fcFile }),
              oc.project == EspImage.projectOC, fc.project == EspImage.projectFC,
              let ocCommit = RocketUpdatePlan.commit(of: oc.version),
              ocCommit == RocketUpdatePlan.commit(of: fc.version)
        else { return nil }
        return FirmwareBundle(product: product, board: board, oc: oc, fc: fc)
    }

    static func parse(_ text: String) -> FirmwareManifest? { parse(Data(text.utf8)) }

    private static func str(_ v: Any?) -> String? {
        guard let s = v as? String, !s.isEmpty else { return nil }
        return s
    }
    private static func num(_ v: Any?) -> Int64? {
        if let n = v as? NSNumber { return n.int64Value }
        if let s = v as? String, let d = Double(s) { return Int64(d) }
        return nil
    }
}

/// Which images in a manifest belong on the unit in front of you.
///
/// The hard filter is `project`, exactly as in `EspImage.check` — it is the
/// only field that separates a base station from an out computer, both
/// ESP32-S3 with byte-identical app slots.
///
/// For a rocket's computers, board is a RANKING, not a filter:
///   1. an image whose board matches what this board says it is
///   2. an image with no board suffix at all, which applies everywhere
///   3. everything else for the same project
///
/// A non-matching board is offered LAST rather than hidden, because hiding it
/// would leave an operator with a board provisioned wrongly, or not at all,
/// unable to flash anything — and the flash button still refuses a wrong
/// project, which is the case that actually matters.
///
/// For a base station, board IS a filter (2026-12-24). A release holds two
/// base-station images, the Tinker-Base V1's (`v4`) and V2's (`v5`), and
/// neither is for any other base station. Every base station built since
/// 2026-09-10 names its board in its version, and refuses another board's
/// image itself (TR_OTA_Receiver), so a list of the others offers only flashes
/// that fail. One that names no board is older than that check: it would take
/// a wrong image, and the wrong image would then refuse the right one.
///
/// The store edition supports the Beetle only: it never offers another
/// board's flight or out computer image (AppFeatures.offersFirmware), so a
/// customer cannot flash a Mantis build.
nonisolated enum FirmwareCatalog {

    static func forUnit(_ manifest: FirmwareManifest,
                        expectedProject: String,
                        provisionedBoard: String? = nil,
                        edition: AppEdition = .current) -> [FirmwareImage] {
        let want = provisionedBoard?
            .trimmingCharacters(in: .whitespaces).lowercased()
            .nilIfEmptyManifest
        func rank(_ i: FirmwareImage) -> Int {
            if let w = want, i.board == w { return 0 }
            if i.board == nil { return 1 }
            return 2
        }
        return manifest.images
            .filter { $0.project == expectedProject }
            .filter { AppFeatures.offersFirmware($0, edition: edition) }
            .filter { $0.project != EspImage.projectBS || $0.board == nil || $0.board == want }
            .sorted { a, b in
                let (ra, rb) = (rank(a), rank(b))
                if ra != rb { return ra < rb }
                if (a.board ?? "") != (b.board ?? "") { return (a.board ?? "") < (b.board ?? "") }
                return a.file < b.file
            }
    }

    /// The single image to offer by default, or nil when this manifest holds
    /// nothing that can be recommended for this unit.
    ///
    /// Nil rather than a guess in BOTH of the cases where a guess would be
    /// one: when the board is known and no image matches it, and — the one the
    /// bench found — when the board is NOT known and every candidate is
    /// board-specific.
    ///
    /// That second case used to return the first candidate, which after the
    /// board-agnostic sort means whichever board sorts first alphabetically.
    /// On a real V9 out computer against fw-v0.1.0 that recommended the
    /// ROCKET-COMPUTER-MINI image, `m1` beating `v8` and `v9` on nothing but
    /// spelling, with a tick beside it (#773, 2026-09-10). Boards provisioned
    /// before #773 step 2 report no revision at all, so this is the ordinary
    /// state of existing hardware, not an edge case.
    ///
    /// An unsuffixed image IS still recommended to an unknown board: a project
    /// that ships exactly one build applies everywhere by construction.
    ///
    /// For a rocket's computers the full list is always still there — refusing
    /// to guess is not the same as refusing to show.
    static func best(_ manifest: FirmwareManifest,
                     expectedProject: String,
                     provisionedBoard: String? = nil,
                     edition: AppEdition = .current) -> FirmwareImage? {
        let want = provisionedBoard?
            .trimmingCharacters(in: .whitespaces).lowercased()
            .nilIfEmptyManifest
        let candidates = forUnit(manifest, expectedProject: expectedProject,
                                 provisionedBoard: want, edition: edition)
        guard let head = candidates.first else { return nil }
        // head.board == nil means the sort found a universal image and put it
        // first, which is a legitimate recommendation either way.
        guard let w = want else { return head.board == nil ? head : nil }
        return (head.board == w || head.board == nil) ? head : nil
    }
}

nonisolated extension FirmwareCatalog {
    /// Why `forUnit` found nothing in this release, for the operator.
    ///
    /// A base station can find nothing in a release that does carry
    /// base-station images: they are other boards'. It is told that, and where
    /// its own image is, rather than that the release has none.
    static func nothingFor(_ manifest: FirmwareManifest, tag: String,
                           expectedProject: String, board: String?) -> String {
        guard expectedProject == EspImage.projectBS,
              manifest.images.contains(where: { $0.project == expectedProject })
        else { return "Release \(tag) carries no \(expectedProject) image." }
        guard let b = board?.trimmingCharacters(in: .whitespaces).lowercased()
            .nilIfEmptyManifest else {
            return "This base station hasn't reported its board revision, so the app can't "
                + "tell which image in release \(tag) fits it. If its firmware version isn't "
                + "shown yet, wait for it and check again. Otherwise choose its .bin by hand."
        }
        return "Release \(tag) has no image for this base station (board \(b)). If it is a "
            + "model that is no longer sold, its image is in a fw-legacy release on GitHub: "
            + "download the .bin there, then choose it by hand."
    }

    /// The rocket pair for an out computer on `ocBoard`, or nil.
    ///
    /// Nil when the board is not known, rather than a guess: a pair is two
    /// images for one board, and offering another board's would be offering
    /// a rocket the wrong flight computer. The store edition offers a pair
    /// only when it offers both of its images (AppFeatures.offersFirmware).
    static func bundle(_ manifest: FirmwareManifest, ocBoard: String?,
                       edition: AppEdition = .current) -> FirmwareBundle? {
        guard let want = ocBoard?.trimmingCharacters(in: .whitespaces).lowercased()
            .nilIfEmptyManifest else { return nil }
        return manifest.bundles.first {
            $0.board == want
                && AppFeatures.offersFirmware($0.oc, edition: edition)
                && AppFeatures.offersFirmware($0.fc, edition: edition)
        }
    }
}

nonisolated private extension String {
    var nilIfEmptyManifest: String? { isEmpty ? nil : self }
}

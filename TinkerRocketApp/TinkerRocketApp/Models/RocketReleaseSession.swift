//
//  RocketReleaseSession.swift
//  TinkerRocketApp
//
//  The published release's pair for the rocket in front of you: find it,
//  get both images' bytes, or keep them on the phone for a field with no
//  signal (docs/plans/rocket-firmware-bundle.md, Phase 2). Android twin:
//  RocketReleaseSession.kt in core/session.
//
//  FirmwareCatalogSession does the same for one image, and this follows its
//  rules: a cached catalog when GitHub cannot be reached, bytes proven
//  against the manifest before they are handed back, and no guessing at a
//  board that is not known. It ends at .downloaded; the rocket update card
//  puts the bytes through the same checks as two files picked by hand.
//

import Combine
import Foundation

@MainActor
final class RocketReleaseSession: ObservableObject {

    nonisolated deinit {}

    enum State: Equatable {
        case idle
        case checking
        /// A release was found. `bundle` is the pair for this rocket, or nil:
        /// `boardKnown` then says whether that is because the release has no
        /// pair for this board or because the board is not known. `held` is
        /// the SHAs already on the phone. `alreadyRunning`: both computers
        /// run the pair's versions now.
        case ready(release: FirmwareRelease, bundle: FirmwareBundle?, boardKnown: Bool,
                   offline: Bool, held: Set<String>, alreadyRunning: Bool)
        /// Fetching image `index` of 2, to flash or to keep.
        case downloading(image: FirmwareImage, index: Int, keepOnly: Bool)
        /// Both images, matched against the manifest. Terminal.
        case downloaded(release: FirmwareRelease, bundle: FirmwareBundle, oc: Data, fc: Data)
        /// Both images are on the phone for offline use. Terminal.
        case kept(release: FirmwareRelease, bundle: FirmwareBundle, bytesHeld: Int64)
        case failed(reason: String)
    }

    @Published private(set) var state: State = .idle

    private let repository: FirmwareRepository
    private let cache: FirmwareCache?
    private var task: Task<Void, Never>?
    private var release: FirmwareRelease?
    private var manifest: FirmwareManifest?

    init(repository: FirmwareRepository = FirmwareRepository(
            fetch: FirmwareRepository.urlSessionFetch),
         cache: FirmwareCache? = FirmwareCache(directory: FirmwareCache.defaultDirectory())) {
        self.repository = repository
        self.cache = cache
    }

    /// Look for the pair for an out computer on `ocBoard` (its provisioned
    /// board), falling back to the board its running version names.
    func check(ocBoard: String?, runningOC: String, runningFC: String) {
        task?.cancel()
        state = .checking
        task = Task { [repository, cache] in
            let fetched = await repository.latestManifest()
            if Task.isCancelled { return }
            let offline = fetched == nil
            var found: (FirmwareRelease, FirmwareManifest)?
            if let f = fetched {
                cache?.putCatalog(f)
                found = (f.release, f.manifest)
            } else {
                found = cache?.catalog()
            }
            guard let (rel, m) = found else {
                state = .failed(reason: "Could not reach the firmware releases, and nothing has "
                    + "been downloaded on this phone yet. Check the connection, or fetch a "
                    + "release before leaving for the field.")
                return
            }
            release = rel
            manifest = m
            let trimmed = ocBoard?.trimmingCharacters(in: .whitespaces)
            let board = (trimmed?.isEmpty == false ? trimmed : nil)
                ?? EspImage.boardSuffix(of: runningOC)
            let bundle = FirmwareCatalog.bundle(m, ocBoard: board)
            state = .ready(release: rel, bundle: bundle, boardKnown: board != nil,
                           offline: offline, held: cache?.heldShas() ?? [],
                           alreadyRunning: bundle.map {
                               $0.oc.version == runningOC && $0.fc.version == runningFC
                           } ?? false)
        }
    }

    /// Both images' bytes, from the phone when it holds them, else from the
    /// release. `keepOnly` stores them and ends at .kept instead.
    func download(_ bundle: FirmwareBundle, keepOnly: Bool = false) {
        guard let rel = release else {
            state = .failed(reason: "No release selected. Check for a release first.")
            return
        }
        if keepOnly && cache == nil {
            state = .failed(reason: "This device has nowhere to keep downloads.")
            return
        }
        task?.cancel()
        // At once, so the card leaves the release view while the phone's copy
        // is read and checked.
        state = .downloading(image: bundle.oc, index: 1, keepOnly: keepOnly)
        let keep = Set((manifest?.images ?? [bundle.oc, bundle.fc]).map(\.sha256))
        task = Task { [repository, cache] in
            var got: [Data] = []
            for (i, image) in [bundle.oc, bundle.fc].enumerated() {
                if Task.isCancelled { return }
                // Re-hashed on the way out, so not a shortcut past the check.
                if let held = cache?.image(image) { got.append(held); continue }
                state = .downloading(image: image, index: i + 1, keepOnly: keepOnly)
                switch await repository.download(release: rel, image: image) {
                case .ok(let bytes):
                    cache?.putImage(image, bytes)
                    got.append(bytes)
                case .unreachable(let why):
                    state = .failed(reason: "Download did not finish: \(why)")
                    return
                case .corrupt(let why):
                    state = .failed(reason: "Downloaded image does not match the release: \(why)")
                    return
                }
            }
            if Task.isCancelled { return }
            if keepOnly, let store = cache {
                // Superseded releases age out; every image of this one stays,
                // whichever device it is for.
                store.prune(keep: keep)
                state = .kept(release: rel, bundle: bundle, bytesHeld: store.bytesHeld())
            } else {
                state = .downloaded(release: rel, bundle: bundle, oc: got[0], fc: got[1])
            }
        }
    }

    func reset() {
        task?.cancel()
        task = nil
        release = nil
        manifest = nil
        state = .idle
    }
}

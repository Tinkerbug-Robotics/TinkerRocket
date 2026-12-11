//
//  RocketUpdateStore.swift
//  TinkerRocketApp
//
//  The whole-rocket updates this phone has started and not yet seen finish,
//  one per board (its hardware id), kept on disk with both images. Android
//  twin: core/session RocketUpdateStore.kt.
//
//  Why on disk: a run stops partway when the app is closed, the phone walks
//  out of range or a step fails. The rocket is then left with one computer on
//  the new build and one on the old, a pair that must not fly. Keeping the
//  run's target and its two images means the next connection can offer
//  "Finish update" with nothing to pick again, at a field with no signal, and
//  that the settings hold (RocketUpdatePlan.holdsSettings) survives a restart
//  of the app.
//
//  Layout: <directory>/<unitID>/record.json, oc.bin, fc.bin. The images are
//  re-hashed against the record before they are handed back.
//

import Combine
import CryptoKit
import Foundation

@MainActor
final class RocketUpdateStore: ObservableObject {

    // The swiftlang/swift#87316 workaround the other main-actor stores carry:
    // nothing to do at deinit, and an isolated one aborts in tests.
    nonisolated deinit {}

    struct Record: Codable, Equatable {
        let unitID: String
        let target: RocketUpdateTarget
        let ocSha256: String
        let fcSha256: String
        let startedAt: Date
    }

    static let shared = RocketUpdateStore(directory: RocketUpdateStore.defaultDirectory())

    /// Started and not seen finished, by hardware id.
    @Published private(set) var records: [String: Record] = [:]
    /// Hardware ids with a run in progress on this phone right now.
    @Published private(set) var running: Set<String> = []

    /// nil keeps everything in memory (tests).
    private let directory: URL?
    private var memoryImages: [String: (oc: Data, fc: Data)] = [:]

    init(directory: URL?) {
        self.directory = directory
        load()
    }

    static func defaultDirectory() -> URL {
        let base = FileManager.default
            .urls(for: .applicationSupportDirectory, in: .userDomainMask).first!
        var url = base.appendingPathComponent("RocketUpdates")
        try? FileManager.default.createDirectory(at: url, withIntermediateDirectories: true)
        var values = URLResourceValues()
        values.isExcludedFromBackup = true
        try? url.setResourceValues(values)
        return url
    }

    // MARK: - Reading

    func record(for unitID: String) -> Record? { records[unitID] }

    /// The run's two images, or nil when they are gone or no longer match the
    /// record (a damaged file is never flashed).
    func images(for unitID: String) -> (oc: Data, fc: Data)? {
        guard let rec = records[unitID] else { return nil }
        let pair: (oc: Data, fc: Data)
        if let dir = unitDirectory(unitID) {
            guard let oc = try? Data(contentsOf: dir.appendingPathComponent("oc.bin")),
                  let fc = try? Data(contentsOf: dir.appendingPathComponent("fc.bin"))
            else { return nil }
            pair = (oc, fc)
        } else {
            guard let held = memoryImages[unitID] else { return nil }
            pair = held
        }
        guard Self.sha256(pair.oc) == rec.ocSha256, Self.sha256(pair.fc) == rec.fcSha256 else {
            return nil
        }
        return pair
    }

    /// Whether the app must send this board no settings now
    /// (RocketUpdatePlan.holdsSettings, with this phone's runs filled in).
    func holdsSettings(unitID: String, runningOC: String, runningFC: String) -> Bool {
        guard !unitID.isEmpty else { return false }
        return RocketUpdatePlan.holdsSettings(pending: records[unitID]?.target,
                                              runActive: running.contains(unitID),
                                              runningOC: runningOC,
                                              runningFC: runningFC)
    }

    // MARK: - Writing

    /// Record a run before its first byte goes out, so a run that dies at any
    /// point after this is one the app knows to finish.
    @discardableResult
    func begin(unitID: String, target: RocketUpdateTarget, oc: Data, fc: Data) -> Bool {
        let rec = Record(unitID: unitID, target: target,
                         ocSha256: Self.sha256(oc), fcSha256: Self.sha256(fc),
                         startedAt: Date())
        if let dir = unitDirectory(unitID) {
            do {
                try FileManager.default.createDirectory(at: dir, withIntermediateDirectories: true)
                try oc.write(to: dir.appendingPathComponent("oc.bin"), options: .atomic)
                try fc.write(to: dir.appendingPathComponent("fc.bin"), options: .atomic)
                let json = try JSONEncoder().encode(rec)
                try json.write(to: dir.appendingPathComponent("record.json"), options: .atomic)
            } catch {
                return false
            }
        } else {
            memoryImages[unitID] = (oc, fc)
        }
        records[unitID] = rec
        return true
    }

    /// The run finished, or the user discarded it.
    func clear(unitID: String) {
        records[unitID] = nil
        memoryImages[unitID] = nil
        if let dir = unitDirectory(unitID) {
            try? FileManager.default.removeItem(at: dir)
        }
    }

    func setRunning(_ unitID: String, _ on: Bool) {
        if on { running.insert(unitID) } else { running.remove(unitID) }
    }

    // MARK: - Disk

    /// A hardware id is short hex; anything else is stripped rather than
    /// trusted as a path component.
    private func unitDirectory(_ unitID: String) -> URL? {
        guard let directory else { return nil }
        let safe = unitID.filter { $0.isLetter || $0.isNumber }
        guard !safe.isEmpty else { return nil }
        return directory.appendingPathComponent(safe)
    }

    private func load() {
        guard let directory,
              let entries = try? FileManager.default.contentsOfDirectory(
                at: directory, includingPropertiesForKeys: nil) else { return }
        for dir in entries {
            guard let data = try? Data(contentsOf: dir.appendingPathComponent("record.json")),
                  let rec = try? JSONDecoder().decode(Record.self, from: data) else { continue }
            records[rec.unitID] = rec
        }
    }

    nonisolated static func sha256(_ data: Data) -> String {
        Data(SHA256.hash(data: data)).map { String(format: "%02x", $0) }.joined()
    }
}

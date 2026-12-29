//
//  OwnerCodeStore.swift
//  TinkerRocketApp
//
//  The owner codes on this phone (docs/plans/2157-owner-code.md): the user's
//  own, the ones from before "New Code", and those that somebody shared. They
//  are in the Keychain, which iOS copies to a new phone; what the app knows of
//  each board's owner is not secret and is in the defaults. Android twin:
//  OwnerCodeStore.kt.
//

import Combine
import Foundation
import Security

/// A code on this phone, with the key made from it.
nonisolated struct OwnerEntry: Codable, Equatable, Identifiable {
    enum Kind: String, Codable { case own, shared }

    let code: String
    let key: OwnerKey
    var kind: Kind
    var from: String?
    var added: Date
    /// "Just Today": gone after it.
    var until: Date?

    var id: String { key.id }
    var label: String { key.scanLabel.hex }

    init(code: String, kind: Kind, from: String? = nil, added: Date, until: Date? = nil) {
        self.code = code
        self.key = OwnerKey(code: code)
        self.kind = kind
        self.from = from
        self.added = added
        self.until = until
    }
}

nonisolated protocol OwnerCodeStorage {
    /// nil when they cannot be read now.
    func load() -> [OwnerEntry]?
    func save(_ entry: OwnerEntry) -> Bool
    func delete(id: String)
}

/// How a code that is entered may be used.
nonisolated enum OwnerCodeUse: String, CaseIterable, Identifiable {
    case today, always, mine
    var id: String { rawValue }
}

final class OwnerCodeStore: ObservableObject {
    nonisolated deinit {}   // see KnownDeviceStore

    static let shared = OwnerCodeStore(storage: KeychainOwnerCodes(), defaults: .standard)

    /// The newest first.
    @Published private(set) var codes: [OwnerEntry] = []
    @Published private(set) var mode: OwnerMode = .undecided
    /// By unit ID.
    @Published private(set) var boards: [String: BoardOwner] = [:]
    /// What each link's broadcast said last, for a connection without a scan.
    private var links: [String: String] = [:]

    private let storage: OwnerCodeStorage
    private let defaults: UserDefaults?
    /// A seam for the tests.
    var now: () -> Date = { Date() }

    private struct Known: Codable {
        var mode: OwnerMode
        var boards: [String: BoardOwner]
        var links: [String: String]
    }

    private static let defaultsKey = "ownerCodes.v1"

    /// Without `defaults` nothing but the codes outlives this instance.
    init(storage: OwnerCodeStorage, defaults: UserDefaults? = nil) {
        self.storage = storage
        self.defaults = defaults
        if let data = defaults?.data(forKey: Self.defaultsKey),
           let known = try? JSONDecoder().decode(Known.self, from: data) {
            mode = known.mode
            boards = known.boards
            links = known.links
        }
        reload()
    }

    /// Reads the codes again: another phone of the user's may have made one, and
    /// a day may be over.
    func reload() {
        guard let read = storage.load() else { return }
        for entry in read where isOver(entry) { storage.delete(id: entry.id) }
        let valid = read.filter { !isOver($0) }.sorted { $0.added > $1.added }
        if valid != codes { codes = valid }
    }

    private func isOver(_ entry: OwnerEntry) -> Bool { entry.until.map { now() >= $0 } ?? false }

    // MARK: - Looking up

    /// The user's own: boards get this one.
    var own: OwnerEntry? { codes.first { $0.kind == .own } }
    /// Their own from before "New Code": boards that were not connected since
    /// still have it.
    var oldOwn: [OwnerEntry] { Array(codes.filter { $0.kind == .own }.dropFirst()) }
    var shared: [OwnerEntry] { codes.filter { $0.kind == .shared } }

    func entry(label: String) -> OwnerEntry? { codes.first { $0.label == label && !isOver($0) } }

    func access(_ entry: OwnerEntry?) -> OwnerRules.Access {
        guard let entry else { return .none }
        if entry.kind == .shared { return .shared }
        return entry.id == own?.id ? .own : .oldOwn
    }

    /// What the scan list says of a board; nil where it has no owner.
    func scanText(_ broadcast: OwnerBroadcast?) -> String? {
        guard let broadcast, broadcast.hasOwner else { return nil }
        guard let entry = entry(label: broadcast.label.hex) else { return OwnerCopy.needsCode }
        return entry.kind == .own ? OwnerCopy.yours : OwnerCopy.sharedBy(entry.from)
    }

    func needsCode(_ broadcast: OwnerBroadcast?) -> Bool {
        guard let broadcast, broadcast.hasOwner else { return false }
        return entry(label: broadcast.label.hex) == nil
    }

    // MARK: - Codes

    /// A new code of the user's own. nil when it could not be saved: no board
    /// may be given a code that this phone would lose.
    @discardableResult
    func makeOwn() -> OwnerEntry? {
        guard let entry = keep(OwnerEntry(code: OwnerCode.make(), kind: .own, added: now())) else { return nil }
        setMode(.on)
        return entry
    }

    /// The boards get the code from here on, a new one if there is none.
    @discardableResult
    func protect() -> OwnerEntry? {
        guard let own else { return makeOwn() }
        setMode(.on)
        return own
    }

    /// A code that was typed or scanned. nil when it could not be saved.
    @discardableResult
    func add(_ code: String, use: OwnerCodeUse, from: String?) -> OwnerEntry? {
        // The user's own stays that, whatever was picked.
        if let have = codes.first(where: { $0.code == code && $0.kind == .own }) { return have }
        let isOwn = use == .mine, name = from?.trimmingCharacters(in: .whitespacesAndNewlines)
        let midnight = Calendar.current.date(byAdding: .day, value: 1, to: Calendar.current.startOfDay(for: now()))
        let entry = keep(OwnerEntry(code: code, kind: isOwn ? .own : .shared,
                                    from: isOwn || name?.isEmpty != false ? nil : name, added: now(),
                                    until: !isOwn && use == .today ? midnight : nil))
        // They have the code on their boards again: it is not to be taken off.
        if entry != nil, isOwn, mode == .off { setMode(.undecided) }
        return entry
    }

    private func keep(_ entry: OwnerEntry) -> OwnerEntry? {
        guard storage.save(entry), storage.load()?.contains(where: { $0.code == entry.code }) == true else { return nil }
        codes = ([entry] + codes.filter { $0.id != entry.id }).sorted { $0.added > $1.added }
        return entry
    }

    func remove(_ entry: OwnerEntry) {
        storage.delete(id: entry.id)
        codes.removeAll { $0.id == entry.id }
    }

    /// The user's own, and the ones from before "New Code": the boards keep them.
    func forgetOwn() {
        for entry in codes where entry.kind == .own { remove(entry) }
        setMode(.undecided)
    }

    func setMode(_ new: OwnerMode) {
        mode = new
        saveKnown()
    }

    // MARK: - Boards

    func note(_ owner: BoardOwner, for unitID: String) {
        guard !unitID.isEmpty, boards[unitID] != owner else { return }
        boards[unitID] = owner
        saveKnown()
    }

    /// Whose code the board on this link has, by its last broadcast or connection.
    func noteLink(_ id: UUID, label: String?) {
        guard links[id.uuidString] != label ?? "" else { return }
        links[id.uuidString] = label ?? ""
        saveKnown()
    }

    /// nil: never seen. Empty: it had no owner.
    func label(ofLink id: UUID) -> String? { links[id.uuidString] }

    /// How a base station of My Devices sends its commands.
    func base(_ unitID: String) -> OwnerRules.Base {
        guard let owner = boards[unitID], owner.state == .code, let label = owner.label else { return .unmarked }
        return codes.first { $0.label == label }.map { .mark($0.key.radioMark) } ?? .stranger
    }

    /// Whether it has an owner, and not this phone's user, by what it said last.
    func isAnothers(_ unitID: String) -> Bool {
        guard let owner = boards[unitID], owner.state == .code else { return false }
        return !codes.contains { $0.kind == .own && $0.label == owner.label }
    }

    func boardState(_ unitID: String) -> String {
        OwnerCopy.boardState(boards[unitID], mode: mode, ownLabel: own?.label, oldLabels: oldOwn.map(\.label))
    }

    private func saveKnown() {
        guard let data = try? JSONEncoder().encode(Known(mode: mode, boards: boards, links: links)) else { return }
        defaults?.set(data, forKey: Self.defaultsKey)
    }
}

/// One item per code. Those that stay are set to sync, so that a new phone has
/// them; one for a day stays on this phone. Readable once the phone has been
/// unlocked after a restart: a link comes back while it is in a pocket.
nonisolated struct KeychainOwnerCodes: OwnerCodeStorage {
    private static let service = "com.tinkerbug.ownercode"

    private func query(_ more: [CFString: Any]) -> CFDictionary {
        var out: [CFString: Any] = [kSecClass: kSecClassGenericPassword, kSecAttrService: Self.service,
                                    kSecAttrSynchronizable: kSecAttrSynchronizableAny]
        out.merge(more) { $1 }
        return out as CFDictionary
    }

    func load() -> [OwnerEntry]? {
        var found: CFTypeRef?
        let status = SecItemCopyMatching(query([kSecMatchLimit: kSecMatchLimitAll, kSecReturnData: true]), &found)
        if status == errSecItemNotFound { return [] }
        guard status == errSecSuccess, let items = found as? [Data] else { return nil }
        return items.compactMap { try? JSONDecoder().decode(OwnerEntry.self, from: $0) }
    }

    /// The one that is there goes only once the new one is in.
    func save(_ entry: OwnerEntry) -> Bool {
        guard let data = try? JSONEncoder().encode(entry) else { return false }
        let syncs = entry.until == nil
        let item: [CFString: Any] = [kSecAttrAccount: entry.id, kSecAttrSynchronizable: syncs]
        var status = SecItemAdd(query(item.merging([
            kSecValueData: data, kSecAttrAccessible: kSecAttrAccessibleAfterFirstUnlock
        ]) { $1 }), nil)
        if status == errSecDuplicateItem {
            status = SecItemUpdate(query(item), [kSecValueData: data] as CFDictionary)
        }
        guard status == errSecSuccess else { return false }
        SecItemDelete(query([kSecAttrAccount: entry.id, kSecAttrSynchronizable: !syncs]))
        return true
    }

    func delete(id: String) { SecItemDelete(query([kSecAttrAccount: id])) }
}

/// For a fleet without a store of its own: tests, and the virtual rocket.
nonisolated final class MemoryOwnerCodes: OwnerCodeStorage {
    private var entries: [String: OwnerEntry] = [:]
    /// The phone cannot save.
    var isBroken = false

    func load() -> [OwnerEntry]? { Array(entries.values) }

    func save(_ entry: OwnerEntry) -> Bool {
        if !isBroken { entries[entry.id] = entry }
        return !isBroken
    }

    func delete(id: String) { entries[id] = nil }
}

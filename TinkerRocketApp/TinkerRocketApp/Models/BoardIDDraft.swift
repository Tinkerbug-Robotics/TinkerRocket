import Foundation

/// A Board ID being typed in the "Change…" box of a device's page. The base
/// station and the transmit slots go by this number, so it changes only on Save
/// (docs/design-language.md, Commit discipline). Android twin: BoardIdDraft.kt
/// in core/session; the shared cases are board_id.json.
nonisolated struct BoardIDDraft: Equatable {
    /// 0: the board has none.
    let current: UInt8
    var text: String

    /// `free`: the lowest number nobody on the network has, for a board without
    /// one.
    init(current: UInt8, free: UInt8) {
        self.current = current
        text = String(current > 0 ? current : free)
    }

    /// The number typed, when a board can have it.
    var value: UInt8? {
        let digits = text.trimmingCharacters(in: .whitespaces)
        guard !digits.isEmpty, digits.allSatisfy({ ("0"..."9").contains($0) }), let n = Int(digits),
              (1...254).contains(n) else { return nil }
        return UInt8(n)
    }

    var canSave: Bool { value.map { $0 != current } ?? false }

    /// The line under the field, and whether it is a refusal.
    func caption(connected: Bool) -> (text: String, refused: Bool) {
        guard value != nil else { return (BoardIDText.range, true) }
        return (connected ? BoardIDText.unique : "\(BoardIDText.unique) \(BoardIDText.later)", false)
    }

    /// Of the boards on the network by the ID each has: who has this one
    /// already. It can still be saved, as for two boards that swap theirs.
    func taken(by others: [(id: UInt8, name: String)]) -> String? {
        guard let value, value != current else { return nil }
        let names = others.filter { $0.id == value }.map(\.name)
        return names.isEmpty ? nil : BoardIDText.taken(value, by: names)
    }
}

enum BoardIDText {
    static let title = "Board ID"
    static let change = "Change…"
    static let unique = "1–254, unique within your network."
    static let later = "Changes apply at the next connect."
    static let range = "Enter a number from 1 to 254."

    static func label(_ id: UInt8, queued: Bool) -> String {
        id == 0 ? "ID: not set" : "ID: \(id)\(queued ? "  (queued)" : "")"
    }

    static func taken(_ id: UInt8, by names: [String]) -> String {
        "\(BoardText.listed(names)) already \(names.count == 1 ? "has" : "have") ID \(id). A base station cannot tell"
            + " boards with the same ID apart, and it refuses to test their pyro channels."
    }
}

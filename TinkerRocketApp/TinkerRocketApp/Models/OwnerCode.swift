//
//  OwnerCode.swift
//  TinkerRocketApp
//
//  The owner code (docs/plans/2157-owner-code.md): eight characters that a
//  board with an owner asks of every phone. The contract with the board is in
//  docs/architecture/protocols.md ("Device ↔ App"), its rules are OwnerGate.h.
//  Pure rules only; the codes are kept in OwnerCodeStore. Android twin:
//  OwnerCode.kt and OwnerRules.kt. Both apps run the cases of
//  tests_cpp/fixtures/app_behavior/owner_code.json.
//
//  A code never goes into a log, an export or the console.
//

import CommonCrypto
import CryptoKit
import Foundation

nonisolated enum OwnerCode {
    /// No U, and no I, L or O, which are read as 1, 1 and 0.
    static let alphabet = Array("0123456789ABCDEFGHJKMNPQRSTVWXYZ")
    static let length = 8

    /// A new one, from the phone's secure random numbers.
    static func make() -> String {
        var random = SystemRandomNumberGenerator()
        return String((0..<length).map { _ in alphabet.randomElement(using: &random)! })
    }

    /// "K7QF-2MRX", as it is shown and printed.
    static func shown(_ code: String) -> String {
        code.count == length ? "\(code.prefix(4))-\(code.suffix(4))" : code
    }

    /// The code typed as `text`, without its dash; nil when it is none.
    static func parse(_ text: String) -> String? {
        let characters = text.uppercased().filter { !$0.isWhitespace && !"-\u{2010}\u{2011}\u{2013}\u{2014}".contains($0) }
            .map(lookAlike)
        guard characters.count == length, characters.allSatisfy(alphabet.contains) else { return nil }
        return String(characters)
    }

    /// The field while it is typed in: the characters a code can have, and the dash.
    static func typed(_ text: String) -> String {
        if let found = find(in: text) { return shown(found.code) }
        let characters = text.uppercased().map(lookAlike).filter(alphabet.contains).prefix(length)
        return characters.count > 4 ? "\(String(characters.prefix(4)))-\(String(characters.dropFirst(4)))" : String(characters)
    }

    private static func lookAlike(_ c: Character) -> Character {
        switch c {
        case "I", "L": return "1"
        case "O": return "0"
        default: return c
        }
    }

    struct Found: Equatable {
        let code: String
        /// Who sent it, when the text says so.
        let from: String?
    }

    /// The code in a message or a QR code of the app (`OwnerCopy.message`), or
    /// in a text that is nothing else.
    static func find(in text: String) -> Found? {
        let from = text.firstMatch(of: /(?im)^\s*from:[ \t]*(\S.*?)\s*$/).map { String($0.1) }
        if let code = parse(text) { return Found(code: code, from: from) }
        let candidates = [text.firstMatch(of: /(?i)code:\s*([0-9a-z]{4}[-\u2010\u2011\u2013\u2014 ]?[0-9a-z]{4})(?![0-9a-z])/)?.1,
                          text.firstMatch(of: /(?:^|[^0-9A-Za-z])([0-9A-Z]{4}[-\u2010\u2011\u2013\u2014][0-9A-Z]{4})(?![0-9A-Za-z])/)?.1]
        for candidate in candidates {
            if let candidate, let code = parse(String(candidate)) { return Found(code: code, from: from) }
        }
        return nil
    }
}

/// What a board keeps of a code. Slow to make (about a fifth of a second), so
/// it is kept beside the code.
nonisolated struct OwnerKey: Equatable, Codable {
    let bytes: Data

    init(bytes: Data) { self.bytes = bytes }

    /// `code` without its dash, upper case.
    init(code: String) {
        let salt = Array("TinkerRocket owner code 1".utf8), password = Array(code.utf8CString.dropLast())
        var out = [UInt8](repeating: 0, count: 16)
        CCKeyDerivationPBKDF(CCPBKDFAlgorithm(kCCPBKDF2), password, password.count, salt, salt.count,
                             CCPseudoRandomAlgorithm(kCCPRFHmacAlgSHA256), 200_000, &out, out.count)
        bytes = Data(out)
    }

    /// In the board's Bluetooth broadcast.
    var scanLabel: Data { hmac(Data("scan".utf8)).prefix(2) }
    /// Behind every command that a base station sends by radio.
    var radioMark: Data { hmac(Data("radio".utf8)).prefix(4) }
    func proof(for nonce: Data) -> Data { hmac(Data("proof".utf8) + nonce).prefix(16) }
    /// A name for the stored code that does not give it away.
    var id: String { hmac(Data("id".utf8)).prefix(8).hex }

    private func hmac(_ message: Data) -> Data {
        Data(HMAC<SHA256>.authenticationCode(for: message, using: SymmetricKey(data: bytes)))
    }
}

/// What the board says of its owner, as soon as the phone listens, and in
/// answer to every owner command.
nonisolated struct OwnerHello: Equatable {
    var hasOwner = false
    /// It answers this phone.
    var isOpen = false
    /// Its stored code could not be read: any phone can connect.
    var wasDamaged = false
    /// The radio mark it goes by is not the one of its own owner.
    var hasOtherMark = false
    /// How much longer it can be taken back without its code.
    var takeBackSeconds = 0
    var nonce = Data()

    static let marker: UInt8 = 0xD7
}

nonisolated extension OwnerHello {
    init?(_ frame: Data) {
        let b = [UInt8](frame)
        guard b.count >= 20, b[0] == Self.marker, b[1] >= 1 else { return nil }
        self.init(hasOwner: b[2] & 1 != 0, isOpen: b[2] & 2 != 0, wasDamaged: b[2] & 4 != 0,
                  hasOtherMark: b[2] & 8 != 0, takeBackSeconds: Int(b[3]), nonce: Data(b[4..<20]))
    }
}

/// The owner's part of the Bluetooth broadcast. Older firmware has none.
nonisolated struct OwnerBroadcast: Equatable {
    let hasOwner: Bool
    let canTakeBack: Bool
    /// `OwnerKey.scanLabel`.
    let label: Data

    /// `field`: the manufacturer data, with the company number in front.
    init?(_ field: Data?) {
        guard let b = field.map([UInt8].init), b.count >= 5, b[0] == 0xFF, b[1] == 0xFF, b[2] >> 4 >= 1 else { return nil }
        hasOwner = b[2] & 1 != 0
        canTakeBack = b[2] & 2 != 0
        label = Data(b[3..<5])
    }
}

/// The commands the board takes about its owner.
nonisolated enum OwnerCommand {
    /// Without a payload: say hello again.
    static let proof: UInt8 = 89
    static let setOwner: UInt8 = 90
    static let removeOwner: UInt8 = 91
    static let setRadioMark: UInt8 = 92

    /// The mark of a board that takes every base station's commands.
    static let noMark = Data(count: 4)
}

/// Whether the app's boards get an owner code.
nonisolated enum OwnerMode: String, Codable {
    /// Not asked yet.
    case undecided
    case on
    /// The user said no, or removed the owner.
    case off
}

/// What the app last knew of one board's owner.
nonisolated struct BoardOwner: Codable, Equatable {
    enum State: String, Codable {
        /// Its firmware knows no owner code.
        case oldFirmware
        case noOwner
        case code
    }

    var state: State
    /// The scan label of its code, as hex.
    var label: String?
    /// The radio mark this phone gave it last, as hex.
    var mark: String?
}

/// What the app does about the owner of a connected board, one thing at a time:
/// each is answered by a new hello, and then asked again.
nonisolated enum OwnerRules {
    enum Access: String {
        /// The board has no owner.
        case none
        /// The code its owner uses now, and the ones from before "New Code".
        case own, oldOwn
        case shared
    }

    struct Situation {
        var mode: OwnerMode
        var hasOwner: Bool
        var access: Access
        /// Set up on this phone, on this connection, and whether others are.
        var isSetUp: Bool
        var justSetUp: Bool
        var hasOtherBoards: Bool
        var isRocket: Bool
        var hasOtherMark: Bool
        /// `wantedMark`, the mark of the board's own code, and the last one given.
        var wantedMark: Data?
        var ownMark: Data?
        var lastMark: Data?
    }

    enum Step: Equatable {
        case nothing
        /// The first board of this phone: make the code, give it, show it once.
        case makeCode
        case askToProtect
        case giveCode
        case removeOwner
        case setMark(Data)
    }

    static func next(_ s: Situation) -> Step {
        guard s.hasOwner else {
            guard s.isSetUp else { return .nothing }
            switch s.mode {
            case .on: return .giveCode
            case .off: return .nothing
            case .undecided: return s.justSetUp && !s.hasOtherBoards ? .makeCode : .askToProtect
            }
        }
        switch s.access {
        case .own, .oldOwn:
            if s.mode == .off { return .removeOwner }
            if s.access == .oldOwn { return .giveCode }
        case .shared, .none: break
        }
        guard s.isRocket, let wanted = s.wantedMark else { return .nothing }
        if wanted == s.ownMark { return s.hasOtherMark ? .setMark(wanted) : .nothing }
        return s.hasOtherMark && s.lastMark == wanted ? .nothing : .setMark(wanted)
    }

    /// A base station on the rocket's network, as My Devices last knew it.
    enum Base: Equatable {
        /// It sends its commands without a mark, or nobody has asked it yet.
        case unmarked
        case mark(Data)
        /// Its code is not on this phone.
        case stranger
    }

    /// The mark for a rocket on a network with these base stations: theirs. nil
    /// leaves the rocket's as it is.
    static func wantedMark(_ bases: [Base]) -> Data? {
        if bases.contains(.unmarked) { return OwnerCommand.noMark }
        let marks = Set(bases.compactMap { base -> Data? in
            if case .mark(let mark) = base { return mark }
            return nil
        })
        // Two owners on one network: only a rocket without a mark hears both.
        return marks.count > 1 ? OwnerCommand.noMark : marks.first
    }
}

nonisolated extension Data {
    var hex: String { map { String(format: "%02x", $0) }.joined() }

    init?(hex: String) {
        guard hex.count.isMultiple(of: 2) else { return nil }
        var out = Data(), rest = Substring(hex)
        while !rest.isEmpty {
            guard let byte = UInt8(rest.prefix(2), radix: 16) else { return nil }
            out.append(byte)
            rest = rest.dropFirst(2)
        }
        self = out
    }
}

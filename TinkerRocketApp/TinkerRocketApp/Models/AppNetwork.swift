//
//  AppNetwork.swift
//  TinkerRocketApp
//
//  The app's network: a name and an ID. The ID is what the boards use; the
//  name is this app's label for it. First launch takes the ID from the name
//  (`networkIdForName`, OnboardingView.swift). After that the two are changed
//  apart, on the Network page (NetworkView): a rename keeps the ID, and the ID
//  is a number the user types or has picked (user 2026-12-27: where to change
//  the ID when another flyer has the same one was hard to find, and meant
//  inventing a new name). Android twin: `NetworkIdentity` in :core:session.
//  Words: NetworkCopy.
//

import Foundation

enum AppNetwork {

    /// The IDs a network can have. 0 is the firmware's factory value and the
    /// app's "not set" (#150).
    static let idRange = 1...255

    /// What a typed ID is worth: nil unless it is a whole number from 1 to 255.
    static func id(fromText text: String) -> UInt8? {
        let trimmed = text.trimmingCharacters(in: .whitespacesAndNewlines)
        guard !trimmed.isEmpty, trimmed.allSatisfy({ $0.isASCII && $0.isNumber }),
              let n = Int(trimmed), idRange.contains(n) else { return nil }
        return UInt8(n)
    }

    /// Another ID, for a network that turns out to share its ID with someone
    /// else's at the field: any of the 255 that is not in `avoiding`.
    static func anotherID<G: RandomNumberGenerator>(avoiding: Set<Int>, using generator: inout G) -> UInt8 {
        let free = idRange.filter { !avoiding.contains($0) }
        return UInt8(free.randomElement(using: &generator) ?? idRange.lowerBound)
    }

    static func anotherID(avoiding: Set<Int>) -> UInt8 {
        var generator = SystemRandomNumberGenerator()
        return anotherID(avoiding: avoiding, using: &generator)
    }

    /// How a board in My Devices stands to the app's network, from what it
    /// last reported and what is queued for it.
    enum BoardState: Equatable {
        /// On the app's ID, nothing queued.
        case on
        /// Still on `from`; the move to the app's ID goes out at its next
        /// Bluetooth connection.
        case queued(from: UInt8)
        /// On this other ID (0: it has none yet), and no move to the app's is
        /// queued.
        case other(UInt8)
        /// On this other ID, and it has another owner: it stays with theirs.
        case anothers(UInt8)
        /// On the app's ID, with a move to `to` queued from before the app's
        /// network was changed back.
        case leaving(to: UInt8)
        /// Never read: the record does not say which network it is on.
        case unread

        /// Whether "Move all devices" has something to do for it. The same
        /// boards as `KnownDevice.isOffNetwork`, but for another owner's.
        var needsMove: Bool {
            switch self {
            case .other, .leaving: return true
            case .on, .queued, .anothers, .unread: return false
            }
        }
    }

    /// `isAnothers`: `OwnerCodeStore.isAnothers`.
    static func state(of rec: KnownDevice, appID: UInt8, isAnothers: Bool = false) -> BoardState {
        if isAnothers, rec.isOffNetwork(appID) { return .anothers(rec.networkID) }
        guard let target = rec.pendingNetworkID else {
            if rec.networkID == appID { return .on }
            return rec.networkID == 0 && rec.lastSeen == nil ? .unread : .other(rec.networkID)
        }
        if target == appID { return .queued(from: rec.networkID) }
        return rec.networkID == appID ? .leaving(to: target) : .other(rec.networkID)
    }
}

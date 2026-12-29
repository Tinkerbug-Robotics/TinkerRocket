//
//  DisconnectPrompt.swift
//  TinkerRocketApp
//
//  What the ✕ of the connected dashboard asks. It drops nothing by itself: it
//  sits where a back arrow would, and nothing reconnects a board but the user.
//  Android twin: DisconnectPrompt.kt.
//

/// The words, for the names of the connected boards.
struct DisconnectPrompt: Equatable {
    let title: String
    /// One button a board, in the order of `names`.
    let buttons: [String]
    /// The button that drops all of them, with two or more.
    let all: String?

    static let message = "It stays disconnected until you connect it again."

    init(names: [String]) {
        if names.count == 1 {
            title = "Disconnect \(names[0])?"
            buttons = ["Disconnect"]
            all = nil
        } else {
            title = "Disconnect?"
            buttons = names.map { "Disconnect \($0)" }
            all = "Disconnect all"
        }
    }
}

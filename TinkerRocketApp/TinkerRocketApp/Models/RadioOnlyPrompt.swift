//
//  RadioOnlyPrompt.swift
//  TinkerRocketApp
//
//  What the top bar's Files and Settings ask while the app only has the rocket
//  on screen over the radio: they are the rocket's, and a board gives its own
//  only over Bluetooth. Android twin: RadioOnlyPrompt.kt.
//

/// The pages that belong to one board.
enum BoardPage: String, Identifiable {
    case files, settings
    var id: Self { self }
}

struct RadioOnlyPrompt: Equatable {
    let title: String
    let message: String
    /// Opens the same page of the base station.
    let baseStation: String

    static let connect = "Connect"

    init(_ page: BoardPage, rocket: String) {
        title = "Connect to \(rocket)?"
        let what = page == .files ? "flights" : "settings"
        message = "The app only has \(rocket) over the radio. Its \(what) open once its board is connected by Bluetooth."
        baseStation = page == .files ? "Base Station Logs" : "Base Station Settings"
    }
}

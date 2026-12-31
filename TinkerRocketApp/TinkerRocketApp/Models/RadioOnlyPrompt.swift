//
//  RadioOnlyPrompt.swift
//  TinkerRocketApp
//
//  What the top bar's Files ask while the app only has the rocket on screen
//  over the radio: they are the rocket's, and a board gives its own only over
//  Bluetooth. Android twin: RadioOnlyPrompt.kt.
//

/// The pages in the menu of the base station's line.
enum BoardPage {
    case files, settings
}

struct RadioOnlyPrompt: Equatable {
    let title: String
    let message: String

    static let connect = "Connect"
    /// Opens the base station's instead.
    static let baseStation = "Base Station Logs"

    init(rocket: String) {
        title = "Connect to \(rocket)?"
        message = "The app only has \(rocket) over the radio. Its flights open once its board is connected by Bluetooth."
    }
}

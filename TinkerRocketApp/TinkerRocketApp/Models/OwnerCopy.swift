//
//  OwnerCopy.swift
//  TinkerRocketApp
//
//  Every word about the owner code (docs/plans/2157-owner-code.md, words after
//  docs/glossary.md). Never "lock": LOCKED is the pyro state after landing.
//  Android twin: OwnerCopy.kt, same words; the shared cases are in
//  tests_cpp/fixtures/app_behavior/owner_code.json.
//

import Foundation

nonisolated enum OwnerCopy {
    static let shareAccess = "Share Access"
    static let ownerCode = "Owner Code"

    // MARK: - The scan list

    static let needsCode = "Needs a Code"
    static let yours = "Yours"

    static func sharedBy(_ from: String?) -> String {
        from.map { "Shared by \($0)" } ?? "Shared with You"
    }

    // MARK: - Entering a code

    static func enterIntro(board: String?) -> String {
        guard let board else { return "Enter a code that somebody shared with you, or your own from another phone." }
        return "\(board) has an owner. Ask for the owner code to connect to it."
    }

    /// The code the phone had did not open the board.
    static func changedIntro(board: String) -> String {
        "The code on this phone does not open \(board). Ask its owner for the new one."
    }

    static let scanQR = "Scan QR Code"
    static let keepHeader = "Use This Code"
    static let today = "Just Today"
    static let todayNote = "Until midnight, on this phone."
    static let always = "Always"
    static let mine = "These Are My Boards"
    static let mineNote = "You can share the code and make a new one."
    static let fromLabel = "Shared By"
    static let fromPlaceholder = "Name (optional)"
    static let connect = "Connect"
    static let save = "Save"
    static let incomplete = "An owner code has 8 letters and digits."
    static let wrongCode = "That is not the code of this board."
    static let notSaved = "This phone could not save the code. Nothing has changed."
    static let cameraOff = "The app may not use the camera. Allow it in the phone's settings, or type the code."
    static let noCode = "That QR code has no owner code in it."

    // MARK: - A lost code

    static let lostCode = "I Lost My Code…"
    static let lostTitle = "Lost Code"
    static let lostIntro = "You can take the board back without its code."
    static let makeItMine = "Make It Mine"

    static func lostSteps(isBaseStation: Bool?) -> [String] {
        let steps: [String]
        switch isBaseStation {
        case true?: steps = ["Switch the Tinker Base off and wait 10 seconds.", "Switch it on again."]
        case false?: steps = ["Disconnect the battery and wait 10 seconds.", "Connect it again."]
        case nil: steps = ["Disconnect the battery and wait 10 seconds. Switch a Tinker Base off instead.",
                           "Connect it, or switch it on, again."]
        }
        return steps + ["Tap \(makeItMine) within 2 minutes."]
    }

    static let lostFooter = "Settings, calibration, name, and flight logs stay on the board. "
        + "Phones with the old code can no longer connect to it."
    static let lostWaiting = "Waiting for the board…"
    static let lostReady = "The board is ready."
    static let lostTooLate = "The 2 minutes are over. Do the steps again."

    // MARK: - The user's own code

    static let protectTitle = "Protect your boards with an owner code?"
    static let protectMessage = "Other phones then need the code to connect. You can share it with them."
    static let protect = "Protect"
    static let notNow = "Not Now"

    /// On the page, once the app has made a code for the first board.
    static let newCodeLine = "Your boards have an owner code now. Other phones need it to connect."
    static let showCode = "Show Owner Code"
    static let enterCode = "Enter Code"

    static let newCodeTitle = "Your Owner Code"
    static let newCodeBody = "Other phones need this code to connect to your boards. "
        + "Print it and keep it in your flight box. The code is also in \(shareAccess)."
    static let sendMessage = "Send as a Message…"
    static let print = "Print for the Flight Box…"
    static let share = "Share"
    static let printShort = "Print"

    static let codeFooter = "The other phone scans this, or types the code."
    static let noOwnCode = "Any phone with the app can connect to your boards."
    static let protectYourBoards = "Protect Your Boards"
    static let boardsHeader = "Your Boards"
    static let boardsFooter = "As each board said when it last connected to this phone."
    static let enterACode = "Enter a Code…"
    static let givenHeader = "Codes You Were Given"
    static let givenAlways = "Always"
    static let givenToday = "Until Midnight"
    static let removeGiven = "Remove"

    static let newCode = "New Code…"
    static let newCodeQuestion = "Make a new owner code?"
    static let newCodeWarning = "Phones with the old code can no longer connect. "
        + "Each board gets the new code the next time it connects."
    static let makeNewCode = "Make a New Code"

    static let removeOwner = "Remove Owner…"
    static let removeQuestion = "Remove the owner code?"
    static let removeWarning = "Any phone can then connect to your boards. "
        + "Each board drops the code the next time it connects."
    static let removeConfirm = "Remove Owner"

    static let forgetCode = "Forget This Code…"
    static let forgetQuestion = "Forget the owner code on this phone?"
    /// iCloud Keychain keeps one copy for all of them.
    static let forgetWarning = "This phone, and your other Apple devices, can't connect to your boards until you "
        + "enter the code again. Your boards keep it."
    static let forgetConfirm = "Forget the Code"

    static let damagedTitle = "Owner Code Damaged"
    static func damaged(board: String, givenAgain: Bool) -> String {
        "\(board) could not read its owner code, so any phone could connect to it."
            + (givenAgain ? " The app has given it your code again." : "")
    }

    /// In a message, and in the QR code. `OwnerCode.find` reads it.
    static func message(code: String, from: String?, forQR: Bool = false) -> String {
        var lines = ["Tinker Rocket owner code: \(OwnerCode.shown(code))"]
        if let from { lines.append("From: \(from)") }
        if !forQR { lines.append("In the app, tap Scan, then tap the board that says \(needsCode).") }
        return lines.joined(separator: "\n")
    }

    static let printBody = "With this code a phone can connect to these boards: tap the board in the Tinker Rocket app, "
        + "then scan or type the code. Keep it where somebody can find it if your phone fails."

    // MARK: - One board

    static func boardState(_ owner: BoardOwner?, mode: OwnerMode, ownLabel: String?, oldLabels: [String]) -> String {
        switch owner?.state {
        case .code:
            let isCurrent = owner?.label == ownLabel
            guard isCurrent || oldLabels.contains(owner?.label ?? "") else { return "Another Owner's" }
            if mode == .off { return "Loses the Code When It Next Connects" }
            return isCurrent ? "Has the Code" : "Gets the New Code When It Next Connects"
        case .oldFirmware where mode == .on: return "Needs a Firmware Update"
        case .noOwner where mode == .on, nil where mode == .on: return "Gets the Code When It Next Connects"
        case .oldFirmware, .noOwner, nil: return "No Code"
        }
    }
}

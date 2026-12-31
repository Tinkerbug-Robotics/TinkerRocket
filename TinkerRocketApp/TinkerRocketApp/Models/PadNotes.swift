//
//  PadNotes.swift
//  TinkerRocketApp
//
//  The lines of the Attention card: what is worth knowing of the rocket on
//  screen and is not a reason of its verdict.  Pure rules, no views:
//  `AttentionCard` only draws them.
//
//  What is red on the pad is a reason of the verdict (`PadVerdict`), so while
//  the verdict judges the board no line here is red, and none stands red over
//  "Ready to fly" (#2157 T01-S4).  Each line says what to do, where something
//  can be done.
//
//  Android twin: PadNotes.kt.  Both apps run the cases in
//  tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
//

import Foundation

enum PadNotes {

    /// What a line is about.  The views choose its icon by it.
    enum Kind: String {
        case pyroFault, selfPowered, battery, twoBoards, firmware, loraOff, noRegion, lostOnChannel, holdup, pyroOverlap
        case radioBoard, notCalibrated
        case trimmed, firmwareDiffers, pacing
    }

    struct Note: Equatable {
        let kind: Kind
        let level: StatusLevel
        let text: String
        /// A tap on it opens Settings, where what it names is mended.
        var opensSettings = false
    }

    /// What the phone knows of the board and none of its frames says.
    struct Known: Equatable {
        /// What the board is, nil while that is not known.
        var family: BoardFamily?
        /// Its two computers do not run one firmware.  Only its own link says.
        var firmware: BoardFirmware?
        /// Its two computers say they run different commits
        /// (`BoardFirmware.computersDiffer`).  `firmware` says so by itself
        /// where it is `differs`; while an update is `unfinished` only this
        /// does, and the boards' line below goes by it.
        var computersDiffer = false
        /// LoRa Telemetry is switched off in its settings.
        var loraOff = false
        /// It reports that it has no LoRa region (0), and its radio is off.
        var noRegion = false
        /// How to get a relayed rocket back that was lost on a chosen channel
        /// (`RadioLines.lostOnChannel`).
        var lostOnChannel: String?
        /// "Not calibrated: …", as the board said it; of a relayed one, as its
        /// record has it from its last Bluetooth link, which the line says.
        var notCalibrated: String?
        /// The frames were cut short to fit the link (#1085).
        var trimmed = false
        /// The boards on the dashboard run different commits, in the words of
        /// `FirmwareStamp.mismatchLine`.
        var firmwareDiffers: String?
        /// Between the frames of a rocket that spaces them out on the ground,
        /// where the Readiness card is not there to say it.
        var pacing: String?
    }

    static let calibrate = "Calibrate in Settings › Calibration."
    /// The hold-up capacitor carries the board over a break in battery power.
    static let holdupFix = "A break in battery power would restart the board. Contact support if the problem"
        + " persists after a restart."
    static let radioBoardFix = "Check its cable, then unplug the battery and plug it in again."
    static let radioBoardFirmwareFix = "Update the daughterboard's firmware."

    /// Whether the verdict has judged the board on the pad: it then gives
    /// every reason, and what is one of them is not said twice.
    static func isJudged(_ verdict: PadVerdict, phase: DisplayPhase) -> Bool {
        (phase == .onPad || phase == .waiting) && (verdict.level == .ok || !verdict.reasons.isEmpty)
    }

    /// Red first, then orange, then what is only worth knowing.
    static func of(_ t: TelemetryData, relayed: Bool, phase: DisplayPhase, verdict: PadVerdict,
                   known: Known = Known()) -> [Note] {
        var notes: [Note] = []
        let said = Set(verdict.reasons.map(\.short))
        let judged = isJudged(verdict, phase: phase)

        // #1553: the pyro fault-current trip fired this boot, so a channel
        // likely did not fire.
        if !said.contains(PadVerdict.faultTrip), let text = t.pyroFaultAdvisoryText {
            notes.append(Note(kind: .pyroFault, level: .stop, text: text))
        }
        // Not in the air: a flight it took up again has a card of its own
        // (`RestoredFlight.cardText`), and one launched since is a real one.
        if !relayed, t.selfPowered, phase != .off, phase != .powerOffSent, !phase.inFlight, !said.contains(RestoredFlight.short) {
            notes.append(Note(kind: .selfPowered, level: .stop, text: RestoredFlight.why + " " + RestoredFlight.fix))
        }
        // What the battery's colour does not say.  The best time for it:
        // before the flight computer is on, when nothing judges the pack.
        // On the pad the verdict judges it, and that the board had switched
        // itself off is no reason of it: that is over.
        if t.battery_slept, judged || t.batteryAdvisoryText(family: known.family) == BatteryText.slept {
            notes.append(Note(kind: .battery, level: .caution, text: BatteryText.slept))
        } else if !judged, let text = t.batteryAdvisoryText(family: known.family) {
            notes.append(Note(kind: .battery, level: .stop, text: text))
        }
        if !relayed {
            // Where the verdict gives no reasons, as while the flight computer
            // is off: there an update that stopped usually leaves it.
            if let firmware = known.firmware, !said.contains(firmware.short) {
                notes.append(Note(kind: .firmware, level: .caution, text: firmware.text, opensSettings: true))
            }
            // A rocket with its radio off looks like any other from a phone
            // on its own link, until it flies and nothing follows it.
            if phase != .off, known.loraOff || known.noRegion {
                let words = (known.loraOff ? LoraDot.switchedOff : .noRegion).detail
                notes.append(Note(kind: known.loraOff ? .loraOff : .noRegion, level: .caution,
                                  text: words.why + " " + words.fix, opensSettings: true))
            }
            // #1166: the hold-up capacitor never charged.  It looks like one
            // that did, until the pack loses contact.
            if let text = t.holdupAdvisoryText {
                notes.append(Note(kind: .holdup, level: .caution, text: text + ". " + holdupFix))
            }
            if let text = t.pyroOverlapAdvisoryText {
                notes.append(Note(kind: .pyroOverlap, level: .caution, text: text))
            }
            // #412: the LoRa daughterboard is absent or its firmware does not
            // match the board's.
            if let text = t.modemAdvisoryText {
                let fix = t.modemState == .incompatible ? radioBoardFirmwareFix : radioBoardFix
                notes.append(Note(kind: .radioBoard, level: .caution, text: text + ". " + fix))
            }
            // #1629: what this board's flight computer lacks for calibration.
            if phase != .off, let text = known.notCalibrated {
                notes.append(Note(kind: .notCalibrated, level: .caution, text: text + ". " + calibrate,
                                  opensSettings: true))
            }
        } else {
            if let text = known.lostOnChannel {
                notes.append(Note(kind: .lostOnChannel, level: .caution, text: text))
            }
            // Nothing can be calibrated through a base station.
            if let text = known.notCalibrated {
                notes.append(Note(kind: .notCalibrated, level: .caution, text: text))
            }
        }
        if known.trimmed {
            notes.append(Note(kind: .trimmed, level: .caution, text: BLEDevice.trimAdvisoryText))
        }
        // Not while this board's own two computers differ: they are two of the
        // units that the line compares, so it would say what the list or the
        // verdict says already ("… differ inside Dart: run its firmware update
        // again").  An update left unfinished with both computers still on one
        // commit is another fact than a board on an older release than the
        // base station, so there the line stays: it was gone after an update
        // that failed before it changed anything (owner, 2026-12-31).
        let ownDiffer = known.firmware == .differs || (known.firmware == .unfinished && known.computersDiffer)
        if relayed || !ownDiffer, let text = known.firmwareDiffers {
            notes.append(Note(kind: .firmwareDiffers, level: .caution, text: text))
        }
        if let text = known.pacing {
            notes.append(Note(kind: .pacing, level: .neutral, text: text))
        }
        return [.stop, .caution, .neutral].flatMap { level in notes.filter { $0.level == level } }
    }

    /// A Board ID that looks like two boards, of every rocket with a row: it
    /// keeps that one's pyro test off, whichever is on screen.  Orange, as its
    /// reason in the verdict is (owner, 2026-12-28).
    static func twoBoards(_ warnings: [String]) -> [Note] {
        warnings.map { Note(kind: .twoBoards, level: .caution, text: $0) }
    }
}

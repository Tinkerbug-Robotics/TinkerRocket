import Foundation

/// One pyro channel as sendPyroConfig, the editors and PyroTriggerRule take
/// it: enabled, trigger mode, trigger value (canonical units: seconds, or
/// meters AGL for mode 1), and the channel's tilt lockout in whole degrees
/// (read by the rocket for an ascent mode only, sent for every channel).
typealias PyroChannelConfig = (enabled: Bool, mode: UInt8, value: Float, maxTiltDeg: UInt8)

/// #1775: the check the flight computer and the out computer apply to an
/// enabled pyro channel's trigger (firmware `PyroConfigGate.h`). The rocket
/// refuses a config that fails it and keeps the one it holds; the editors check
/// it first, so a value the rocket would refuse is neither sent nor saved to
/// the profile.
///
/// - Time after apogee: 0 to 120 s. A delay that outlasts the descent never
///   fires, since the flight computer services the triggers only in flight.
/// - Altitude on descent: at least 30 m above the pad. At 0 m or below a
///   channel fires at touchdown or never.
/// - Time after launch, time after burnout (the ascent modes: staging, air
///   start): 0 to 60 s, and a tilt lockout of 1 to 45 deg. An ascent channel
///   never fires after apogee, so a longer delay could only lock it out; a
///   lockout of 0 is the "not set" an older app's frame carries, and an
///   ascent channel with none would light a motor at any attitude.
/// - The value must be finite, and the mode 0 to 3.
///
/// A disabled channel is never checked: the rocket never reads its trigger.
enum PyroTriggerRule {
    static let maxDelaySeconds: Float = 120
    static let minAltitudeMeters: Float = 30

    // The trigger modes (firmware `PyroTriggerMode`). 0 and 1 are recovery
    // events, serviced from apogee on; 2 and 3 are ascent events, fired only
    // before apogee.
    static let modeTimeAfterApogee: UInt8 = 0
    static let modeAltitudeOnDescent: UInt8 = 1
    static let modeTimeAfterLaunch: UInt8 = 2
    /// The FIRST burnout the flight computer latches; a sustainer's own
    /// burnout does not restart it.
    static let modeTimeAfterBurnout: UInt8 = 3

    /// Longest delay an ascent channel accepts (firmware
    /// `PYRO_ASCENT_MAX_DELAY_S`).
    static let maxAscentDelaySeconds: Float = 60
    /// Largest tilt lockout an ascent channel accepts, whole degrees from
    /// vertical (`PYRO_ASCENT_MAX_TILT_DEG`). 1 is the smallest.
    static let maxTiltDegrees: UInt8 = 45
    static let minTiltDegrees: UInt8 = 1
    /// A new channel's tilt lockout, and an old profile's.
    static let defaultMaxTiltDeg: UInt8 = 20

    // The ascent lockouts that are NOT settings (owner's decision 2026-11-30:
    // hard constraints, `PYRO_ASCENT_MIN_HEIGHT_M` and
    // `PYRO_ASCENT_MIN_SPEED_UP_MPS`), for the editors' text only. When the
    // delay runs out the rocket must be at least this high above the pad and
    // climbing at least this fast, or the channel never fires that flight.
    static let ascentMinHeightMeters: Float = 15
    static let ascentMinClimbMps: Float = 15

    /// An ascent event (staging, air start): fired before apogee, never after.
    /// Not a deployment: no drogue, no main.
    static func isAscent(_ mode: UInt8) -> Bool {
        mode == modeTimeAfterLaunch || mode == modeTimeAfterBurnout
    }

    /// Whether the mode's value is an altitude (meters AGL, shown in the
    /// display unit) rather than a delay in seconds.
    static func isAltitude(_ mode: UInt8) -> Bool {
        mode == modeAltitudeOnDescent
    }

    /// Whether a tilt lockout is one the rocket accepts for an ascent channel.
    static func acceptsTilt(_ deg: UInt8) -> Bool {
        deg >= minTiltDegrees && deg <= maxTiltDegrees
    }

    /// Whether an enabled channel with this trigger passes. `value` is in
    /// canonical units: seconds for modes 0, 2 and 3, meters for mode 1.
    /// `maxTiltDeg` is read only for an ascent mode; a caller with no tilt
    /// to give passes 0, which refuses one (as the firmware's default does).
    static func accepts(mode: UInt8, value: Float, maxTiltDeg: UInt8 = 0) -> Bool {
        acceptsValue(mode: mode, value: value) && (!isAscent(mode) || acceptsTilt(maxTiltDeg))
    }

    /// The trigger value's half of `accepts`, the tilt lockout aside: the
    /// editors' value caption turns red on this alone.
    static func acceptsValue(mode: UInt8, value: Float) -> Bool {
        guard value.isFinite else { return false }
        switch mode {
        case modeTimeAfterApogee: return value >= 0 && value <= maxDelaySeconds
        case modeAltitudeOnDescent: return value >= minAltitudeMeters
        case modeTimeAfterLaunch, modeTimeAfterBurnout:
            return value >= 0 && value <= maxAscentDelaySeconds
        default: return false
        }
    }

    /// The range the rocket accepts, in the display unit. The altitude is
    /// rounded UP, so the number shown is itself accepted (30 m is 98.4 ft,
    /// and 98 ft is under it).
    static func rangeText(mode: UInt8, unitSystem: UnitSystem) -> String {
        switch mode {
        case modeTimeAfterApogee:
            return "The rocket accepts 0 to \(Int(maxDelaySeconds)) s."
        case modeAltitudeOnDescent:
            let shown = Int(UnitFormatter.metersToDisplay(Double(minAltitudeMeters),
                                                          system: unitSystem).rounded(.up))
            return "The rocket accepts \(shown) \(UnitFormatter.altitudeUnit(unitSystem)) or more."
        case modeTimeAfterLaunch, modeTimeAfterBurnout:
            return "The rocket accepts 0 to \(Int(maxAscentDelaySeconds)) s."
        default:
            return "Choose a trigger."
        }
    }

    /// The tilt lockout range the rocket accepts, for an ascent channel.
    static let tiltRangeText =
        "The rocket accepts \(minTiltDegrees) to \(maxTiltDegrees)\u{00B0}."

    /// What an ascent channel waits for besides its delay (PyroAscentPolicy.h),
    /// in the display unit (15 m is "49 ft", 15 m/s "49 ft/s").
    static func ascentHelpText(unitSystem: UnitSystem) -> String {
        let height = UnitFormatter.altitude(Double(ascentMinHeightMeters), system: unitSystem)
        let climb = UnitFormatter.speed(Double(ascentMinClimbMps), decimals: 0, system: unitSystem)
        return "Staging / air start. Fires only before apogee, and only if the rocket is at least "
            + "\(height) above the pad and climbing at \(climb) or more when the delay runs out. "
            + "If the nose tilts more than the max tilt from vertical at any time after launch, "
            + "this channel will not fire this flight."
    }

    /// The first enabled channel of these four that fails, 1-4, or nil.
    static func firstRefused(_ channels: [PyroChannelConfig]) -> Int? {
        channels.firstIndex {
            $0.enabled && !accepts(mode: $0.mode, value: $0.value, maxTiltDeg: $0.maxTiltDeg)
        }.map { $0 + 1 }
    }

    /// Whether any enabled channel fails. A config with one is not sent: the
    /// rocket would refuse the whole frame and keep what it holds.
    static func anyRefused(_ channels: [PyroChannelConfig]) -> Bool {
        firstRefused(channels) != nil
    }

    /// The whole-profile push's status when it held the pyro config back.
    static func notSentText(channel: Int) -> String {
        "Pyro settings not sent: channel \(channel)'s trigger is outside what the rocket accepts, "
            + "so it kept its own. Everything else was sent."
    }

    /// The value a pyro editor would send for its text field, in canonical
    /// units, or nil when the text cannot be sent.
    ///
    /// Text left as it was loaded, in the mode it was loaded in, keeps the
    /// stored value: an altitude is shown rounded (whole feet or meters), so
    /// parsing the shown text back would send a different value, and one at
    /// the 30 m floor would come back under it. Text that does not parse, or
    /// parses to NaN or infinity, is nil; the dashboard sheet used to send it
    /// as 0 (`Float(s) ?? 0`). A comma is read as the decimal point: the
    /// decimal pad types "1,5" in a comma-decimal locale, which `Float` does
    /// not parse. Every mode but altitude on descent is seconds, not
    /// converted.
    static func valueToSend(text: String, mode: UInt8, unitSystem: UnitSystem,
                            loadedText: String, loadedMode: UInt8,
                            loadedValue: Float) -> Float? {
        if text == loadedText && mode == loadedMode { return loadedValue }
        let trimmed = text.trimmingCharacters(in: .whitespaces)
            .replacingOccurrences(of: ",", with: ".")
        guard let entered = Float(trimmed), entered.isFinite else { return nil }
        if !isAltitude(mode) { return entered }
        let meters = Float(UnitFormatter.displayToMeters(Double(entered), system: unitSystem))
        return meters.isFinite ? meters : nil
    }

    /// The tilt lockout a pyro editor would send for its text field, whole
    /// degrees, or nil when the text is not a number (the stored one stays,
    /// as for the value). Rounded to the nearest degree and held to the
    /// byte the frame carries; one outside 1-45 is returned as entered, so
    /// the field and the profile agree and the range caption turns red.
    static func tiltToSend(text: String) -> UInt8? {
        let trimmed = text.trimmingCharacters(in: .whitespaces)
            .replacingOccurrences(of: ",", with: ".")
        guard let entered = Double(trimmed), entered.isFinite else { return nil }
        let whole = entered.rounded()
        if whole <= 0 { return 0 }
        if whole >= 255 { return 255 }
        return UInt8(whole)
    }

    /// A channel's trigger in a few words, for the dashboard tiles. A
    /// recovery delay keeps one decimal ("1.0s after apogee"); an ascent delay
    /// two, as the rocket reads it back ("1.25s after burnout").
    static func triggerDescription(mode: UInt8, value: Float, unitSystem: UnitSystem) -> String {
        switch mode {
        case modeTimeAfterApogee:
            return String(format: "%.1fs after apogee", value)
        case modeAltitudeOnDescent:
            // Stored in meters, shown in the display unit.
            let alt = UnitFormatter.metersToDisplay(Double(value), system: unitSystem)
            return String(format: "%.0f%@ on descent", alt, UnitFormatter.altitudeUnit(unitSystem))
        case modeTimeAfterLaunch:
            return String(format: "%.2fs after launch", value)
        case modeTimeAfterBurnout:
            return String(format: "%.2fs after burnout", value)
        default:
            return "Unknown trigger (mode \(mode))"
        }
    }
}

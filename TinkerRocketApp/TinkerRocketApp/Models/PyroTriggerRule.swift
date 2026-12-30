import Foundation

/// One pyro channel as sendPyroConfig, the editors and PyroTriggerRule take
/// it: enabled, trigger mode, trigger value (canonical units: seconds, or
/// meters AGL for mode 1), and the channel's ascent limits: the max tilt
/// when it fires and the max tilt since launch (whole degrees), and the min
/// height above the pad (meters) and min climb rate (m/s) when the delay runs
/// out. The rocket reads the ascent limits for an ascent mode only; each
/// channel's are sent whatever its mode.
/// Then delay until: on or off, the predicted tilt it waits for (whole
/// degrees) and its max delay (seconds, on the delay's own clock). Only an
/// ascent channel with it on sends them; every other channel sends 0 and 0.
typealias PyroChannelConfig = (enabled: Bool, mode: UInt8, value: Float, maxTiltDeg: UInt8,
                               maxTiltEverDeg: UInt8, minHeightM: Float, minClimbMps: Float,
                               untilOn: Bool, untilTiltDeg: UInt8, untilMaxDelayS: Float)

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
///   start): 0 to 60 s, a max tilt when it fires of 1 to 45 deg, and a max
///   tilt since launch from the channel's own tilt when it fires up to 90 deg.
///   An ascent channel never fires after apogee, so a longer delay could only
///   lock it out; a tilt when it fires of 0 is the "not set" an older app's
///   frame carries, and an ascent channel with none would light a motor at
///   any attitude. The rocket reads a since-launch tilt of 0 as "not given"
///   (a frame from before the setting) and latches the tilt when it fires in
///   its place; this app always sends one, so it refuses 0. And a min height
///   above the pad of 3 to 10000 m and a min climb rate of 3 to 1000 m/s,
///   finite (the rocket reads 0 for either as "not given" and flies 15 in
///   its place; this app always sends a real one, so it refuses 0 there too).
///   With delay until on, a predicted tilt of 1 to the channel's own tilt
///   when it fires, and a max delay from the delay up to 60 s, both counted
///   in whole milliseconds as the rocket counts them. Off, neither is read.
/// - The value must be finite, and the mode 0 to 3.
///
/// A disabled channel is never checked: the rocket never reads its trigger.
nonisolated enum PyroTriggerRule {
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
    /// What the menu calls them; index = mode.
    static let modeNames = ["Time after apogee", "Altitude on descent", "Time after launch", "Time after burnout"]

    /// Longest delay an ascent channel accepts (firmware
    /// `PYRO_ASCENT_MAX_DELAY_S`).
    static let maxAscentDelaySeconds: Float = 60
    /// Largest max tilt WHEN IT FIRES an ascent channel accepts, whole
    /// degrees from vertical (`PYRO_ASCENT_MAX_TILT_DEG`). The rocket reads it
    /// when the delay runs out, and on every pass while the channel waits its
    /// turn (up to about 0.5 s); over it then, the channel never fires that
    /// flight. 1 is the smallest.
    static let maxTiltDegrees: UInt8 = 45
    static let minTiltDegrees: UInt8 = 1
    /// A new channel's max tilt when it fires, and an old profile's.
    static let defaultMaxTiltDeg: UInt8 = 20
    /// Largest max tilt SINCE LAUNCH an ascent channel accepts
    /// (`PYRO_ASCENT_MAX_TILT_EVER_DEG`): the nose level. The largest angle
    /// from vertical the nose may reach at any moment from launch to the
    /// fire, latched: once past it, the channel never fires that flight. The
    /// smallest the rocket accepts is the channel's own tilt when it fires.
    static let maxTiltEverDegrees: UInt8 = 90
    /// A new channel's max tilt since launch, and an old profile's (owner's
    /// decision 2026-12-06).
    static let defaultMaxTiltEverDeg: UInt8 = 60

    // The height and climb floors an ascent channel reads when its delay
    // runs out: the rocket must be at least this high above the pad and
    // climbing at least this fast then, or the channel never fires that
    // flight. Fixed from 2026-11-30, settings per channel since 2026-12-06
    // (owner: user inputs, with the old fixed values as the defaults,
    // `PYRO_ASCENT_MIN_HEIGHT_M` and `PYRO_ASCENT_MIN_SPEED_UP_MPS`).
    /// A new channel's min height above the pad, meters, and an old profile's.
    static let defaultAscentMinHeightM: Float = 15
    /// A new channel's min climb rate, m/s, and an old profile's.
    static let defaultAscentMinClimbMps: Float = 15
    /// The min height range the rocket accepts, meters
    /// (`PYRO_ASCENT_MIN_HEIGHT_LOW_M`, `PYRO_ASCENT_MIN_HEIGHT_HIGH_M`).
    static let ascentMinHeightLowM: Float = 3
    static let ascentMinHeightHighM: Float = 10000
    /// The min climb rate range the rocket accepts, m/s
    /// (`PYRO_ASCENT_MIN_SPEED_UP_LOW_MPS`, `PYRO_ASCENT_MIN_SPEED_UP_HIGH_MPS`).
    static let ascentMinClimbLowMps: Float = 3
    static let ascentMinClimbHighMps: Float = 1000

    // DELAY UNTIL (owner, 2026-12-06; firmware PyroAscentLimitsData): with it
    // on, the channel's delay is the earliest it fires; from then it waits
    // until the tilt the rocket predicts `forecastSeconds` ahead reaches the
    // predicted tilt, or until the max delay (after launch or burnout, the
    // delay's own clock), whichever comes first. Off by default.
    /// A channel's predicted tilt when delay until is first switched on.
    static let defaultUntilTiltDeg: UInt8 = 10
    /// The smallest predicted tilt the rocket accepts
    /// (`PYRO_ASCENT_UNTIL_TILT_LOW_DEG`); the largest is the channel's own
    /// max tilt when it fires.
    static let untilTiltLowDeg: UInt8 = 1
    /// A channel's max delay when delay until is first switched on, unless
    /// its delay is later (`untilMaxDelayStart`).
    static let defaultUntilMaxDelaySeconds: Float = 10
    /// How far ahead the rocket predicts the tilt (`PYRO_ASCENT_FORECAST_S`).
    static let forecastSeconds: Float = 3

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

    /// Whether a max tilt when it fires is one the rocket accepts for an
    /// ascent channel: 1 to 45.
    static func acceptsTilt(_ deg: UInt8) -> Bool {
        deg >= minTiltDegrees && deg <= maxTiltDegrees
    }

    /// Whether a max tilt since launch is one the rocket accepts for an
    /// ascent channel whose max tilt when it fires is `whenItFires`: from
    /// that up to 90. The tilt when it fires is one of the tilts since launch,
    /// so a smaller limit since launch would leave it unread. 0, the rocket's
    /// "not given", is refused: this app always sends a real one.
    static func acceptsTiltEver(_ ever: UInt8, whenItFires: UInt8) -> Bool {
        ever >= minTiltDegrees && ever >= whenItFires && ever <= maxTiltEverDegrees
    }

    /// Whether a min height above the pad, meters, is one the rocket accepts
    /// for an ascent channel: 3 to 10000, finite. 0, the rocket's "not
    /// given", is refused: this app always sends a real one.
    static func acceptsMinHeight(_ meters: Float) -> Bool {
        meters.isFinite && meters >= ascentMinHeightLowM && meters <= ascentMinHeightHighM
    }

    /// Whether a min climb rate, m/s, is one the rocket accepts for an ascent
    /// channel: 3 to 1000, finite. 0 is refused, as for the height.
    static func acceptsMinClimb(_ mps: Float) -> Bool {
        mps.isFinite && mps >= ascentMinClimbLowMps && mps <= ascentMinClimbHighMps
    }

    /// Whether a predicted tilt is one the rocket accepts for an ascent
    /// channel with delay until on, whose max tilt when it fires is
    /// `whenItFires`: from 1 up to that. The forecast runs ahead of the tilt
    /// checked when it fires, so a wait for more could end, on a steady turn,
    /// with the nose already past that limit.
    static func acceptsUntilTilt(_ deg: UInt8, whenItFires: UInt8) -> Bool {
        deg >= untilTiltLowDeg && deg <= whenItFires
    }

    /// Seconds as the rocket counts a delay, whole milliseconds rounded half
    /// away from zero (firmware `pyroAscentDelayMs`, lround), or nil when not
    /// finite.
    static func millis(_ seconds: Float) -> Double? {
        guard seconds.isFinite else { return nil }
        return (Double(seconds) * 1000).rounded()
    }

    /// Whether a max delay is one the rocket accepts for an ascent channel
    /// with delay until on, whose delay is `delay`: from the delay up to 60 s,
    /// both in whole milliseconds. One before the delay could never end the
    /// wait.
    static func acceptsUntilMaxDelay(_ seconds: Float, delay: Float) -> Bool {
        guard let ms = millis(seconds), let delayMs = millis(delay),
              let highMs = millis(maxAscentDelaySeconds) else { return false }
        return ms >= delayMs && ms <= highMs
    }

    /// The max delay on the wire, whole milliseconds held to the u16 the
    /// frame carries (60 s is 60000; a refused value is never sent).
    static func untilMaxDelayMs(_ seconds: Float) -> UInt16 {
        guard let ms = millis(seconds) else { return 0 }
        return ms <= 0 ? 0 : (ms >= Double(UInt16.max) ? UInt16.max : UInt16(ms))
    }

    /// Whether an enabled channel with this trigger passes. `value` is in
    /// canonical units: seconds for modes 0, 2 and 3, meters for mode 1.
    /// The ascent limits, `maxTiltDeg` (when it fires), `maxTiltEverDeg`
    /// (since launch), `minHeightM` and `minClimbMps`, are read only for an
    /// ascent mode, which needs all four; a caller with none to give passes
    /// 0, which refuses one (as the firmware's default does for the tilt
    /// when it fires). Delay until, `untilTiltDeg` and `untilMaxDelayS`, is
    /// read only for an ascent mode with `untilOn`.
    static func accepts(mode: UInt8, value: Float, maxTiltDeg: UInt8 = 0,
                        maxTiltEverDeg: UInt8 = 0, minHeightM: Float = 0,
                        minClimbMps: Float = 0, untilOn: Bool = false,
                        untilTiltDeg: UInt8 = 0, untilMaxDelayS: Float = 0) -> Bool {
        acceptsValue(mode: mode, value: value)
            && (!isAscent(mode)
                || (acceptsTilt(maxTiltDeg)
                    && acceptsTiltEver(maxTiltEverDeg, whenItFires: maxTiltDeg)
                    && acceptsMinHeight(minHeightM)
                    && acceptsMinClimb(minClimbMps)
                    && (!untilOn
                        || (acceptsUntilTilt(untilTiltDeg, whenItFires: maxTiltDeg)
                            && acceptsUntilMaxDelay(untilMaxDelayS, delay: value)))))
    }

    /// `accepts` for one channel as sendPyroConfig takes it (enabled or not).
    static func accepts(_ ch: PyroChannelConfig) -> Bool {
        accepts(mode: ch.mode, value: ch.value, maxTiltDeg: ch.maxTiltDeg,
                maxTiltEverDeg: ch.maxTiltEverDeg, minHeightM: ch.minHeightM,
                minClimbMps: ch.minClimbMps, untilOn: ch.untilOn,
                untilTiltDeg: ch.untilTiltDeg, untilMaxDelayS: ch.untilMaxDelayS)
    }

    /// Whether delay until goes on the wire for this channel: an ascent mode
    /// with it on. Every other channel sends 0 and 0.
    static func sendsUntil(_ ch: PyroChannelConfig) -> Bool {
        isAscent(ch.mode) && ch.untilOn
    }

    /// The max delay to start from when delay until is switched on: the one
    /// held (10 s unless changed), or the channel's delay when that is later.
    static func untilMaxDelayStart(_ held: Float, delay: Float) -> Float {
        guard let heldMs = millis(held), let delayMs = millis(delay) else { return held }
        return heldMs < delayMs ? delay : held
    }

    /// The trigger value's half of `accepts`, the tilt limits aside: the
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

    /// The max tilt when it fires range the rocket accepts, for an ascent
    /// channel.
    static let tiltRangeText =
        "The rocket accepts \(minTiltDegrees) to \(maxTiltDegrees)\u{00B0}."

    /// The max tilt since launch range the rocket accepts, for an ascent
    /// channel whose max tilt when it fires is `whenItFires` as entered (nil:
    /// the text is not a number, shown as 1). It starts there, never under 1.
    static func tiltEverRangeText(whenItFires: UInt8?) -> String {
        let floor = max(whenItFires ?? minTiltDegrees, minTiltDegrees)
        return "The rocket accepts \(floor) to \(maxTiltEverDegrees)\u{00B0}."
    }

    /// The line under the predicted tilt.
    static let untilTiltHelpText =
        "Fires once the tilt predicted \(Int(forecastSeconds)) s ahead reaches this."

    /// The line under the max delay.
    static let untilMaxDelayHelpText = "Fires at this time if the tilt never gets there."

    /// The trigger value field's label. With delay until on, an ascent
    /// channel's delay is the earliest it can fire (owner 2026-12-06: entered
    /// as a "Min time").
    static func valueLabel(mode: UInt8, untilOn: Bool) -> String {
        if isAltitude(mode) { return "Altitude AGL" }
        return isAscent(mode) && untilOn ? "Min time" : "Delay"
    }

    /// The line under the trigger value field.
    static func triggerHelp(mode: UInt8, untilOn: Bool) -> String {
        let from: String
        switch mode {
        case modeAltitudeOnDescent: return "Fires when the rocket descends through this altitude (AGL)."
        case modeTimeAfterLaunch: from = "launch"
        case modeTimeAfterBurnout: from = "the first burnout"
        default: return "Fires this many seconds after apogee."
        }
        return untilOn ? "Fires no sooner than this many seconds after \(from)."
                       : "Fires this many seconds after \(from)."
    }

    /// The predicted tilt range the rocket accepts, for an ascent channel
    /// whose max tilt when it fires is `whenItFires` as entered (nil: the
    /// text is not a number, shown as 45). It ends there, held to 1-45.
    static func untilTiltRangeText(whenItFires: UInt8?) -> String {
        let ceiling = min(max(whenItFires ?? maxTiltDegrees, untilTiltLowDeg), maxTiltDegrees)
        return "The rocket accepts \(untilTiltLowDeg) to \(ceiling)\u{00B0}."
    }

    /// The max delay range the rocket accepts, for an ascent channel whose
    /// delay is `delay` as entered (nil: the text is not a number, shown as
    /// 0), in the Delay field's format. It starts there, held to 0-60 s.
    static func untilMaxDelayRangeText(delay: Float?) -> String {
        let floor = min(max(delay.flatMap { $0.isFinite ? $0 : nil } ?? 0, 0), maxAscentDelaySeconds)
        return "The rocket accepts \(untilMaxDelayText(floor)) to "
            + "\(untilMaxDelayText(maxAscentDelaySeconds)) s."
    }

    /// A max delay as an editor shows it: seconds to two decimals, as the
    /// ascent Delay field shows its delay. Also the field's placeholder.
    static func untilMaxDelayText(_ seconds: Float) -> String {
        String(format: "%.2f", seconds)
    }

    /// The max delay a pyro editor would send for its text field, seconds, or
    /// nil when the text is not a finite number. Text left as it was loaded
    /// keeps the stored value, as `valueToSend` does (the field shows two
    /// decimals). One outside the range is returned as entered, so the field
    /// and the profile agree and the range caption turns red.
    static func untilMaxDelayToSend(text: String, loadedText: String, loadedValue: Float) -> Float? {
        displayedToSend(text: text, loadedText: loadedText, loadedValue: loadedValue) { $0 }
    }

    /// The min height range the rocket accepts, in the display unit. The low
    /// end is rounded UP and the high end DOWN, so both numbers shown are
    /// themselves accepted (3 m is 9.8 ft, shown as 10; 10000 m is 32808.4 ft,
    /// shown as 32808).
    static func minHeightRangeText(unitSystem: UnitSystem) -> String {
        let low = UnitFormatter.metersToDisplay(Double(ascentMinHeightLowM), system: unitSystem)
        let high = UnitFormatter.metersToDisplay(Double(ascentMinHeightHighM), system: unitSystem)
        return "The rocket accepts \(Int(low.rounded(.up))) to \(Int(high.rounded(.down))) "
            + "\(UnitFormatter.altitudeUnit(unitSystem))."
    }

    /// The min climb rate range the rocket accepts, in the display unit,
    /// rounded inward as the height's is.
    static func minClimbRangeText(unitSystem: UnitSystem) -> String {
        let low = UnitFormatter.mpsToDisplay(Double(ascentMinClimbLowMps), system: unitSystem)
        let high = UnitFormatter.mpsToDisplay(Double(ascentMinClimbHighMps), system: unitSystem)
        return "The rocket accepts \(Int(low.rounded(.up))) to \(Int(high.rounded(.down))) "
            + "\(UnitFormatter.speedUnit(unitSystem))."
    }

    /// A min height above the pad as an editor shows it: whole units of the
    /// display unit (15 m is "49" ft). Also the field's placeholder, from the
    /// default.
    static func minHeightText(_ meters: Float, unitSystem: UnitSystem) -> String {
        String(format: "%.0f", UnitFormatter.metersToDisplay(Double(meters), system: unitSystem))
    }

    /// A min climb rate as an editor shows it, whole units of the display
    /// unit (15 m/s is "49" ft/s).
    static func minClimbText(_ mps: Float, unitSystem: UnitSystem) -> String {
        String(format: "%.0f", UnitFormatter.mpsToDisplay(Double(mps), system: unitSystem))
    }

    /// The min height a pyro editor would send for its text field, meters,
    /// or nil when the text is not a finite number. Text left as it was
    /// loaded keeps the stored value, as `valueToSend` does for an altitude:
    /// the field shows whole units, so 15 m shown as "49" ft would come back
    /// as 14.94 m. One outside the range is returned as entered, so the field
    /// and the profile agree and the range caption turns red.
    static func minHeightToSend(text: String, unitSystem: UnitSystem,
                                loadedText: String, loadedValue: Float) -> Float? {
        displayedToSend(text: text, loadedText: loadedText, loadedValue: loadedValue) {
            UnitFormatter.displayToMeters($0, system: unitSystem)
        }
    }

    /// The min climb rate a pyro editor would send for its text field, m/s,
    /// or nil, by the height's rule.
    static func minClimbToSend(text: String, unitSystem: UnitSystem,
                               loadedText: String, loadedValue: Float) -> Float? {
        displayedToSend(text: text, loadedText: loadedText, loadedValue: loadedValue) {
            UnitFormatter.displayToMps($0, system: unitSystem)
        }
    }

    private static func displayedToSend(text: String, loadedText: String, loadedValue: Float,
                                        toCanonical: (Double) -> Double) -> Float? {
        if text == loadedText { return loadedValue }
        let trimmed = text.trimmingCharacters(in: .whitespaces)
            .replacingOccurrences(of: ",", with: ".")
        guard let entered = Double(trimmed), entered.isFinite else { return nil }
        let canonical = Float(toCanonical(entered))
        return canonical.isFinite ? canonical : nil
    }

    /// The one line under an ascent channel's settings. It states no
    /// numbers: the rows above it show the channel's own limits and what
    /// the rocket accepts, so a value here could only disagree with them.
    static let ascentHelpText = "Fires only before apogee, and only if the rocket stays within every limit above."

    /// The first enabled channel of these four that fails, 1-4, or nil.
    static func firstRefused(_ channels: [PyroChannelConfig]) -> Int? {
        channels.firstIndex { $0.enabled && !accepts($0) }.map { $0 + 1 }
    }

    /// Whether any enabled channel fails. A config with one is not sent: the
    /// rocket would refuse the whole frame and keep what it holds.
    static func anyRefused(_ channels: [PyroChannelConfig]) -> Bool {
        firstRefused(channels) != nil
    }

    /// The sync state's reason when the pyro config is held back.
    static func notSentText(channel: Int) -> String {
        "Pyro settings not sent: channel \(channel)'s trigger is outside what the rocket accepts. "
            + "Change it in the rocket's settings."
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

    /// The tilt limit a pyro editor would send for its text field (the max
    /// tilt when it fires, or the max tilt since launch), whole degrees, or
    /// nil when the text is not a number (the stored one stays, as for the
    /// value). Rounded to the nearest degree and held to the byte the frame
    /// carries; one outside the range the rocket accepts is returned as
    /// entered, so the field and the profile agree and the range caption
    /// turns red.
    static func tiltToSend(text: String) -> UInt8? {
        let trimmed = text.trimmingCharacters(in: .whitespaces)
            .replacingOccurrences(of: ",", with: ".")
        guard let entered = Double(trimmed), entered.isFinite else { return nil }
        let whole = entered.rounded()
        if whole <= 0 { return 0 }
        if whole >= 255 { return 255 }
        return UInt8(whole)
    }

    /// Seconds after apogee: one decimal, and a second when the value has one
    /// ("1.0", "0.25"). Rounded to one, the question before a move would name
    /// another delay than the one that is sent.
    static func delayText(_ value: Float) -> String {
        let text = String(format: "%.2f", value)
        return text.hasSuffix("0") ? String(text.dropLast()) : text
    }

    /// A channel's trigger in a few words, for the dashboard tiles. Time after
    /// apogee is `delayText`; an ascent delay has two decimals, as the rocket
    /// reads it back ("1.25s after burnout").
    static func triggerDescription(mode: UInt8, value: Float, unitSystem: UnitSystem) -> String {
        switch mode {
        case modeTimeAfterApogee:
            return "\(delayText(value))s after apogee"
        case modeAltitudeOnDescent:
            // Stored in meters, shown in the display unit.
            let alt = UnitFormatter.metersToDisplay(Double(value), system: unitSystem)
            // AGL: every height of a pyro channel is above the pad (docs/glossary.md).
            return String(format: "%.0f%@ AGL on descent", alt, UnitFormatter.altitudeUnit(unitSystem))
        case modeTimeAfterLaunch:
            return String(format: "%.2fs after launch", value)
        case modeTimeAfterBurnout:
            return String(format: "%.2fs after burnout", value)
        default:
            return "Unknown trigger (mode \(mode))"
        }
    }
}

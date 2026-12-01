package com.tinkerbug.tinkerrocket.protocol

import java.util.Locale
import kotlin.math.ceil

/**
 * #1775: the check the flight computer and the out computer apply to an
 * enabled pyro channel's trigger (firmware `PyroConfigGate.h`; iOS
 * `PyroTriggerRule`). The rocket refuses a cmd-34 config that fails it and
 * keeps the one it holds; the app checks it first, so a value the rocket would
 * refuse is neither stored in the profile from a field nor sent.
 *
 * - Time after apogee (mode 0): 0 to 120 s. A delay that outlasts the descent
 *   never fires, since the flight computer services the triggers only in
 *   flight.
 * - Altitude on descent (mode 1): at least 30 m above the pad. At 0 m or below
 *   a channel fires at touchdown or never.
 * - Time after launch (mode 2) and time after burnout (mode 3), the ascent
 *   modes (staging, air start): 0 to 60 s, and the channel's tilt lockout 1
 *   to 45 deg. 0 is the "not set" an app that predates the ascent modes
 *   sends, and an ascent channel with no lockout would light a motor at any
 *   attitude, so the rocket refuses it rather than fly a default.
 * - The value must be finite, and the mode 0 to 3.
 *
 * A disabled channel is never checked: the rocket never reads its trigger.
 * `:app` has no test source set, so the field's parse and the range text live
 * here too.
 */
public object PyroTriggerRule {
    public const val MAX_DELAY_S: Float = 120f
    public const val MIN_ALTITUDE_M: Float = 30f

    // The ascent modes (firmware PYRO_ASCENT_MAX_DELAY_S /
    // PYRO_ASCENT_MAX_TILT_DEG). 60 s is past apogee on any flight these
    // boards fly, and an ascent channel never fires after apogee, so a longer
    // delay could only lock the channel out; it also refuses a millisecond
    // value typed as seconds.
    public const val MAX_ASCENT_DELAY_S: Float = 60f
    public const val MIN_TILT_DEG: Int = 1
    public const val MAX_TILT_DEG: Int = 45
    /** A new channel's tilt lockout, and an old profile's (no key). */
    public const val DEFAULT_MAX_TILT_DEG: Int = 20

    // The ascent lockouts that are NOT settings (owner's decision 2026-11-30:
    // hard constraints; firmware PYRO_ASCENT_MIN_HEIGHT_M /
    // PYRO_ASCENT_MIN_SPEED_UP_MPS). For the editor's explanation only: the
    // rocket checks them when the delay runs out.
    public const val ASCENT_MIN_HEIGHT_M: Float = 15f
    public const val ASCENT_MIN_CLIMB_MPS: Float = 15f

    // The trigger modes (firmware `PyroTriggerMode`). 0 and 1 are recovery
    // events; 2 and 3 fire before apogee, never after.
    public const val MODE_TIME_AFTER_APOGEE: Int = 0
    public const val MODE_ALTITUDE_ON_DESCENT: Int = 1
    public const val MODE_TIME_AFTER_LAUNCH: Int = 2
    public const val MODE_TIME_AFTER_BURNOUT: Int = 3

    private const val FEET_PER_METER: Double = 1.0 / 0.3048

    /** An ascent mode (staging, air start): not a deployment, and the only
     *  modes that read the tilt lockout. */
    public fun isAscent(mode: Int): Boolean =
        mode == MODE_TIME_AFTER_LAUNCH || mode == MODE_TIME_AFTER_BURNOUT

    /** A mode whose value is seconds (every mode but altitude on descent). */
    public fun isTime(mode: Int): Boolean = mode != MODE_ALTITUDE_ON_DESCENT

    /** Whether the trigger value alone passes, for its mode; `value` in
     *  seconds (modes 0, 2, 3) or meters (mode 1). An ascent channel also
     *  needs its tilt lockout ([acceptsTilt]). */
    public fun acceptsValue(mode: Int, value: Float): Boolean {
        if (!value.isFinite()) return false
        return when (mode) {
            MODE_TIME_AFTER_APOGEE -> value >= 0f && value <= MAX_DELAY_S
            MODE_ALTITUDE_ON_DESCENT -> value >= MIN_ALTITUDE_M
            MODE_TIME_AFTER_LAUNCH, MODE_TIME_AFTER_BURNOUT -> value >= 0f && value <= MAX_ASCENT_DELAY_S
            else -> false
        }
    }

    /** Whether an ascent channel's tilt lockout passes: 1 to 45 whole deg. */
    public fun acceptsTilt(maxTiltDeg: Int): Boolean = maxTiltDeg in MIN_TILT_DEG..MAX_TILT_DEG

    /** Whether an enabled channel with this trigger passes. [maxTiltDeg] is
     *  read only for an ascent mode; the firmware's default of 0 ("no ascent
     *  settings") refuses one. */
    public fun accepts(mode: Int, value: Float, maxTiltDeg: Int = 0): Boolean =
        acceptsValue(mode, value) && (!isAscent(mode) || acceptsTilt(maxTiltDeg))

    /** The first enabled channel that fails, 1-4, or null. */
    public fun firstRefused(channels: List<PyroChannelConfig>): Int? =
        channels.indexOfFirst { it.enabled && !accepts(it.mode, it.value, it.maxTiltDeg) }
            .takeIf { it >= 0 }?.plus(1)

    /** Whether any enabled channel fails. Such a config is not sent: the
     *  rocket would refuse the whole frame and keep what it holds. */
    public fun anyRefused(channels: List<PyroChannelConfig>): Boolean = firstRefused(channels) != null

    /** The whole-profile push's status when it held the pyro config back. */
    public fun notSentText(channel: Int): String =
        "Pyro settings not sent: channel $channel's trigger is outside what the rocket accepts, " +
            "so it kept its own. Everything else was sent."

    /** A field's text as a number, or null. `toFloatOrNull()` alone takes
     *  "NaN" and "Infinity", and an overflowing literal comes back infinite.
     *  A comma is read as the decimal point, as a comma-decimal keyboard
     *  types it. */
    public fun entry(text: String): Float? =
        text.trim().replace(',', '.').toFloatOrNull()?.takeIf { it.isFinite() }

    /** The tilt field's text as whole degrees, or null (nothing stored). A
     *  fraction is not a whole degree, so it is not stored as one; a number
     *  past the u8 the frame carries is clamped to it (#1054), so the field
     *  shows what would be sent, and the range text turns red. */
    public fun tiltEntry(text: String): Int? =
        entry(text)?.takeIf { it == kotlin.math.floor(it) }?.coerceIn(0f, 255f)?.toInt()

    /** The range the rocket accepts, in the display unit. The altitude is
     *  rounded UP, so the number shown is itself accepted (30 m is 98.4 ft,
     *  and 98 ft is under it). */
    public fun rangeText(mode: Int, imperial: Boolean): String = when (mode) {
        MODE_TIME_AFTER_APOGEE -> "The rocket accepts 0 to ${MAX_DELAY_S.toInt()} s."
        MODE_ALTITUDE_ON_DESCENT -> if (imperial) {
            "The rocket accepts ${ceil(MIN_ALTITUDE_M * FEET_PER_METER).toInt()} ft or more."
        } else {
            "The rocket accepts ${ceil(MIN_ALTITUDE_M.toDouble()).toInt()} m or more."
        }
        MODE_TIME_AFTER_LAUNCH, MODE_TIME_AFTER_BURNOUT ->
            "The rocket accepts 0 to ${MAX_ASCENT_DELAY_S.toInt()} s."
        else -> "Choose a trigger."
    }

    /** An ascent channel's tilt range. */
    public fun tiltRangeText(): String = "The rocket accepts $MIN_TILT_DEG to $MAX_TILT_DEG°."

    /**
     * What an ascent channel does, for the editor (firmware
     * PyroAscentPolicy.h), the display unit first. The floors are whole
     * numbers in either unit (15 m is 49.2 ft, shown as 49).
     */
    public fun ascentExplanation(imperial: Boolean): String {
        val height = ASCENT_MIN_HEIGHT_M.toInt()
        val climb = ASCENT_MIN_CLIMB_MPS.toInt()
        val heightFt = (ASCENT_MIN_HEIGHT_M * FEET_PER_METER).toInt()
        val climbFt = (ASCENT_MIN_CLIMB_MPS * FEET_PER_METER).toInt()
        val floors = if (imperial) {
            "at least $heightFt ft ($height m) above the pad and climbing at $climbFt ft/s ($climb m/s) or more"
        } else {
            "at least $height m ($heightFt ft) above the pad and climbing at $climb m/s ($climbFt ft/s) or more"
        }
        return "Staging / air start. Fires only before apogee, and only if the rocket is $floors " +
            "when the delay runs out. If the nose tilts more than the max tilt from vertical at any " +
            "time after launch, this channel will not fire this flight."
    }

    /**
     * The dashboard tile's trigger line (iOS `triggerDescription`). Time
     * after apogee keeps its one decimal; an ascent delay has two, as the
     * rocket reads it back. [altitude] formats a mode-1 height in the display
     * unit, with no space before the unit ("150m"). A mode the rocket does
     * not define reads as altitude, as it always has.
     */
    public fun triggerText(mode: Int, value: Float, altitude: (Float) -> String): String = when (mode) {
        MODE_TIME_AFTER_APOGEE -> String.format(Locale.ROOT, "%.1fs after apogee", value)
        MODE_TIME_AFTER_LAUNCH -> String.format(Locale.ROOT, "%.2fs after launch", value)
        MODE_TIME_AFTER_BURNOUT -> String.format(Locale.ROOT, "%.2fs after burnout", value)
        else -> "${altitude(value)} on descent"
    }
}

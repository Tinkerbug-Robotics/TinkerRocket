package com.tinkerbug.tinkerrocket.protocol

import java.util.Locale
import kotlin.math.ceil
import kotlin.math.floor
import kotlin.math.roundToLong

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
 *   modes (staging, air start): 0 to 60 s, and the channel's two tilt
 *   limits. The max tilt when it fires, 1 to 45 deg: 0 is the "not set" an
 *   app that predates the ascent modes sends, and an ascent channel with no
 *   limit would light a motor at any attitude, so the rocket refuses it
 *   rather than fly a default. The max tilt since launch, from the channel's
 *   tilt when it fires up to 90 deg. The rocket also takes 0 there, as the
 *   "not given" of a frame from before it (it then latches the tilt when it
 *   fires), but this app always sends a real value, so the app refuses 0.
 *   And the channel's two floors, read when the delay runs out: a min height
 *   above the pad of 3 to 10000 m and a min climb rate of 3 to 1000 m/s,
 *   both finite. The rocket takes 0 for either as "not given" (15, the old
 *   fixed floor); this app always sends a real value, so it refuses 0.
 *   And, only while the channel's "Delay until predicted tilt" is on, its
 *   predicted tilt, 1 deg to the channel's own tilt when it fires, and its
 *   max delay, from the channel's delay to 60 s, both on the delay's clock
 *   in whole milliseconds. Off, neither is read (the rocket gets 0 and 0).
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
    // PYRO_ASCENT_MAX_TILT_DEG / PYRO_ASCENT_MAX_TILT_EVER_DEG). 60 s is past
    // apogee on any flight these boards fly, and an ascent channel never fires
    // after apogee, so a longer delay could only lock the channel out; it also
    // refuses a millisecond value typed as seconds.
    public const val MAX_ASCENT_DELAY_S: Float = 60f
    public const val MIN_TILT_DEG: Int = 1
    /** The max tilt when it fires: above 45 deg a motor lit would drive the
     *  vehicle more sideways than up. */
    public const val MAX_TILT_DEG: Int = 45
    /** A new channel's max tilt when it fires, and an old profile's (no key). */
    public const val DEFAULT_MAX_TILT_DEG: Int = 20
    /** The max tilt since launch: 90 deg is the nose level, and a rocket
     *  that has been past it has turned over. Its smallest is the channel's
     *  own tilt when it fires. */
    public const val MAX_TILT_EVER_DEG: Int = 90
    /** A new channel's max tilt since launch, and an old profile's (no key). */
    public const val DEFAULT_MAX_TILT_EVER_DEG: Int = 60

    // The ascent floors, each channel's own (owner, 2026-12-06; firmware
    // PyroConfigGate.h): when the delay runs out the rocket must be at least
    // the min height above the pad and climbing at the min climb rate or
    // more, or the channel never fires that flight.
    public const val MIN_ASCENT_HEIGHT_M: Float = 3f
    public const val MAX_ASCENT_HEIGHT_M: Float = 10000f
    public const val MIN_ASCENT_CLIMB_MPS: Float = 3f
    public const val MAX_ASCENT_CLIMB_MPS: Float = 1000f
    /** A new channel's min height, and an old profile's (no key): the fixed
     *  floor every ascent channel had before it was a setting. */
    public const val DEFAULT_ASCENT_MIN_HEIGHT_M: Float = 15f
    /** A new channel's min climb rate, and an old profile's (no key). */
    public const val DEFAULT_ASCENT_MIN_CLIMB_MPS: Float = 15f

    // Delay until predicted tilt (owner, 2026-12-06; firmware
    // PyroConfigGate.h, PYRO_ASCENT_FORECAST_S): the channel's delay becomes
    // the earliest it fires, and from then it waits until the tilt the rocket
    // predicts FORECAST_S ahead reaches the predicted tilt, or until the max
    // delay (the delay's own clock), whichever comes first. The predicted
    // tilt runs from 1 deg to the channel's own tilt when it fires; the max
    // delay from the channel's delay to MAX_ASCENT_DELAY_S. Off by default.
    /** A channel's predicted tilt when "Delay until predicted tilt" is first
     *  switched on, and an old profile's (no key). */
    public const val DEFAULT_UNTIL_TILT_DEG: Int = 10
    /** The smallest predicted tilt: 0 on the wire is "off". */
    public const val MIN_UNTIL_TILT_DEG: Int = 1
    /** A channel's max delay, and an old profile's (no key). Switched on with
     *  a delay later than it, it starts at the delay instead
     *  ([untilMaxDelayOnSwitch]). */
    public const val DEFAULT_UNTIL_MAX_DELAY_S: Float = 10f
    /** How far ahead the rocket predicts the tilt (PYRO_ASCENT_FORECAST_S). */
    public const val FORECAST_S: Float = 3f
    /** The latest max delay on the wire, ms: MAX_ASCENT_DELAY_S. */
    private const val MAX_UNTIL_MS: Long = 60_000L

    // The trigger modes (firmware `PyroTriggerMode`). 0 and 1 are recovery
    // events; 2 and 3 fire before apogee, never after.
    public const val MODE_TIME_AFTER_APOGEE: Int = 0
    public const val MODE_ALTITUDE_ON_DESCENT: Int = 1
    public const val MODE_TIME_AFTER_LAUNCH: Int = 2
    public const val MODE_TIME_AFTER_BURNOUT: Int = 3

    /** What the menu calls them; index = mode. */
    public val MODE_NAMES: List<String> =
        listOf("Time after apogee", "Altitude on descent", "Time after launch", "Time after burnout")

    private const val FEET_PER_METER: Double = 1.0 / 0.3048

    /** An ascent mode (staging, air start): not a deployment, and the only
     *  modes that read the two tilt limits and the two floors. */
    public fun isAscent(mode: Int): Boolean =
        mode == MODE_TIME_AFTER_LAUNCH || mode == MODE_TIME_AFTER_BURNOUT

    /** A mode whose value is seconds (every mode but altitude on descent). */
    public fun isTime(mode: Int): Boolean = mode != MODE_ALTITUDE_ON_DESCENT

    /** Whether the trigger value alone passes, for its mode; `value` in
     *  seconds (modes 0, 2, 3) or meters (mode 1). An ascent channel also
     *  needs its two tilt limits ([acceptsTilt], [acceptsTiltEver]), its two
     *  floors ([acceptsMinHeight], [acceptsMinClimb]) and, with "Delay until
     *  predicted tilt" on, its predicted tilt and max delay
     *  ([acceptsUntilTilt], [acceptsUntilMaxDelay]). */
    public fun acceptsValue(mode: Int, value: Float): Boolean {
        if (!value.isFinite()) return false
        return when (mode) {
            MODE_TIME_AFTER_APOGEE -> value >= 0f && value <= MAX_DELAY_S
            MODE_ALTITUDE_ON_DESCENT -> value >= MIN_ALTITUDE_M
            MODE_TIME_AFTER_LAUNCH, MODE_TIME_AFTER_BURNOUT -> value >= 0f && value <= MAX_ASCENT_DELAY_S
            else -> false
        }
    }

    /** Whether an ascent channel's max tilt when it fires passes: 1 to 45
     *  whole deg. The rocket reads it when the delay runs out (and while the
     *  channel waits its turn, up to about 0.5 s); over it then, the channel
     *  never fires that flight. */
    public fun acceptsTilt(maxTiltDeg: Int): Boolean = maxTiltDeg in MIN_TILT_DEG..MAX_TILT_DEG

    /** Whether an ascent channel's max tilt since launch passes: from its own
     *  tilt when it fires ([maxTiltDeg]), and at least 1, up to 90 whole deg.
     *  Latched: once the nose passes it after launch, the channel never fires
     *  that flight. The rocket also takes 0 (a frame from before it); this
     *  app always sends a real value, so it refuses 0. */
    public fun acceptsTiltEver(maxTiltEverDeg: Int, maxTiltDeg: Int): Boolean =
        maxTiltEverDeg >= MIN_TILT_DEG && maxTiltEverDeg >= maxTiltDeg && maxTiltEverDeg <= MAX_TILT_EVER_DEG

    /** Whether an ascent channel's min height above the pad passes: 3 to
     *  10000 m, finite. The rocket reads it when the delay runs out. */
    public fun acceptsMinHeight(minHeightM: Float): Boolean =
        minHeightM.isFinite() && minHeightM >= MIN_ASCENT_HEIGHT_M && minHeightM <= MAX_ASCENT_HEIGHT_M

    /** Whether an ascent channel's min climb rate passes: 3 to 1000 m/s,
     *  finite. The rocket reads it when the delay runs out. */
    public fun acceptsMinClimb(minClimbMps: Float): Boolean =
        minClimbMps.isFinite() && minClimbMps >= MIN_ASCENT_CLIMB_MPS && minClimbMps <= MAX_ASCENT_CLIMB_MPS

    /** A time in seconds as the rocket counts it, whole milliseconds
     *  (firmware `pyroAscentDelayMs`, which rounds `delay_s × 1000`), or null
     *  when it is not finite. The delay and the max delay are compared on this
     *  one clock, and the max delay crosses the wire so. */
    public fun delayMs(seconds: Float): Long? =
        if (seconds.isFinite()) (seconds.toDouble() * 1000.0).roundToLong() else null

    /** Whether an ascent channel's predicted tilt passes, with "Delay until
     *  predicted tilt" on: 1 whole deg up to the channel's own max tilt when
     *  it fires ([maxTiltDeg]). The forecast runs ahead of the tilt checked
     *  when it fires, so a wait for more could end with the nose already
     *  past that limit. */
    public fun acceptsUntilTilt(untilTiltDeg: Int, maxTiltDeg: Int): Boolean =
        untilTiltDeg >= MIN_UNTIL_TILT_DEG && untilTiltDeg <= maxTiltDeg

    /** Whether an ascent channel's max delay passes, with "Delay until
     *  predicted tilt" on: from the channel's delay ([delayS]) up to 60 s,
     *  both in whole milliseconds as the rocket compares them. A max delay
     *  before the delay could never end the wait. Not finite: refused. */
    public fun acceptsUntilMaxDelay(untilMaxDelayS: Float, delayS: Float): Boolean {
        val ms = delayMs(untilMaxDelayS) ?: return false
        val delay = delayMs(delayS) ?: return false
        return ms >= delay && ms <= MAX_UNTIL_MS
    }

    /** Whether an enabled channel with this trigger passes. [maxTiltDeg] (the
     *  max tilt when it fires), [maxTiltEverDeg] (the max tilt since launch),
     *  [minHeightM] and [minClimbMps] are read only for an ascent mode, which
     *  needs all four; the defaults of 0 ("no ascent settings") refuse one.
     *  [untilTiltDeg] and [untilMaxDelayS] are read only for an ascent mode
     *  with [untilTiltOn] ("Delay until predicted tilt"); off by default. */
    public fun accepts(
        mode: Int,
        value: Float,
        maxTiltDeg: Int = 0,
        maxTiltEverDeg: Int = 0,
        minHeightM: Float = 0f,
        minClimbMps: Float = 0f,
        untilTiltOn: Boolean = false,
        untilTiltDeg: Int = 0,
        untilMaxDelayS: Float = 0f,
    ): Boolean =
        acceptsValue(mode, value) &&
            (
                !isAscent(mode) ||
                    (
                        acceptsTilt(maxTiltDeg) && acceptsTiltEver(maxTiltEverDeg, maxTiltDeg) &&
                            acceptsMinHeight(minHeightM) && acceptsMinClimb(minClimbMps) &&
                            (
                                !untilTiltOn ||
                                    (
                                        acceptsUntilTilt(untilTiltDeg, maxTiltDeg) &&
                                            acceptsUntilMaxDelay(untilMaxDelayS, value)
                                        )
                                )
                        )
                )

    /** Whether one enabled channel passes, every setting it carries read. */
    public fun accepts(ch: PyroChannelConfig): Boolean =
        accepts(
            ch.mode, ch.value, ch.maxTiltDeg, ch.maxTiltEverDeg, ch.minHeightM, ch.minClimbMps,
            ch.untilTiltOn, ch.untilTiltDeg, ch.untilMaxDelayS,
        )

    /**
     * A channel's max delay as "Delay until predicted tilt" is switched
     * [on]: the one it holds ([DEFAULT_UNTIL_MAX_DELAY_S] for a new channel),
     * or the channel's delay ([delayS]) when that is later, so it starts at a
     * value the rocket takes. Switched off, it is kept as it is.
     */
    public fun untilMaxDelayOnSwitch(on: Boolean, untilMaxDelayS: Float, delayS: Float): Float =
        if (on && delayS.isFinite() && delayS > untilMaxDelayS) delayS else untilMaxDelayS

    /** The first enabled channel that fails, 1-4, or null. */
    public fun firstRefused(channels: List<PyroChannelConfig>): Int? =
        channels.indexOfFirst { it.enabled && !accepts(it) }
            .takeIf { it >= 0 }?.plus(1)

    /** Whether any enabled channel fails. Such a config is not sent: the
     *  rocket would refuse the whole frame and keep what it holds. */
    public fun anyRefused(channels: List<PyroChannelConfig>): Boolean = firstRefused(channels) != null

    /** The sync state's reason when the pyro config is held back. */
    public fun notSentText(channel: Int): String =
        "Pyro settings not sent: channel $channel's trigger is outside what the rocket accepts. " +
            "Change it in the rocket's settings."

    /** A field's text as a number, or null. `toFloatOrNull()` alone takes
     *  "NaN" and "Infinity", and an overflowing literal comes back infinite.
     *  A comma is read as the decimal point, as a comma-decimal keyboard
     *  types it. */
    public fun entry(text: String): Float? =
        text.trim().replace(',', '.').toFloatOrNull()?.takeIf { it.isFinite() }

    /** A tilt field's text (either tilt limit) as whole degrees, or null
     *  (nothing stored). A fraction is not a whole degree, so it is not
     *  stored as one; a number past the u8 the frame carries is clamped to it
     *  (#1054), so the field shows what would be sent, and the range text
     *  turns red. */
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

    /** An ascent channel's max tilt when it fires, its range. */
    public fun tiltRangeText(): String = "The rocket accepts $MIN_TILT_DEG to $MAX_TILT_DEG°."

    /** An ascent channel's max tilt since launch, its range: from the
     *  channel's max tilt when it fires as entered ([maxTiltDeg]; 1 when
     *  there is none, or it is under 1) up to 90°. */
    public fun tiltEverRangeText(maxTiltDeg: Int?): String =
        "The rocket accepts ${(maxTiltDeg ?: MIN_TILT_DEG).coerceAtLeast(MIN_TILT_DEG)} to $MAX_TILT_EVER_DEG°."

    /** An ascent channel's predicted tilt, its range: 1 up to the channel's
     *  max tilt when it fires as entered ([maxTiltDeg]; 1 when there is none,
     *  or it is under 1). */
    public fun untilTiltRangeText(maxTiltDeg: Int?): String =
        "The rocket accepts $MIN_UNTIL_TILT_DEG to " +
            "${(maxTiltDeg ?: MIN_UNTIL_TILT_DEG).coerceAtLeast(MIN_UNTIL_TILT_DEG)}°."

    /** An ascent channel's max delay, its range, in the Delay field's style:
     *  from the channel's delay ([delayS]), rounded UP to 0.01 s so the
     *  number shown is itself accepted, to 60 s ("The rocket accepts 1.25 to
     *  60 s."). A delay outside 0 to 60 s, or not finite, shows that end. */
    public fun untilMaxDelayRangeText(delayS: Float): String {
        val lowMs = (delayMs(delayS) ?: 0L).coerceIn(0L, MAX_UNTIL_MS)
        val low = String.format(Locale.ROOT, "%.2f", ceil(lowMs / 10.0) / 100.0)
            .trimEnd('0').trimEnd('.')
        return "The rocket accepts $low to ${MAX_ASCENT_DELAY_S.toInt()} s."
    }

    /** The line under the predicted tilt field. */
    public val UNTIL_TILT_CAPTION: String =
        "Fires once the tilt predicted ${FORECAST_S.toInt()} s ahead reaches this."

    /** The line under the max delay field. */
    public const val UNTIL_MAX_DELAY_CAPTION: String = "Fires at this time if the tilt never gets there."

    /** The trigger value field's label. With delay until on, an ascent
     *  channel's delay is the earliest it can fire (owner 2026-12-06: entered
     *  as a "Min time"). */
    public fun valueLabel(mode: Int, untilOn: Boolean): String = when {
        !isTime(mode) -> "Altitude AGL"
        isAscent(mode) && untilOn -> "Min time"
        else -> "Delay"
    }

    /** The line under the trigger value field. */
    public fun triggerHelp(mode: Int, untilOn: Boolean): String {
        val from = when (mode) {
            MODE_ALTITUDE_ON_DESCENT -> return "Fires when the rocket descends through this altitude (AGL)."
            MODE_TIME_AFTER_LAUNCH -> "launch"
            MODE_TIME_AFTER_BURNOUT -> "the first burnout"
            else -> return "Fires this many seconds after apogee."
        }
        return if (untilOn) "Fires no sooner than this many seconds after $from."
        else "Fires this many seconds after $from."
    }

    /** An ascent channel's min height range, in the display unit: the
     *  bottom rounded UP and the top DOWN, so both numbers shown are
     *  themselves accepted (3 m is 9.8 ft, shown as 10). */
    public fun minHeightRangeText(imperial: Boolean): String =
        if (imperial) {
            "The rocket accepts ${ceil(MIN_ASCENT_HEIGHT_M * FEET_PER_METER).toInt()} to " +
                "${floor(MAX_ASCENT_HEIGHT_M * FEET_PER_METER).toInt()} ft."
        } else {
            "The rocket accepts ${ceil(MIN_ASCENT_HEIGHT_M.toDouble()).toInt()} to " +
                "${floor(MAX_ASCENT_HEIGHT_M.toDouble()).toInt()} m."
        }

    /** An ascent channel's min climb rate range, in the display unit,
     *  rounded as [minHeightRangeText] is. */
    public fun minClimbRangeText(imperial: Boolean): String =
        if (imperial) {
            "The rocket accepts ${ceil(MIN_ASCENT_CLIMB_MPS * FEET_PER_METER).toInt()} to " +
                "${floor(MAX_ASCENT_CLIMB_MPS * FEET_PER_METER).toInt()} ft/s."
        } else {
            "The rocket accepts ${ceil(MIN_ASCENT_CLIMB_MPS.toDouble()).toInt()} to " +
                "${floor(MAX_ASCENT_CLIMB_MPS.toDouble()).toInt()} m/s."
        }

    /** A min height above the pad as the editor shows it: whole units of
     *  the display unit (15 m is "49" ft; iOS `minHeightText`). */
    public fun minHeightText(minHeightM: Float, imperial: Boolean): String =
        String.format(Locale.ROOT, "%.0f", minHeightM * if (imperial) FEET_PER_METER else 1.0)

    /** A min climb rate as the editor shows it, whole units of the display
     *  unit (15 m/s is "49" ft/s). */
    public fun minClimbText(minClimbMps: Float, imperial: Boolean): String =
        String.format(Locale.ROOT, "%.0f", minClimbMps * if (imperial) FEET_PER_METER else 1.0)

    /** A floor field's text (min height in ft or m, min climb rate in ft/s
     *  or m/s) in canonical meters or m/s, or null (nothing stored): [entry]'s
     *  parse, then the display unit undone. One outside the range is
     *  returned as entered, so the field and the profile agree and the range
     *  text turns red. The field commits only text that changed, so a value
     *  left as loaded keeps the stored one (15 m shown as "49" ft does not
     *  come back as 14.94 m). */
    public fun floorEntry(text: String, imperial: Boolean): Float? =
        entry(text)?.let { if (imperial) (it / FEET_PER_METER).toFloat() else it }?.takeIf { it.isFinite() }

    /**
     * The one line under an ascent channel's settings (iOS `ascentHelpText`).
     * It states no numbers: the rows above it show the channel's own limits
     * and what the rocket accepts, so a value here could only disagree.
     */
    public const val ASCENT_EXPLANATION: String =
        "Fires only before apogee, and only if the rocket stays within every limit above."

    /**
     * Seconds after apogee (iOS `delayText`): one decimal, and a second when
     * the value has one ("1.0", "0.25"). Rounded to one, the question before a
     * move would name another delay than the one that is sent.
     */
    public fun delayText(value: Float): String = formatFixed(value.toDouble(), 2).removeSuffix("0")

    /**
     * The dashboard tile's trigger line (iOS `triggerDescription`). Time
     * after apogee is [delayText]; an ascent delay has two decimals, as the
     * rocket reads it back. [altitude] formats a mode-1 height in the display
     * unit, with no space before the unit ("150m"), and the line says AGL
     * after it: every height of a pyro channel is above the pad
     * (docs/glossary.md). A mode the rocket does not define reads as
     * altitude, as it always has.
     */
    public fun triggerText(mode: Int, value: Float, altitude: (Float) -> String): String = when (mode) {
        MODE_TIME_AFTER_APOGEE -> "${delayText(value)}s after apogee"
        MODE_TIME_AFTER_LAUNCH -> String.format(Locale.ROOT, "%.2fs after launch", value)
        MODE_TIME_AFTER_BURNOUT -> String.format(Locale.ROOT, "%.2fs after burnout", value)
        else -> "${altitude(value)} AGL on descent"
    }
}

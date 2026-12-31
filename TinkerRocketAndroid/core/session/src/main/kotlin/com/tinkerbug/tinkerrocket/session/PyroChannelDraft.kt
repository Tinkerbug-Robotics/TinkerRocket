package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.SyncState
import java.util.Locale
import java.util.UUID

/**
 * What is typed on a pyro channel's page.  Nothing of it reaches the rocket
 * before Save (owner, 2026-12-28; docs/design-language.md, "Commit
 * discipline").  iOS: `PyroChannelDraft`.  The cases both apps are tested
 * against: tests_cpp/fixtures/app_behavior/pyro_channel.json.
 */
public class PyroChannelDraft private constructor(
    /** The rocket's channel, as the page was filled from it. */
    public val stored: PyroChannelConfig,
    /**
     * Whether the rocket's channels are its own.  While nobody has set them
     * they are only the default, and Save makes them the rocket's as shown.
     */
    public val isSet: Boolean,
    private val entry: Entry,
) {
    /** The page's controls, as they stand. */
    private data class Entry(
        val units: UnitSystem,
        val enabled: Boolean,
        val mode: Int,
        val value: String,
        val tilt: String,
        val tiltEver: String,
        val minHeight: String,
        val minClimb: String,
        val untilOn: Boolean,
        val untilTilt: String,
        val untilMax: String,
        /** The max delay its field stands for while it is as the app filled it. */
        val untilMaxHeld: Float,
    )

    public constructor(stored: PyroChannelConfig, isSet: Boolean, units: UnitSystem) :
        this(stored, isSet, filled(stored, units))

    public val units: UnitSystem get() = entry.units
    public val enabled: Boolean get() = entry.enabled
    public val mode: Int get() = entry.mode
    public val value: String get() = entry.value
    public val tilt: String get() = entry.tilt
    public val tiltEver: String get() = entry.tiltEver
    public val minHeight: String get() = entry.minHeight
    public val minClimb: String get() = entry.minClimb
    public val untilOn: Boolean get() = entry.untilOn
    public val untilTilt: String get() = entry.untilTilt
    public val untilMax: String get() = entry.untilMax
    public val isAscent: Boolean get() = PyroTriggerRule.isAscent(mode)

    // ── Edits ────────────────────────────────────────────────────────────

    private fun with(entry: Entry) = PyroChannelDraft(stored, isSet, entry)

    public fun enabled(on: Boolean): PyroChannelDraft = with(entry.copy(enabled = on))
    public fun value(text: String): PyroChannelDraft = with(entry.copy(value = text))
    public fun tilt(text: String): PyroChannelDraft = with(entry.copy(tilt = text))
    public fun tiltEver(text: String): PyroChannelDraft = with(entry.copy(tiltEver = text))
    public fun minHeight(text: String): PyroChannelDraft = with(entry.copy(minHeight = text))
    public fun minClimb(text: String): PyroChannelDraft = with(entry.copy(minClimb = text))
    public fun untilTilt(text: String): PyroChannelDraft = with(entry.copy(untilTilt = text))
    public fun untilMax(text: String): PyroChannelDraft = with(entry.copy(untilMax = text))

    /**
     * Another trigger empties the number: read in its unit, 300 ft would be
     * 91 s.  Back at the rocket's own trigger its number is there again.
     */
    public fun pick(mode: Int): PyroChannelDraft =
        if (mode == this.mode) this
        else with(entry.copy(mode = mode, value = if (mode == stored.mode) valueText(stored.value, mode, units) else ""))

    /**
     * Switched on, the max delay starts at the one held (10 s unless changed),
     * or at the delay entered when that is later.
     */
    public fun until(on: Boolean): PyroChannelDraft {
        val switched = entry.copy(untilOn = on)
        val delay = valueToSend
        if (!on || delay == null) return with(switched)
        val held = untilMaxToSend ?: entry.untilMaxHeld
        val start = PyroTriggerRule.untilMaxDelayOnSwitch(true, held, delay)
        return with(if (start == held) switched else switched.copy(untilMaxHeld = start, untilMax = delayText(start)))
    }

    /**
     * The same numbers in the other unit.  What is as it was filled stays so,
     * and what is no number stays on screen.
     */
    public fun showIn(units: UnitSystem): PyroChannelDraft {
        if (units == this.units) return this
        val imperial = units == UnitSystem.IMPERIAL
        val was = filled(stored, this.units)
        val filled = filled(stored, units)
        return with(
            entry.copy(
                units = units,
                value = when {
                    PyroTriggerRule.isTime(mode) -> value
                    isFilledValue -> filled.value
                    else -> valueToSend?.let { valueText(it, mode, units) } ?: value
                },
                minHeight = if (minHeight == was.minHeight) filled.minHeight
                else minHeightToSend?.let { PyroTriggerRule.minHeightText(it, imperial) } ?: minHeight,
                minClimb = if (minClimb == was.minClimb) filled.minClimb
                else minClimbToSend?.let { PyroTriggerRule.minClimbText(it, imperial) } ?: minClimb,
            ),
        )
    }

    // ── What Save does ───────────────────────────────────────────────────

    /**
     * The channel as Save would store it, null while the rocket would refuse
     * it.  Switched off, only that changes: the rocket's trigger is kept, and a
     * half typed one goes.  So do the limits of a channel that no longer fires
     * on the way up, which has none on the page.
     */
    public val channel: PyroChannelConfig?
        get() {
            if (!enabled) return stored.copy(enabled = false)
            var c = stored.copy(enabled = true, mode = mode, value = valueToSend ?: return null)
            if (isAscent) {
                c = c.copy(
                    maxTiltDeg = PyroTriggerRule.tiltEntry(tilt) ?: return null,
                    maxTiltEverDeg = PyroTriggerRule.tiltEntry(tiltEver) ?: return null,
                    minHeightM = minHeightToSend ?: return null,
                    minClimbMps = minClimbToSend ?: return null,
                    untilTiltOn = untilOn,
                )
                if (untilOn) {
                    c = c.copy(
                        untilTiltDeg = PyroTriggerRule.tiltEntry(untilTilt) ?: return null,
                        untilMaxDelayS = untilMaxToSend ?: return null,
                    )
                }
            }
            return c.takeIf(PyroTriggerRule::accepts)
        }

    /** Whether leaving the page would lose something. */
    public val hasChanges: Boolean
        get() {
            channel?.let { return it != stored }
            val was = filled(stored, units)
            return enabled != was.enabled || mode != was.mode || value != was.value ||
                (isAscent && limits(entry) != limits(was))
        }

    public val canSave: Boolean get() = channel != null && (hasChanges || !isSet)

    private fun limits(e: Entry) =
        listOf(e.tilt, e.tiltEver, e.minHeight, e.minClimb, e.untilOn) +
            if (e.untilOn) listOf(e.untilTilt, e.untilMax) else emptyList()

    // ── Under the fields ─────────────────────────────────────────────────

    /** A range the rocket accepts, and whether the entry is in it. */
    public data class RangeLine(val text: String, val accepted: Boolean)

    private val imperial get() = units == UnitSystem.IMPERIAL

    public val valueRange: RangeLine
        get() {
            val text = PyroTriggerRule.rangeText(mode, imperial)
            val value = valueToSend ?: return RangeLine("Enter a number. $text", false)
            return RangeLine(text, PyroTriggerRule.acceptsValue(mode, value))
        }

    public val tiltRange: RangeLine
        get() = RangeLine(
            PyroTriggerRule.tiltRangeText(),
            PyroTriggerRule.tiltEntry(tilt)?.let(PyroTriggerRule::acceptsTilt) ?: false,
        )

    public val tiltEverRange: RangeLine
        get() {
            val whenItFires = PyroTriggerRule.tiltEntry(tilt)
            return RangeLine(
                PyroTriggerRule.tiltEverRangeText(whenItFires),
                PyroTriggerRule.tiltEntry(tiltEver)
                    ?.let { PyroTriggerRule.acceptsTiltEver(it, whenItFires ?: PyroTriggerRule.MIN_TILT_DEG) } ?: false,
            )
        }

    public val minHeightRange: RangeLine
        get() = RangeLine(
            PyroTriggerRule.minHeightRangeText(imperial), minHeightToSend?.let(PyroTriggerRule::acceptsMinHeight) ?: false,
        )

    public val minClimbRange: RangeLine
        get() = RangeLine(
            PyroTriggerRule.minClimbRangeText(imperial), minClimbToSend?.let(PyroTriggerRule::acceptsMinClimb) ?: false,
        )

    public val untilTiltRange: RangeLine
        get() {
            val whenItFires = PyroTriggerRule.tiltEntry(tilt)
            return RangeLine(
                PyroTriggerRule.untilTiltRangeText(whenItFires),
                PyroTriggerRule.tiltEntry(untilTilt)
                    ?.let { PyroTriggerRule.acceptsUntilTilt(it, whenItFires ?: PyroTriggerRule.MAX_TILT_DEG) } ?: false,
            )
        }

    public val untilMaxRange: RangeLine
        get() {
            val delay = valueToSend ?: 0f
            return RangeLine(
                PyroTriggerRule.untilMaxDelayRangeText(delay),
                untilMaxToSend?.let { PyroTriggerRule.acceptsUntilMaxDelay(it, delay) } ?: false,
            )
        }

    // ── Text and number ──────────────────────────────────────────────────

    // #1775: a number left as it was filled keeps the stored one, which has
    // digits the field does not show.

    private val isFilledValue get() = mode == stored.mode && value == valueText(stored.value, stored.mode, units)

    private val valueToSend: Float?
        get() = when {
            isFilledValue -> stored.value
            PyroTriggerRule.isTime(mode) -> PyroTriggerRule.entry(value)
            else -> PyroTriggerRule.entry(value)?.let { UnitFormatter.altitudeToMeters(it.toDouble(), units).toFloat() }
        }

    private val minHeightToSend: Float?
        get() = if (minHeight == PyroTriggerRule.minHeightText(stored.minHeightM, imperial)) stored.minHeightM
        else PyroTriggerRule.floorEntry(minHeight, imperial)

    private val minClimbToSend: Float?
        get() = if (minClimb == PyroTriggerRule.minClimbText(stored.minClimbMps, imperial)) stored.minClimbMps
        else PyroTriggerRule.floorEntry(minClimb, imperial)

    private val untilMaxToSend: Float?
        get() = if (untilMax == delayText(entry.untilMaxHeld)) entry.untilMaxHeld else PyroTriggerRule.entry(untilMax)

    private companion object {
        fun delayText(value: Float): String = String.format(Locale.ROOT, "%.2f", value)

        /**
         * Time after apogee is [PyroTriggerRule.delayText]; an ascent delay has
         * two decimals, as the rocket reads it back; an altitude is stored in
         * meters and shown whole in the display unit (#160).
         */
        fun valueText(value: Float, mode: Int, units: UnitSystem): String = when {
            PyroTriggerRule.isAscent(mode) -> delayText(value)
            PyroTriggerRule.isTime(mode) -> PyroTriggerRule.delayText(value)
            else -> String.format(Locale.ROOT, "%.0f", UnitFormatter.altitudeValue(value.toDouble(), units))
        }

        fun filled(c: PyroChannelConfig, units: UnitSystem): Entry {
            val imperial = units == UnitSystem.IMPERIAL
            return Entry(
                units = units,
                enabled = c.enabled,
                mode = c.mode,
                value = valueText(c.value, c.mode, units),
                tilt = c.maxTiltDeg.toString(),
                tiltEver = c.maxTiltEverDeg.toString(),
                minHeight = PyroTriggerRule.minHeightText(c.minHeightM, imperial),
                minClimb = PyroTriggerRule.minClimbText(c.minClimbMps, imperial),
                untilOn = c.untilTiltOn,
                untilTilt = c.untilTiltDeg.toString(),
                untilMax = delayText(c.untilMaxDelayS),
                untilMaxHeld = c.untilMaxDelayS,
            )
        }
    }
}

/**
 * What the flight computer has for a pyro channel, as far as the app knows.
 * Only its own report counts: what the app sent is not what the board holds.
 */
public sealed interface PyroHeld {
    /** The trigger, or "Disabled". */
    public data class Holds(val what: String) : PyroHeld

    /** The flight computer is off. */
    public data class LastReported(val what: String) : PyroHeld
    public data object NotConfirmed : PyroHeld
    public data object NoneStored : PyroHeld

    /** Under the channel's settings. */
    public val line: String
        get() = when (this) {
            is Holds -> "The flight computer holds: $what."
            is LastReported -> "The flight computer is off. It last reported: $what."
            NotConfirmed -> "Not confirmed by the flight computer."
            NoneStored -> "The flight computer has no pyro settings stored."
        }

    public companion object {
        public const val DISABLED: String = "Disabled"

        /** [trigger] is the channel's by the board's report. */
        public fun of(
            source: PyroConfigSource, stored: Boolean?, poweredOn: Boolean, enabled: Boolean, trigger: String,
        ): PyroHeld {
            val has = if (enabled) trigger else DISABLED
            return when {
                source == PyroConfigSource.FLIGHT_COMPUTER && stored == false -> NoneStored
                source == PyroConfigSource.FLIGHT_COMPUTER && poweredOn -> Holds(has)
                source != PyroConfigSource.UNKNOWN && !poweredOn -> LastReported(has)
                else -> NotConfirmed
            }
        }

        /** Of [channel], 1 to 4. */
        public fun of(report: RocketConfig, channel: Int, poweredOn: Boolean, units: UnitSystem): PyroHeld {
            val (enabled, mode, value) = report.pyroTrigger(channel)
            return of(
                report.pyroSource, report.pyroStoredOnFlightComputer, poweredOn, enabled,
                UnitFormatter.pyroTrigger(mode, value, units),
            )
        }
    }
}

/** A pyro channel (1 to 4) as the board reports it: whether it is enabled, its mode and its value. */
public fun RocketConfig.pyroTrigger(channel: Int): Triple<Boolean, Int, Float> = when (channel) {
    1 -> Triple(pyro1Enabled, pyro1TriggerMode, pyro1TriggerValue)
    2 -> Triple(pyro2Enabled, pyro2TriggerMode, pyro2TriggerValue)
    3 -> Triple(pyro3Enabled, pyro3TriggerMode, pyro3TriggerValue)
    4 -> Triple(pyro4Enabled, pyro4TriggerMode, pyro4TriggerValue)
    else -> Triple(false, 0, 0f)
}

/** The words of a pyro channel's page, the same on iOS. */
public object PyroChannelText {
    public fun title(channel: Int): String = "CH$channel"

    /** The question before a change is lost. */
    public fun leaveTitle(channel: Int): String = "Save changes to ${title(channel)}?"

    /** There is nothing to save while the entry is not one the rocket accepts. */
    public fun discardTitle(channel: Int): String = "Discard changes to ${title(channel)}?"
    public const val SAVE: String = "Save"
    public const val DISCARD: String = "Discard"
    public const val KEEP_EDITING: String = "Keep Editing"
    public const val TEST: String = "Test This Channel…"

    /** Under the four channels in Settings. */
    public const val SHARED_SWITCH: String =
        "One switch shared by all four channels closes briefly for each firing pulse. " +
            "Check continuity and test-fire before flight."

    public fun leaveMessage(channel: Int, held: PyroHeld?): String = when (held) {
        PyroHeld.Holds(PyroHeld.DISABLED) -> "The flight computer still has ${title(channel)} disabled."
        is PyroHeld.Holds -> "The flight computer still has ${held.what}."
        else -> "They are not saved yet."
    }

    /** On the page while its board is not connected. */
    public fun notConnected(board: String): String =
        "$board is not connected. Save keeps a change on this phone, and it is sent the next time $board is " +
            "connected and powered on."

    /** All four channels go in one message, and the rocket refuses it whole. */
    public fun otherRefused(channel: Int): String =
        "Nothing is sent until ${title(channel)} is changed too: its trigger is outside what the rocket accepts."
}

/** Where the rocket's pyro settings are on the way to its board. */
public sealed interface PyroDelivery {
    /** The flight computer has reported them back. */
    public data object OnBoard : PyroDelivery
    public data object Sending : PyroDelivery

    /** They wait on this phone, and for what. */
    public data class Waiting(val why: String) : PyroDelivery

    /** The rocket would refuse them: they are not sent before that is changed. */
    public data class Refused(val why: String) : PyroDelivery

    public val text: String
        get() = when (this) {
            OnBoard -> "On the Flight Computer"
            Sending -> "Sending to the flight computer…"
            is Waiting -> why
            is Refused -> why
        }

    /** A board's link, while it is connected: how the sync of it stands, and its newest report. */
    public data class Link(val state: SyncState, val report: RocketConfig?)

    public companion object {
        public fun saved(boards: List<String>): String =
            "Saved on this phone. Sent to ${BoardText.names(boards)} the next time " +
                "${if (boards.size == 1) "it is" else "each is"} connected and powered on."
    }
}

/**
 * Where [rocketId]'s pyro settings are on the way to [boards].  Null: there is
 * nothing to say of it, as while nobody has set them.  [link]: a board's own,
 * while it is connected.
 */
public fun RocketProfileStore.pyroDelivery(
    rocketId: UUID,
    boards: List<String>,
    link: (String) -> PyroDelivery.Link?,
    name: (String) -> String,
): PyroDelivery? {
    val settings = settingsOf(rocketId)?.takeIf { ConfigGroup.PYRO in it.ownedGroups } ?: return null
    val waiting = boards.filter { ConfigGroup.PYRO in owedTo(it) }
    if (waiting.isEmpty()) {
        val reports = boards.mapNotNull { link(it)?.report }
        return PyroDelivery.OnBoard.takeIf {
            reports.isNotEmpty() && reports.all {
                it.pyroIsFlightComputerSourced && it.pyroStoredOnFlightComputer == true
            }
        }
    }
    SettingsLimits.notSentText(ConfigGroup.PYRO, settings)?.let { return PyroDelivery.Refused(it) }
    val state = waiting.firstNotNullOfOrNull(link)?.state
        ?: return PyroDelivery.Waiting(PyroDelivery.saved(waiting.map(name)))
    return when (state) {
        is SyncState.WaitingForPower, is SyncState.WaitingInFlight, is SyncState.WaitingForDownload,
        is SyncState.OtherBoard, is SyncState.Failed, SyncState.AsksPyro,
        -> state.text?.let(PyroDelivery::Waiting)
        SyncState.Idle, SyncState.Reading, is SyncState.NeedsRocket, is SyncState.Sending,
        SyncState.ConfirmingPyro, SyncState.Synced,
        -> PyroDelivery.Sending
    }
}

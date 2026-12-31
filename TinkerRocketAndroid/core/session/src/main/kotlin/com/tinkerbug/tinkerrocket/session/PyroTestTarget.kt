package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.combine
import kotlinx.coroutines.flow.distinctUntilChanged
import com.tinkerbug.tinkerrocket.protocol.RadioPyroReport

/**
 * Why no channel can be test fired now.  The button stays then, gray, with the
 * reason (owner, 2026-12-28): the rocket refuses such a test, and over the radio
 * it cannot say so.  iOS twin: PyroTestTarget.swift; both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pyro_test.json.
 */
public enum class PyroTestBlock(private val what: String, private val more: String = "") {
    NOT_CONNECTED("Not connected"),

    /** The rocket is on its own link: see [PyroPathBlock]. */
    SENDING_FILE(PyroPathBlock.SENDING_FILE.text),
    NO_TELEMETRY(PyroPathBlock.NO_TELEMETRY.text),
    POWER_OFF("The flight computer is off"),

    /** Through a base station: it no longer follows the rocket the test is for. */
    OTHER_ROCKET("The base station now follows another rocket"),

    /** Two boards answer to the rocket's ID, and both would fire. */
    SHARED_ID("Two boards may be using this board ID", " — pyro testing is blocked"),
    NOT_HEARD("The base station does not hear this rocket now"),
    FIRING("A channel is firing now"),
    IN_FLIGHT("The rocket is in flight"),

    /** Nothing fires after a landing until the flight computer is restarted. */
    LANDED("The rocket has landed", ". Restart the flight computer to test."),
    SIM_LANDED("The simulated flight has landed", ". Stop the simulation to test."),
    MAG_CALIBRATION("The magnetometer is being calibrated"),
    ;

    /** Under the gray button. */
    public val text: String get() = what + more

    /** When it stops the fire at zero. */
    public val noFireText: String get() = "$what — no fire command sent"

    public companion object {
        /**
         * @param follows whether the base station follows the rocket the test is for.
         * @param heard whether that rocket's frames arrive.
         * @param railOn whether the flight computer is on, which the radio does not say.
         */
        public fun of(
            connected: Boolean,
            relayed: Boolean,
            path: PyroPathBlock?,
            railOn: Boolean,
            follows: Boolean,
            idShared: Boolean,
            heard: Boolean,
            firing: Boolean,
            state: String,
            simulated: Boolean,
        ): PyroTestBlock? = when {
            !connected -> NOT_CONNECTED
            relayed && !follows -> OTHER_ROCKET
            relayed && idShared -> SHARED_ID
            relayed && !heard -> NOT_HEARD
            !relayed && path == PyroPathBlock.SENDING_FILE -> SENDING_FILE
            !relayed && path == PyroPathBlock.NO_TELEMETRY -> NO_TELEMETRY
            !relayed && !railOn -> POWER_OFF
            !relayed && firing -> FIRING
            state == "INFLIGHT" -> IN_FLIGHT
            state == "LANDED" -> if (simulated) SIM_LANDED else LANDED
            state == "MAG_CAL" -> MAG_CALIBRATION
            else -> null
        }
    }
}

/**
 * [DeviceSession.pyroTestBlock] for a screen, emitted only when it changes.
 * With no frames coming the ages move on the session's 2 s tick, so this can be
 * that much behind: a check before sending asks the session.
 */
public fun DeviceSession.pyroTestBlockFlow(boardId: Int?): Flow<PyroTestBlock?> = combine(
    listOf(
        isConnected, telemetry, downloadState, sendsFile, telemetryAgeMs, focusRocketId, remoteRockets, focusedRelayAgeMs,
    ),
) { pyroTestBlock(boardId) }.distinctUntilChanged()

/**
 * The rocket whose channels are shown or tested.  A page keeps it as it was when
 * it was opened: a base station can come to follow another one meanwhile, and
 * what the page says must stay true of the one it names.
 */
public data class PyroRocket(
    /** What its row on the dashboard calls it. */
    val name: String,
    /** The ID a base station follows it by, null on its own link. */
    val boardId: Int?,
    /** Null while the app does not know what is set; [note] says what to do. */
    val channels: List<PyroChannelConfig>?,
    val note: String? = null,
    /** [note] stands out: the board would fire by other settings than its rocket's. */
    val noteWarns: Boolean = false,
) {
    public fun target(channel: Int, units: UnitSystem): PyroTestTarget =
        PyroTestTarget(channel, name, boardId, PyroTestText.setting(channels?.get(channel - 1), units))

    public companion object {
        /**
         * A board that has none stored gives its rocket none, however often it
         * is connected: they must be set there.
         */
        public const val UNKNOWN_NOTE: String =
            "Trigger settings unknown. Connect to this rocket over Bluetooth once to load them, " +
                "or set them in its settings."

        /** A change of them waits on this phone (#2157 GAP-B2). */
        public const val OWED_NOTE: String =
            "The board does not have this rocket's new pyro settings yet, so it would fire by its old ones. " +
                "To send them, connect to it over Bluetooth with the flight computer on."
    }
}

/** What a test fire is for, kept from the tap that opened it. */
public data class PyroTestTarget(
    val channel: Int,
    val rocket: String,
    val boardId: Int?,
    /** What the channel is set to do in flight. */
    val setting: String,
) {
    public val heading: String get() = "$rocket, ${PyroChannelText.title(channel)}"
}

/**
 * What the test screen says after a fire: whether the flight computer says that
 * it fired the channel.  It refuses a fire without a word, and the
 * screen then said only that the command was sent.
 *
 * FIRED means that the pulse went out, not that the charge burned, so it takes
 * the continuity to say more.  Only [FIRED] is green; all others say to treat
 * the charge as live.  A base station whose rocket reports nothing of its
 * charges: [PyroTestFire.Verdict].
 */
public enum class PyroDirectResult {
    /** CONT right before the fire, OPEN after it. */
    FIRED,
    STILL_CONT,
    NOT_CONT_BEFORE,
    NO_READING,
    NOT_REPORTED,

    /**
     * The channel showed FIRED before this fire.  It does until the flight
     * computer restarts, so that says nothing of this one.
     */
    FIRED_EARLIER,
    NO_DATA,
    ;

    public fun text(channel: Int): String {
        val ch = PyroChannelText.title(channel)
        return when (this) {
            FIRED -> "$ch fired and now reads OPEN."
            STILL_CONT -> "$ch fired but still reads CONT. The charge may not have burned: treat it as live."
            NOT_CONT_BEFORE ->
                "$ch fired, but it did not read CONT before the fire. " +
                    "The charge may not have been connected: treat it as live."
            NO_READING -> "$ch fired, but there is no continuity reading after it. Treat the charge as live."
            NOT_REPORTED -> "The flight computer did not report $ch as fired. Treat the charge as live."
            FIRED_EARLIER ->
                "$ch was already FIRED before this test, so the app cannot tell if it fired again. " +
                    "Treat the charge as live."
            NO_DATA -> "No data from the board, so the app cannot tell if $ch fired. Treat the charge as live."
        }
    }

    public companion object {
        /**
         * @param was whether the channel showed FIRED during the countdown.
         * @param now whether it does after the fire.
         * @param before its continuity right before the fire.
         * @param after its continuity now, [PyroContinuity.NO_DATA] once the link is gone or silent.
         */
        public fun of(was: Boolean, now: Boolean, before: PyroContinuity, after: PyroContinuity): PyroDirectResult = when {
            after == PyroContinuity.NO_DATA -> NO_DATA
            !now -> NOT_REPORTED
            before == PyroContinuity.PRESENT && after == PyroContinuity.OPEN -> FIRED
            was -> FIRED_EARLIER
            after == PyroContinuity.PRESENT -> STILL_CONT
            after == PyroContinuity.OPEN -> NOT_CONT_BEFORE
            else -> NO_READING
        }

        /**
         * The same through a base station, by the rocket's last word over the
         * radio ([report]); null when it said nothing, where continuity alone
         * must judge.  Ask only while that rocket's frames arrive.
         */
        public fun relayed(
            channel: Int, was: Boolean, report: RadioPyroReport?, before: PyroContinuity, after: PyroContinuity,
        ): PyroDirectResult? {
            if (report?.isCurrent != true) return null
            return of(was, report.fired(channel), before, if (after == PyroContinuity.NO_DATA) PyroContinuity.UNTESTED else after)
        }
    }
}

/** The words of a test and of a channel's page through a base station, the same on iOS. */
public object PyroTestText {
    /** Under the tiles. */
    public const val BUTTON: String = "Test Pyro Channel…"

    /** Of the page it opens. */
    public const val TITLE: String = "Test Pyro Channel"
    public const val STAND_BACK: String = "Works over the radio: stand back."
    public const val TO_CHANGE: String = "To change this, connect to the rocket over Bluetooth."
    public const val UNKNOWN: String = "Trigger unknown"

    /** At zero, for a rocket that spaces its frames out on the pad. */
    public const val TOO_LONG_AGO: String =
        "The base station did not hear the rocket in the last 3 s — no fire command sent"

    /** The countdown runs only while its stop button can be seen and tapped. */
    public const val COVERED: String = "The app was covered or left, so the countdown stopped — no fire command sent"

    /**
     * Which board fires, for two in one rocket or two rockets of one name; null
     * while that is not known.  A board that nobody gave an ID has 0.
     *
     * @param followed the ID the base station follows, [own] that of the board on this link.
     */
    public fun board(relayed: Boolean, followed: Int?, own: Int?): String? =
        (if (relayed) followed else own)?.takeIf { it > 0 }?.let { "Board ID $it" }

    /**
     * Beside the board that fires, through a base station.  No block: a team
     * shares its rockets, and the owner code keeps strangers out (#2157 T10-S1).
     */
    public const val UNKNOWN_BOARD: String =
        "This board is not in My Devices on this phone. Check that it is your rocket."

    /**
     * @param relayedId the hardware ID the base station has for it, "" while it
     *   does not know, null from an older one: then nothing is said.
     * @param known whether My Devices has a board with that ID.
     * @param shared two boards may be on its board ID, which says so itself.
     */
    public fun isUnknown(relayedId: String?, known: Boolean, shared: Boolean): Boolean =
        !relayedId.isNullOrEmpty() && !known && !shared

    /** As on its tile. */
    public fun trigger(c: PyroChannelConfig?, units: UnitSystem): String = when {
        c == null -> UNKNOWN
        c.enabled -> UnitFormatter.pyroTrigger(c.mode, c.value, units)
        else -> PyroHeld.DISABLED
    }

    /** On the test screen. */
    public fun setting(c: PyroChannelConfig?, units: UnitSystem): String = when {
        c == null -> UNKNOWN
        c.enabled -> "Set to ${trigger(c, units)}"
        else -> "${PyroHeld.DISABLED}. The test fires it anyway."
    }

    /** The settings of a channel that cannot be changed here: label and value. */
    public fun rows(c: PyroChannelConfig, units: UnitSystem): List<Pair<String, String>> {
        if (!c.enabled) return listOf("Enabled" to "No")
        val draft = PyroChannelDraft(c, isSet = true, units)
        val height = UnitFormatter.altitudeUnit(units)
        return buildList {
            add("Enabled" to "Yes")
            add("Trigger" to PyroTriggerRule.MODE_NAMES[c.mode])
            add(
                PyroTriggerRule.valueLabel(c.mode, c.untilTiltOn) to
                    "${draft.value} ${if (PyroTriggerRule.isTime(c.mode)) "s" else height}",
            )
            if (!draft.isAscent) return@buildList
            add("Max tilt since launch" to "${draft.tiltEver}°")
            add("Max tilt when it fires" to "${draft.tilt}°")
            add("Min height AGL" to "${draft.minHeight} $height")
            add("Min climb rate" to "${draft.minClimb} $height/s")
            if (!c.untilTiltOn) return@buildList
            add("Predicted tilt" to "${draft.untilTilt}°")
            add("Max delay" to "${draft.untilMax} s")
        }
    }
}

/**
 * The rocket on [session]'s link: its channels as the board reports them, or
 * through a base station the settings of its own that its board has.  (The active
 * rocket is whichever was last connected over Bluetooth, with three on one base
 * station usually another one.)
 */
public fun FleetManager<DeviceSession>.pyroRocket(
    session: DeviceSession,
    store: RocketProfileStore,
    syncer: ActiveRocketSyncer?,
    nowMs: Long,
): PyroRocket {
    val focus = session.focusRocketId.value
    val rocket = scopedRockets().firstOrNull {
        if (session.isBaseStation) {
            it.key?.rocketId == focus && it.relays.any { path -> path.baseStation.session === session }
        } else {
            (it.direct ?: it.lost)?.session === session
        }
    }
    val name = NamedRow.of(
        scopedRockets(), shownStation(), knownDevices.devices.value, store, syncer, fixes = emptyMap(), phone = null, nowMs,
    ).firstOrNull { it.rocket.id == rocket?.id }?.shortName
        ?: store.rocketOfBoard(session.identity.value.unitId)?.name ?: session.displayName
    if (!session.isBaseStation) {
        val config = session.rocketConfig.value ?: session.configBeforeDrop
        // The limits of a channel come apart, and nothing here shows them.
        return PyroRocket(name, boardId = null, config?.pyroChannels(over = RocketProfile(name = "", createdAtMs = 0, updatedAtMs = 0).pyroChannels))
    }
    fun settings(group: ConfigGroup? = null) = focus?.let { id ->
        val remote = session.remoteRockets.value.firstOrNull { it.rocketId == id }
        store.profileFor(
            networkId = session.identity.value.networkId ?: 0, rocketId = id, name = remote?.unitName,
            knownDevices = knownDevices, group = group, relayedId = remote?.relayedUnitId,
            shared = boardIdShared(session, id),
        )
    }
    settings(ConfigGroup.PYRO)?.let { return PyroRocket(name, focus, it.pyroChannels) }
    // The rocket has some of its own, so its board is owed them.
    val waiting = settings()?.takeIf { ConfigGroup.PYRO in it.ownedGroups }
        ?: return PyroRocket(name, focus, channels = null, note = PyroRocket.UNKNOWN_NOTE)
    return PyroRocket(
        name, focus, channels = null,
        // Connecting to the board does not help while the rocket would refuse them.
        note = SettingsLimits.notSentText(ConfigGroup.PYRO, waiting) ?: PyroRocket.OWED_NOTE,
        // As the pad verdict has it: with no channel on in either, nothing is missing (owner, 2026-12-28).
        noteWarns = PreflightChecklist.enabledPyroChannels(waiting).isNotEmpty() ||
            PadVerdict.enabledChannels(session.telemetry.value).isNotEmpty(),
    )
}

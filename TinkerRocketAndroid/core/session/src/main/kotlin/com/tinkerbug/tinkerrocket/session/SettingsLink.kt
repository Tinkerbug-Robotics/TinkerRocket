package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BleCommandId
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import java.util.UUID

/**
 * What one Bluetooth connection has shown about its board's settings: what the
 * board reported, whether its flight computer has answered, how far it has got
 * with what was written, and what each group was last sent
 * (docs/plans/rockets-and-devices.md, "When a board connects").
 *
 * The out computer acknowledges a write at once, keeps it in memory, and hands
 * the flight computer about one command a second.  A pulled battery empties
 * that memory, acknowledged or not.  So the writes are counted twice: when they
 * are [acknowledged], and when the flight computer has had time to take them
 * ([taken]).
 *
 * The [DeviceSession] keeps it and drops it with the link, so it outlives the
 * syncer's attach, the board being Unassigned and its rocket being deleted.
 * What is open then goes on at the next connection ([leftOpen]).
 */
public data class SettingsLink(
    /**
     * What the board's own frames said.  [DeviceSession.rocketConfig] is not
     * the same: it also shows values the app sent and the board has yet to
     * report.
     */
    val report: RocketConfig? = null,
    /**
     * The main `config` frame has arrived.  What only that one carries is the
     * app's own default until then, whatever else has been read.
     */
    val mainReported: Boolean = false,
    /** How far the board had got ([taken]) when the last `config_pyro` arrived; null before the first. */
    val pyroReportedAt: Int? = null,
    /**
     * The same for `config_pyro_lim`, the ascent channels' limits, if the last
     * one was the flight computer's own; null for good on one that does not
     * report them.
     */
    val pyroLimitsReportedAt: Int? = null,
    /**
     * What the flight computer's first own `config_pyro` said about its
     * settings being stored (`fnv`): false on one that was erased or replaced,
     * or never set up.  Null until then.
     */
    val storedAtFirstAnswer: Boolean? = null,
    /**
     * The board could take settings for a while and its flight computer did
     * not answer: an old one behind a newer out computer never does.
     */
    val waitUsedUp: Boolean = false,
    /** The same of an ascent channel's limits: firmware from before they were reported never sends them. */
    val limitsWaitUsedUp: Boolean = false,
    /**
     * Commands written on this connection, numbered from 1: every one that the
     * out computer hands on, whatever wrote it, since they share its memory.
     * Not those it keeps to itself ([BleCommandId.KEPT_BY_OUT_COMPUTER]), and
     * of a servo test's angles only what can wait there ([withWrite]).
     */
    val writes: Int = 0,
    /** The number of the last write that is over: the board acknowledged it, or it failed. */
    val acknowledged: Int = 0,
    /** When that was, on the session's clock. */
    val answeredAtMs: Long = 0,
    /**
     * The number of the last write the flight computer has had time to take.
     * Below zero while it may still be taking what the last connection left.
     */
    val taken: Int = 0,
    val sent: Map<ConfigGroup, Sent> = emptyMap(),
    /** The turns of the servo test's angles that wait to be taken, as [Sent.turn]. */
    val servoTests: List<Int> = emptyList(),
    /** The write of pyro settings the board was last asked about: the number, 0 for none. */
    val askedAbout: Int = 0,
    /**
     * Pyro settings were written on this connection.  What the flight computer
     * reports from then on is this connection's own doing, and is not asked
     * about ([pyroSend]).
     */
    val pyroWritten: Boolean = false,
    /** The board's saved calibrations were pushed, or asked for. */
    val calibrationsSynced: Boolean = false,
    val exchange: SettingsExchange = SettingsExchange(),
) {
    /** A group as last sent: on this connection, or on the last one, which left it open. */
    public data class Sent(
        /** The settings it was sent from; only the group's own fields count. */
        val settings: RocketProfile,
        /** The number of its last write; 0 when no write of this connection counts, and it is to be written. */
        val write: Int = 0,
        /**
         * When the flight computer takes it, as [taken] counts: the number of
         * its write, and one later for each pyro test written while it waited.
         */
        val turn: Int = write,
        /** The flight computer is known to hold it. */
        val confirmed: Boolean = false,
        /**
         * The write failed, so it says nothing of what the board holds.  It is
         * not made again until the value changes, or Send All.
         */
        val failed: Boolean = false,
        /** The one before it, until this one is acknowledged. */
        val before: Sent? = null,
    ) {
        /** The last that did not fail: what the board has, for all that was written.  Null: none. */
        internal val standing: Sent? get() = if (failed) before?.standing else this

        /** It is to be written, whatever has been. */
        internal val unwritten: Sent get() = copy(write = 0, turn = 0, before = null)

        /** This one and those before it, each as [change] has it. */
        internal fun each(change: (Sent) -> Sent): Sent = change(copy(before = before?.each(change)))
    }

    /** There is a readback to go by. */
    public val hasReadback: Boolean get() = mainReported || pyroReportedAt != null

    /**
     * Firmware from before the readback named its sources: its settings can't
     * be checked against the flight computer.
     */
    public val namesNoSource: Boolean
        get() = pyroReportedAt != null && report?.pyroSource == PyroConfigSource.UNKNOWN

    /**
     * The flight computer itself has reported, as far as it ever will: one
     * whose firmware names no source has once the board can take settings.
     */
    public fun answered(canTake: Boolean): Boolean = storedAtFirstAnswer != null || (namesNoSource && canTake)

    /**
     * The flight computer reports a channel that fires on the way up, and has
     * yet to report its limits: they come in the frame after the channels'.
     */
    public val limitsMissing: Boolean
        get() {
            val cfg = report ?: return false
            return pyroReportedAt != null && pyroLimitsReportedAt == null && cfg.pyroIsFlightComputerSourced &&
                listOf(cfg.pyro1TriggerMode, cfg.pyro2TriggerMode, cfg.pyro3TriggerMode, cfg.pyro4TriggerMode)
                    .any(PyroTriggerRule::isAscent)
        }

    // ── What arrives ─────────────────────────────────────────────────────

    /** The main `config` frame, already folded into [report].  It never carries the orientation setting. */
    internal fun withMainReport(report: RocketConfig): SettingsLink =
        copy(report = report.copy(imuOrientSetting = this.report?.imuOrientSetting), mainReported = true)

    internal fun withPyroReport(report: RocketConfig): SettingsLink = copy(
        report = report,
        pyroReportedAt = taken,
        // Without the key nothing says that it lost its settings.
        storedAtFirstAnswer = storedAtFirstAnswer
            ?: if (report.pyroIsFlightComputerSourced) report.pyroStoredOnFlightComputer ?: true else null,
    )

    internal fun withPyroLimitsReport(report: RocketConfig): SettingsLink = copy(
        report = report,
        pyroLimitsReportedAt = taken.takeIf { report.pyroLimitsSource == PyroConfigSource.FLIGHT_COMPUTER },
    )

    // ── What is written ──────────────────────────────────────────────────

    /**
     * [command] was written, one that the out computer hands on.
     *
     * A servo test sends the angles many times a second, and of those that
     * wait in the out computer each replaces the one before: the flight
     * computer is taking one at most and one waits, so no more are counted.  A
     * pyro test goes in front of all that waits, which is taken a turn later.
     */
    internal fun withWrite(command: Int): SettingsLink {
        val next = writes + 1
        return when (command) {
            BleCommandId.SERVO_TEST -> {
                val waiting = servoTests.filter { it > taken }
                if (waiting.size < 2) copy(writes = next, servoTests = waiting + next) else this
            }
            BleCommandId.PYRO_CONT_TEST, BleCommandId.PYRO_FIRE_TEST -> withEachWaiting { it.copy(turn = it.turn + 1) }
                .copy(writes = next, servoTests = servoTests.map { if (it > taken) it + 1 else it })
            else -> copy(writes = next)
        }
    }

    /** The same with the command that carries [group] of [settings]. */
    internal fun withWrite(group: ConfigGroup, settings: RocketProfile): SettingsLink = copy(
        writes = writes + 1,
        sent = sent + (group to Sent(settings, write = writes + 1, before = sent[group])),
        pyroWritten = pyroWritten || group == ConfigGroup.PYRO,
    )

    /** Write [number] is over: acknowledged, or [failed].  A failed one uses up its number all the same. */
    internal fun withAnswer(number: Int, failed: Boolean, nowMs: Long): SettingsLink = copy(
        acknowledged = maxOf(acknowledged, number),
        answeredAtMs = nowMs,
        sent = sent.mapValues { (_, s) ->
            s.each {
                when {
                    it.write != number -> it
                    failed -> it.copy(failed = true)
                    else -> it.copy(before = null)
                }
            }
        },
    )

    /**
     * The flight computer has had time to take one more write.  That confirms
     * the group it carried.  Not pyro, unless the firmware names no source:
     * only the flight computer's own report confirms that ([pyroAnswer]).
     */
    internal fun withTaken(): SettingsLink {
        val now = taken + 1
        return copy(
            taken = now,
            sent = sent.mapValues { (group, s) ->
                if (group == ConfigGroup.PYRO && !namesNoSource) s
                else s.each { if (it.turn in 1..now && !it.failed) it.copy(confirmed = true) else it }
            },
        )
    }

    /** Every write of a group that the flight computer has yet to take, as [change] has it. */
    private fun withEachWaiting(change: (Sent) -> Sent): SettingsLink = copy(
        sent = sent.mapValues { (_, s) ->
            s.each { if (it.write > 0 && it.turn > taken && !it.failed) change(it) else it }
        },
    )

    /**
     * A simulated flight has left the pad.  Unlike in a real one the flight
     * computer goes on taking commands, and it ignores the settings it refuses
     * in flight: what it had not taken is to be written again.
     */
    internal fun inSimulatedFlight(): SettingsLink = withEachWaiting { it.unwritten }

    /** What was sent and did not fail, by group ([Sent.standing]). */
    private val standing: Map<ConfigGroup, Sent>
        get() = buildMap { for ((group, s) in sent) s.standing?.let { put(group, it) } }

    /** The last write of [group] is over, and did not fail. */
    internal fun isAcknowledged(group: ConfigGroup): Boolean =
        sent[group]?.let { it.write in 1..acknowledged && !it.failed } == true

    /** What the flight computer's own report says of the pyro settings it was sent. */
    internal enum class PyroAnswer {
        /** It holds them, stored: the only thing that says it will fire on them. */
        HOLDS,

        /** It holds the channels.  An ascent channel's limits are to follow. */
        LIMITS_TO_COME,

        /** It holds others, or has not reported since it took the last write. */
        OTHER,
    }

    /**
     * What the flight computer reports of the pyro settings of [settings].  A
     * report counts when it came after the last write of them was taken: one
     * from before can match by chance, with a write still on its way that
     * changes it.  The same for an ascent channel's limits, which come in a
     * frame of their own.
     */
    internal fun pyroAnswer(settings: RocketProfile): PyroAnswer {
        val last = sent[ConfigGroup.PYRO]?.takeIf { it.write > 0 && !it.failed } ?: return PyroAnswer.OTHER
        val turn = last.turn
        if ((pyroReportedAt ?: 0) < turn || !reportsStoredPyro(settings)) return PyroAnswer.OTHER
        return when {
            settings.pyroChannels.none { PyroTriggerRule.isAscent(it.mode) } -> PyroAnswer.HOLDS
            pyroLimitsReportedAt != null -> if (pyroLimitsReportedAt >= turn) PyroAnswer.HOLDS else PyroAnswer.OTHER
            !limitsWaitUsedUp -> PyroAnswer.LIMITS_TO_COME
            // They never come: the channels have to do, if these limits were written.
            ConfigGroups.same(last.settings, settings, ConfigGroup.PYRO) -> PyroAnswer.HOLDS
            else -> PyroAnswer.OTHER
        }
    }

    /**
     * The flight computer reports the pyro settings of [settings] as stored.
     * Limits it does not report are no difference.
     */
    private fun reportsStoredPyro(settings: RocketProfile): Boolean =
        storesPyro && reported(ConfigGroup.PYRO, over = settings)
            ?.let { ConfigGroups.sameOnWire(it, settings, ConfigGroup.PYRO) } == true

    private val storesPyro: Boolean
        get() = report?.pyroIsFlightComputerSourced == true && report.pyroStoredOnFlightComputer == true

    // ── Pyro settings the phone has not seen ─────────────────────────────

    /** Whether the rocket's pyro settings are written to the board now. */
    internal enum class PyroSend {
        SEND,

        /** An ascent channel's limits are still to come: they are part of what the board holds. */
        WAIT,

        /** The board holds pyro settings this phone neither read from it nor sent it: a person says which stay. */
        ASK,
    }

    /**
     * Whether the pyro settings of [settings], which the board is owed, are
     * written to it over what it holds.  They are when nothing says that
     * somebody else set the board since this phone and the board agreed:
     *  - pyro settings were written on this connection already, or a person
     *    said to send them ([PyroOver.any]);
     *  - the flight computer reports nothing of its own that is stored: there
     *    is nothing to replace, or nothing to go by;
     *  - it reports the rocket's, or settings it is known to hold ([over]).
     * Limits the flight computer does not report are no difference.
     */
    internal fun pyroSend(settings: RocketProfile, over: PyroOver?): PyroSend = when {
        pyroWritten || over?.any == true || !storesPyro -> PyroSend.SEND
        limitsMissing && !limitsWaitUsedUp -> PyroSend.WAIT
        reportsStoredPyro(settings) -> PyroSend.SEND
        over?.held.orEmpty().any { reportsStoredPyro(settings.withPyroChannels(it)) } -> PyroSend.SEND
        else -> PyroSend.ASK
    }

    /** The pyro settings the flight computer reports as stored, with [settings]' own for limits it does not report. */
    internal fun storedPyro(settings: RocketProfile): List<PyroChannelConfig>? =
        if (storesPyro) reported(ConfigGroup.PYRO, over = settings)?.pyroChannels else null

    /** Nothing was sent of [group], as far as this connection goes: the board's report counts. */
    internal fun withForgotten(group: ConfigGroup): SettingsLink = copy(sent = sent - group)

    /**
     * The pyro settings of [settings] were written and taken, and only a report
     * of the flight computer's, which does report, can confirm them.
     */
    internal fun pyroReportDue(settings: RocketProfile): Boolean {
        val last = sent[ConfigGroup.PYRO] ?: return false
        return storedAtFirstAnswer != null && last.turn in 1..taken && !last.failed &&
            ConfigGroups.same(last.settings, settings, ConfigGroup.PYRO)
    }

    /**
     * They are due, and the flight computer itself has reported since: others.
     * They may only be late.  If it goes on, they never got to it
     * ([ActiveRocketSyncer.LATE_MS]).
     */
    internal fun reportsOtherPyro(settings: RocketProfile): Boolean =
        pyroReportDue(settings) && report?.pyroIsFlightComputerSourced == true &&
            (pyroReportedAt ?: 0) >= sent.getValue(ConfigGroup.PYRO).turn && pyroAnswer(settings) == PyroAnswer.OTHER

    /** The flight computer reported the pyro settings of [settings] ([pyroAnswer]). */
    internal fun withPyroConfirmed(settings: RocketProfile): SettingsLink =
        withPyro { it.copy(settings = settings, confirmed = true) }

    /** The flight computer held the pyro settings of [settings], as sent, and now reports others. */
    internal fun pyroDiffers(settings: RocketProfile): Boolean {
        val last = sent[ConfigGroup.PYRO] ?: return false
        return last.confirmed && ConfigGroups.same(last.settings, settings, ConfigGroup.PYRO) &&
            storesPyro && !reportsStoredPyro(settings)
    }

    /** [groups] are open again: to be written, as if they had not been. */
    internal fun withOpen(groups: Set<ConfigGroup>): SettingsLink = copy(
        sent = sent.mapValues { (g, s) -> if (g in groups) s.unwritten.copy(confirmed = false) else s },
    )

    private fun withPyro(change: (Sent) -> Sent): SettingsLink =
        copy(sent = sent + (ConfigGroup.PYRO to change(sent.getValue(ConfigGroup.PYRO))))

    /**
     * Send All: [groups] are written again.  What is known of the board stays,
     * but for a value it never got.
     */
    internal fun withWrittenAgain(groups: Set<ConfigGroup>): SettingsLink = copy(
        sent = sent - groups + standing.filterKeys { it in groups }.mapValues { (_, s) -> s.unwritten },
        calibrationsSynced = false,
    )

    /** What was read and sent is told for the rocket the board is in now. */
    internal fun inRocket(id: UUID?): SettingsLink =
        if (exchange.rocketId == id) this else copy(exchange = SettingsExchange(rocketId = id))

    // ── From one connection to the next ──────────────────────────────────

    /** What a connection leaves open when it ends. */
    internal data class LeftOpen(
        /**
         * How many writes the flight computer has not had time to take,
         * acknowledged or not, as far as the out computer can still have them.
         */
        val writes: Int,
        /** The groups sent and not confirmed, with the settings they were sent from. */
        val sent: Map<ConfigGroup, RocketProfile>,
    )

    /** What is open now; null for nothing. */
    internal val leftOpen: LeftOpen?
        get() = LeftOpen(
            writes = minOf(writes - taken, MOST_LEFT_OPEN),
            sent = standing.filterValues { !it.confirmed }.mapValues { (_, s) -> s.settings },
        ).takeIf { it.writes > 0 || it.sent.isNotEmpty() }

    /**
     * The last connection with this board [left] this open.  The board may
     * still take it, minutes later and after a move to another rocket.
     */
    internal fun withLeftOpen(left: LeftOpen): SettingsLink = copy(
        taken = taken - left.writes,
        sent = left.sent.mapValues { (_, settings) -> Sent(settings) } + sent,
    )

    private companion object {
        /**
         * The most writes that can be ahead of the next connection's: the out
         * computer's queue has 20 places (CMD_QUEUE_DEPTH), and a command
         * written again takes the place of the one that waits.  One more may
         * be on its way to the flight computer.
         */
        const val MOST_LEFT_OPEN = 21
    }
}

/**
 * What the last connection with each board left open, by hardware ID, until the
 * app closes.  One for all sessions: each keeps its own part when its link ends
 * and takes it up when its board says which one it is, whatever the syncer is
 * attached to.  On the fleet dispatcher.
 */
public class LeftOpenSettings {
    private val byBoard = mutableMapOf<String, SettingsLink.LeftOpen>()

    internal fun keep(unitId: String, left: SettingsLink.LeftOpen) {
        byBoard[unitId] = left
    }

    internal fun take(unitId: String): SettingsLink.LeftOpen? = byBoard.remove(unitId)
}

/**
 * What a connection has read and sent so far, for the screens, while the board
 * stays in one rocket.  The texts are the same on iOS.
 */
public data class SettingsExchange(
    val rocketId: UUID? = null,
    /** The groups the rocket took from the board. */
    val read: Set<ConfigGroup> = emptySet(),
    /** The rocket owned nothing that applies to the board before. */
    val firstRead: Boolean = false,
    /** The groups sent to the board that it has confirmed. */
    val sent: Set<ConfigGroup> = emptySet(),
) {
    /** Null: nothing was read. */
    public fun readText(rocketName: String): String? = when {
        read.isEmpty() -> null
        firstRead -> "Read this board's settings into $rocketName"
        else -> "Rocket updated from this board: ${ConfigGroups.labels(read)}"
    }

    /** Null: nothing was sent. */
    public val sentText: String?
        get() = if (sent.isEmpty()) null else "Sent the rocket's settings to this board: ${ConfigGroups.labels(sent)}."
}

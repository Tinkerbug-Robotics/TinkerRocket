package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.SettingsLimits.NotSent
import java.util.Locale

/**
 * What the screens say about boards and rockets
 * (docs/plans/rockets-and-devices.md, "Screens").  A board is a flight
 * computer; a rocket is the airframe it flies in.  Every text that depends on
 * something is here and no screen builds one itself, so that two of them can't
 * say it differently.
 *
 * iOS twin: BoardText.swift, function for function and letter for letter.  Both
 * apps run every case of
 * tests_cpp/fixtures/app_behavior/board_and_rocket_texts.json.
 */
public object BoardText {

    /** What a board in no rocket has for one. */
    public const val UNASSIGNED: String = "Unassigned"

    /** What that means for it. */
    public const val NO_ROCKET: String =
        "No settings are read from or sent to this board until it is in a rocket. It keeps the ones it has now, " +
            "pyro channels included."

    // ── A board ──────────────────────────────────────────────────────────

    /** What kind of board it is. */
    public fun boardLabel(family: BoardFamily?): String = family?.displayName ?: "Flight computer"

    /** Its name, or the end of its hardware ID while it has none. */
    public fun boardName(name: String, hardwareID: String): String =
        name.ifEmpty { "Board ${hardwareID.takeLast(4)}" }

    /**
     * What a board heard through a base station is called: the [name] it sends,
     * until that has come the one of its [record] in My Devices (null: none, or
     * not one board's for sure), or else its board ID, which is all that the
     * radio says of it.  [KnownDeviceStore.heardName] looks the record up.
     */
    public fun heardName(name: String, record: String?, boardID: Int): String =
        name.ifEmpty { record?.ifEmpty { null } ?: "Board ID $boardID" }

    /**
     * What a pre-flight checklist is called in a sentence and in a list of
     * them: its rocket, and its board where the rocket has another checklist
     * too ([others]).  [board] null: the rocket's own, from before a board was
     * put in it.
     */
    public fun checklistName(rocket: String, board: String?, others: Boolean): String = when {
        !others -> rocket
        board == null -> "$rocket (no board)"
        else -> "$rocket · $board"
    }

    /** Under its name in My Devices.  [boardID] 0 is one not set yet. */
    public fun boardLine(family: BoardFamily?, boardID: Int, hardwareID: String): String =
        listOfNotNull(boardLabel(family), "Board ID $boardID".takeIf { boardID > 0 }, hardwareID).joinToString(" · ")

    /** The rocket it flies in; null = none. */
    public fun currentRocket(rocket: String?): String = "Current Rocket: ${rocket ?: UNASSIGNED}"

    /** Over the setup sheet of a new one. */
    public fun setupTitle(family: BoardFamily?): String = "New ${family?.displayName ?: "Flight Computer"}"

    // ── A scan result ────────────────────────────────────────────────────

    /** What a scan result is: the icon goes by [type], [label] is under its name and [rocketLine] under that. */
    public data class ScanRow(val type: BleDeviceType, val label: String, val rocketLine: String? = null)

    /**
     * What is known of a device that advertises [name], from the registry's
     * [records]; [rocketOf] is the name of the rocket a board flies in, by its
     * hardware ID.  Nothing but the advertised name ties a scan result to a
     * record before it connects: with several boards of that name the row says
     * no more than that it is a board, and with no record it goes by the name's
     * prefix.
     */
    public fun scanRow(name: String, records: List<KnownDevice>, rocketOf: (String) -> String?): ScanRow {
        val known = records.filter {
            name.isNotEmpty() && it.name == name && it.deviceType != BleDeviceType.UNKNOWN
        }
        val only = known.singleOrNull()
        if (only?.deviceType == BleDeviceType.ROCKET) {
            return ScanRow(BleDeviceType.ROCKET, boardLabel(only.boardFamily), currentRocket(rocketOf(only.unitID)))
        }
        val type = when {
            only != null -> only.deviceType
            known.isNotEmpty() && known.all { it.deviceType == BleDeviceType.ROCKET } -> BleDeviceType.ROCKET
            else -> BleDeviceType.fromName(name)
        }
        val label = when (type) {
            BleDeviceType.ROCKET -> boardLabel(null)
            BleDeviceType.BASE_STATION -> "Base Station"
            BleDeviceType.UNKNOWN -> "TinkerRocket device"
        }
        return ScanRow(type, label)
    }

    // ── Putting a board in a rocket ──────────────────────────────────────

    public fun moveTitle(board: String, rocket: String): String = "Fly $board in $rocket?"

    /**
     * The rocket of [moveMessage] when it is made for the board.  Not by the
     * name being typed for it: that starts as the board's.
     */
    public const val NEW_ROCKET: String = "the new rocket"

    /** The rocket the board is already in: nothing is sent or read. */
    public fun alreadyIn(board: String): String = "$board flies in this rocket now."

    /**
     * What putting a board in [rocket] does, said before it is done
     * ([BoardMove]): which settings it is sent, what its pyro channels will be,
     * which the app will not send and why, and which it is read for.
     *
     * @param owned what the rocket has set; nothing for a new one.
     * @param pyro the rocket's four channels.
     * @param notSent of what the rocket has set, what it would refuse
     *   ([SettingsLimits.notSent]); what does not apply to the board is not
     *   mentioned.
     * @param connected the board is connected directly.
     * @param canTake it can take settings now ([ActiveRocketSyncer.canTakeSettings]).
     * @param otherBoards another board flies in the rocket.
     * @param calibratedElsewhere the board has a magnetometer calibration that
     *   is not known to be from this rocket ([RocketProfileStore.magCalElsewhere]).
     * @param calibratedIn the rocket that is from, when it is known and still there.
     */
    public fun moveMessage(
        rocket: String,
        owned: Set<ConfigGroup>,
        family: BoardFamily?,
        pyro: List<PyroChannelConfig>,
        notSent: List<NotSent>,
        connected: Boolean,
        canTake: Boolean,
        otherBoards: Boolean,
        calibratedElsewhere: Boolean,
        calibratedIn: String?,
        units: UnitSystem,
    ): String {
        val move = BoardMove(owned, family)
        val refused = notSent.filter { it.group in move.sends }
        val sent = move.sends - refused.groups()
        val readsPyro = ConfigGroup.PYRO in move.reads
        val at = if (connected && canTake) " now" else " the next time it is connected and powered on"
        val sentences = mutableListOf<String>()
        if (move.sends.isEmpty()) {
            sentences += "The board's settings, pyro channels included, are read into $rocket$at."
        } else {
            if (sent.isNotEmpty()) sentences += "$rocket's settings are sent to the board$at: ${ConfigGroups.labels(sent)}."
            if (ConfigGroup.PYRO in sent) sentences += pyroLine(pyro, units)
            if (refused.isNotEmpty()) {
                sentences += refused.map { it.why }
                val includes = if (ConfigGroup.PYRO in refused.groups()) ", pyro channels included" else ""
                sentences += "Until then the board keeps its own$includes."
            }
            // When, if no sentence before has said it.
            val readAt = if (sent.isEmpty()) at else ""
            if (readsPyro) {
                sentences += "Pyro channels, and anything else not set on $rocket, are read from the board$readAt."
            } else if (move.reads.isNotEmpty()) {
                sentences += "Anything not set on $rocket is read from the board$readAt."
            }
        }
        // Read later, the board can find that the other one was there first.
        if (move.reads.isNotEmpty() && !connected && otherBoards) {
            val includes = if (readsPyro) ", pyro channels included," else ","
            sentences += "$rocket already has a board. The first one to connect sets what is not set yet$includes " +
                "and the others are sent it."
        }
        // The offset goes with the board, but depends on what is mounted around it.
        if (calibratedElsewhere) {
            sentences += if (calibratedIn == null) {
                "Calibrate the board's magnetometer again in $rocket."
            } else {
                "The board's magnetometer was calibrated in $calibratedIn: calibrate it again in $rocket."
            }
        }
        return sentences.joinToString(" ")
    }

    private fun List<NotSent>.groups(): Set<ConfigGroup> = map { it.group }.toSet()

    /**
     * On a rocket's page, in place of its four channels: "Rocket Settings"
     * above it says where they come from.
     */
    public const val PYRO_NOT_SET: String = "Not set yet."

    /** What each channel will be, in the words of the dashboard's pyro tiles. */
    private fun pyroLine(pyro: List<PyroChannelConfig>, units: UnitSystem): String {
        if (pyro.none { it.enabled }) return "Pyro: all channels off."
        val channels = pyro.mapIndexed { i, ch ->
            "CH${i + 1} " + if (ch.enabled) UnitFormatter.pyroTrigger(ch.mode, ch.value, units) else "off"
        }
        return "Pyro: ${channels.joinToString()}."
    }

    // ── Pyro settings the phone has not seen ─────────────────────────────

    /**
     * The question the sync asks before it sends a pyro change over settings on
     * the board that this phone neither sent nor read
     * ([ActiveRocketSyncer.PyroQuestion]).
     */
    public fun pyroQuestionTitle(board: String): String = "$board has other pyro settings"

    public fun pyroQuestionMessage(rocket: String): String =
        "This phone did not send them or read them, so another phone may have set them. " +
            "$rocket has a pyro change waiting for this board. Nothing is sent until you choose."

    /** The head of the board's side; the rocket's is its name. */
    public const val PYRO_ON_BOARD: String = "On the board"

    /** A channel that is the same on the board and in the rocket, on one line. */
    public fun pyroOnBoth(words: String): String = "$words on both"

    public fun pyroSendRockets(rocket: String): String = "Send $rocket's"
    public const val PYRO_KEEP_BOARDS: String = "Keep the Board's"

    public fun pyroKeepNote(rocket: String): String =
        "Keeping the board's puts them in $rocket, and drops the change that was waiting."

    /** One channel of the question, on both sides. */
    public data class PyroRow(val channel: String, val onBoard: String, val ofRocket: String, val differs: Boolean)

    /**
     * Each channel as the board has it and as the rocket would send it.  When
     * no channel reads differently, the difference is in what the short words
     * leave out: then a channel that is off shows its trigger too, and heights
     * and rates have a decimal.
     */
    public fun pyroQuestionRows(
        onBoard: List<PyroChannelConfig>, ofRocket: List<PyroChannelConfig>, units: UnitSystem,
    ): List<PyroRow> {
        fun rows(detail: Boolean) = onBoard.zip(ofRocket).mapIndexed { i, (board, rocket) ->
            val here = pyroChannel(board, units, detail)
            val there = pyroChannel(rocket, units, detail)
            PyroRow("CH${i + 1}", here, there, differs = here != there)
        }
        return rows(detail = false).takeIf { short -> short.any { it.differs } } ?: rows(detail = true)
    }

    /** One channel in full: its trigger, and an ascent channel's limits. */
    private fun pyroChannel(ch: PyroChannelConfig, units: UnitSystem, detail: Boolean): String {
        fun shown(display: Double) = String.format(Locale.ROOT, if (detail) "%.1f" else "%.0f", display)
        val trigger = if (detail && ch.mode == PyroTriggerRule.MODE_ALTITUDE_ON_DESCENT) {
            shown(UnitFormatter.altitudeValue(ch.value.toDouble(), units)) + UnitFormatter.altitudeUnit(units) + " AGL on descent"
        } else {
            UnitFormatter.pyroTrigger(ch.mode, ch.value, units)
        }
        if (!ch.enabled) return if (detail) "Off ($trigger)" else "Off"
        if (!PyroTriggerRule.isAscent(ch.mode)) return trigger
        return listOfNotNull(
            trigger,
            "max tilt ${ch.maxTiltDeg}\u00B0 (${ch.maxTiltEverDeg}\u00B0 since launch)",
            "min height " + shown(UnitFormatter.altitudeValue(ch.minHeightM.toDouble(), units)) + UnitFormatter.altitudeUnit(units) + " AGL",
            "min climb " + shown(UnitFormatter.speedValue(ch.minClimbMps.toDouble(), units)) + UnitFormatter.speedUnit(units),
            "delay until tilt ${ch.untilTiltDeg}\u00B0 or ${PyroTriggerRule.delayText(ch.untilMaxDelayS)}s"
                .takeIf { ch.untilTiltOn },
        ).joinToString()
    }

    // ── Taking a board out of its rocket ─────────────────────────────────

    public fun unassignTitle(board: String, rocket: String): String = "Take $board out of $rocket?"

    public fun unassignMessage(rocket: String): String =
        "The board keeps the settings it has now, pyro channels included. No settings are read or sent until it is " +
            "in a rocket again. $rocket keeps its settings."

    /** Before a board is forgotten; [rocket] is the one it flies in. */
    public fun forgetMessage(rocket: String?): String =
        (if (rocket == null) "" else "It leaves $rocket, which keeps its settings. ") +
            "The board is set up as new at its next connect."

    // ── Why a board is in no rocket ──────────────────────────────────────

    /** It was in [rocket], which is still there. */
    public fun lastIn(rocket: String): String =
        "Last in $rocket. Put it back to use $rocket's settings, or in a new rocket to keep the ones on the board."

    /** Its flight computer came without settings ([UnassignReason.ERASED]); [rocket] is the one it was in, if still there. */
    public fun erased(rocket: String?): String =
        "This board's flight computer has no stored settings: it was erased or replaced." +
            if (rocket == null) "" else " Put it back in $rocket to send it $rocket's settings."

    /**
     * Under the list of boards that a scan found: a board takes one phone at a
     * time and is silent meanwhile.
     */
    public const val SCAN_LIST_NOTE: String = "A board connected to another phone does not appear."

    /** On the front page, after an older build's boards were converted ([UnassignReason.DIFFERED]). */
    public fun leftRocket(board: String, rocket: String): String =
        "$board is no longer in $rocket: a rocket now has one set of settings, and this board's were different. " +
            "Pick its rocket in My Devices."

    // ── A board's page ───────────────────────────────────────────────────

    /** Under the rocket on the board's page; null = none. */
    public fun rocketCaption(rocket: String?): String =
        if (rocket == null) {
            "Pick the rocket this board flies in. Until then it keeps the settings it has now."
        } else {
            "The rocket this board flies in now. Its settings come from the rocket and are edited on the rocket's page."
        }

    /**
     * What a board is owed ([RocketProfileStore.owedTo]), of what applies to
     * it.  Of that, what its rocket would refuse is not on its way: [notSent]
     * says why ([SettingsLimits.notSent]).
     */
    public fun waitingToSend(gs: Set<ConfigGroup>, notSent: List<NotSent>): String {
        val refused = notSent.filter { it.group in gs }
        val waiting = gs - refused.groups()
        val sentences = listOfNotNull("Waiting to send: ${ConfigGroups.labels(waiting)}.".takeIf { waiting.isNotEmpty() })
        return (sentences + refused.map { it.why }).joinToString(" ")
    }

    // ── A rocket's settings ──────────────────────────────────────────────

    /**
     * In red at the top of a rocket's page, of its settings and of a connected
     * board's, while a change is only in memory ([RocketProfileStore.changesUnsaved]).
     */
    public const val CHANGES_UNSAVED: String = "The last change is not saved on this phone. Check its free storage."

    /** Under the row that opens them: what is not set yet, of what they show for its boards' [families]. */
    public fun settingsCaption(owned: Set<ConfigGroup>, edition: AppEdition, families: List<BoardFamily?>): String {
        val shown = shownGroups(edition, families)
        val missing = shown - owned
        return when {
            missing.isEmpty() -> SENT_TO_BOARDS
            missing == shown -> "Not set yet. $READ_FROM_NEXT_BOARD"
            else -> "$SENT_TO_BOARDS Not set yet: ${ConfigGroups.labels(missing)}."
        }
    }

    private const val SENT_TO_BOARDS = "What a board in this rocket is sent."
    private const val READ_FROM_NEXT_BOARD = "They are read from the next board that connects in this rocket."

    /** The same at the top of the settings themselves; null when all is set. */
    public fun notSetNote(owned: Set<ConfigGroup>, edition: AppEdition, families: List<BoardFamily?>): String? {
        val missing = shownGroups(edition, families) - owned
        if (missing.isEmpty()) return null
        return "Not set yet: ${ConfigGroups.labels(missing)}. $READ_FROM_NEXT_BOARD"
    }

    /** The groups a rocket's settings have a section for ([AppFeatures.ofRocket]). */
    public fun shownGroups(edition: AppEdition, families: List<BoardFamily?>): Set<ConfigGroup> {
        // Every section that not all boards have goes with the fins.
        val all = AppFeatures.ofRocket(edition, families).finControl
        return ConfigGroups.applyingTo(if (all) null else BoardFamily.BEETLE)
    }

    /** One board of a rocket, for [settingsNote]. */
    public data class RocketBoard(
        val name: String,
        /** Directly. */
        val connected: Boolean,
        /** Of the connected boards, the one the syncer is attached to ([ActiveRocketSyncer.attachedTo]). */
        val synced: Boolean,
        /** That one can take settings now ([ActiveRocketSyncer.canTakeSettings]). */
        val canTake: Boolean,
    )

    /** Where a change to a rocket's settings goes, by the [boards] that fly in it: the synced one first. */
    public fun settingsNote(boards: List<RocketBoard>): String {
        if (boards.isEmpty()) {
            return "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you put in it."
        }
        val (synced, others) = boards.filter { it.connected }.partition { it.synced }
        if (synced.isEmpty() && others.isEmpty()) {
            return "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on."
        }
        val sentences = synced.map {
            if (it.canTake) "${it.name} is connected: changes are sent to it now."
            else "${it.name} is connected but can't take changes yet. They are sent as soon as it can."
        } + others.map {
            "${it.name} is connected but not synced: changes are sent to it once you tap its rocket on the dashboard."
        }
        return sentences.joinToString(" ")
    }

    /** One of a rocket's boards that is owed [gs]. */
    public fun boardWaiting(board: String, gs: Set<ConfigGroup>): String =
        "$board: waiting to send ${ConfigGroups.labels(gs)}."

    /** What one of a rocket's boards is owed, for [boardsWaiting]. */
    public data class Owed(val board: String, val groups: Set<ConfigGroup>)

    /**
     * What a rocket's boards are [owed], a line each.  What the rocket would
     * refuse is on its way to none of them, so [notSent] says why once, for all
     * ([SettingsLimits.notSent]).
     */
    public fun boardsWaiting(owed: List<Owed>, notSent: List<NotSent>): List<String> {
        val refused = notSent.filter { n -> owed.any { n.group in it.groups } }
        val waiting = owed.map { it.copy(groups = it.groups - refused.groups()) }.filter { it.groups.isNotEmpty() }
        return waiting.map { boardWaiting(it.board, it.groups) } + refused.map { it.why }
    }

    /**
     * After an edit in a connected board's settings: the rocket's other boards
     * get it, too, and when.  [others] are the ones that are not connected now.
     * One board is synced at a time, so those in [othersConnected] do not get
     * it by themselves.  Null when it has neither.
     */
    public fun savedNote(rocket: String, others: List<String>, othersConnected: List<String>): String? {
        if (others.isEmpty() && othersConnected.isEmpty()) return null
        val sentences = mutableListOf("Saved to $rocket.")
        if (othersConnected.isNotEmpty()) {
            val whose = if (othersConnected.size == 1) "its" else "each one's"
            sentences += "Also sent to ${names(othersConnected)} once you tap $whose rocket on the dashboard."
        }
        if (others.isNotEmpty()) {
            val next = if (others.size == 1) "it next connects" else "they next connect"
            sentences += "Also sent to ${names(others)} when $next."
        }
        return sentences.joinToString(" ")
    }

    /** "A", "A and B", "A, B and C". */
    internal fun names(boards: List<String>): String =
        if (boards.size < 2) boards.joinToString() else "${boards.dropLast(1).joinToString()} and ${boards.last()}"

    /**
     * The state of a connected flight computer while the syncer is attached to
     * another one, [board] ([ActiveRocketSyncer.SyncState.OtherBoard]).
     */
    public fun notSynced(board: String): String =
        "Not synced while $board is. Tap this board's rocket on the dashboard to sync it."

    // ── The dashboard's rocket card ──────────────────────────────────────

    /** A board says which one it is about a second after it connects. */
    public const val IDENTIFYING: String = "Identifying board…"

    /** The card's lines, from the top. */
    public data class RocketCard(val rocket: String, val hint: String? = null, val board: String? = null)

    /** [rocket] is the one the board flies in; [identified] false until the board has said which one it is. */
    public fun card(
        identified: Boolean,
        board: String,
        hardwareID: String,
        family: BoardFamily?,
        rocket: String?,
    ): RocketCard =
        if (!identified) {
            RocketCard(IDENTIFYING)
        } else {
            RocketCard(
                rocket = rocket ?: UNASSIGNED,
                hint = if (rocket == null) "Choose the rocket this board flies in." else null,
                board = "${boardName(board, hardwareID)} · ${boardLabel(family)}",
            )
        }
}

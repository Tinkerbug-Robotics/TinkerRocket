package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.AppEdition
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup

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
     * and which it is read for.
     *
     * @param owned what the rocket has set; nothing for a new one.
     * @param pyro the rocket's four channels.
     * @param connected the board is connected directly.
     * @param canTake it can take settings now ([ActiveRocketSyncer.canTakeSettings]).
     * @param otherBoards another board flies in the rocket.
     */
    public fun moveMessage(
        rocket: String,
        owned: Set<ConfigGroup>,
        family: BoardFamily?,
        pyro: List<PyroChannelConfig>,
        connected: Boolean,
        canTake: Boolean,
        otherBoards: Boolean,
        units: UnitSystem,
    ): String {
        val move = BoardMove(owned, family)
        val readsPyro = ConfigGroup.PYRO in move.reads
        val at = if (connected && canTake) " now" else " the next time it is connected and powered on"
        val sentences = mutableListOf<String>()
        if (move.sends.isEmpty()) {
            sentences += "The board's settings, pyro channels included, are read into $rocket$at."
        } else {
            sentences += "$rocket's settings are sent to the board$at: ${ConfigGroups.labels(move.sends)}."
            if (readsPyro) {
                sentences += "Pyro channels, and anything else not set on $rocket, are read from the board."
            } else {
                sentences += pyroLine(pyro, units)
                if (move.reads.isNotEmpty()) sentences += "Anything not set on $rocket is read from the board."
            }
        }
        // Read later, the board can find that the other one was there first.
        if (move.reads.isNotEmpty() && !connected && otherBoards) {
            val includes = if (readsPyro) ", pyro channels included," else ","
            sentences += "$rocket already has a board. The first one to connect sets what is not set yet$includes " +
                "and the others are sent it."
        }
        return sentences.joinToString(" ")
    }

    /** What each channel will be, in the words of the dashboard's pyro tiles. */
    private fun pyroLine(pyro: List<PyroChannelConfig>, units: UnitSystem): String {
        if (pyro.none { it.enabled }) return "Pyro: all channels off."
        val channels = pyro.mapIndexed { i, ch ->
            "CH${i + 1} " + if (ch.enabled) UnitFormatter.pyroTrigger(ch.mode, ch.value, units) else "off"
        }
        return "Pyro: ${channels.joinToString()}."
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

    /** What a board is owed ([RocketProfileStore.owedTo]), of what applies to it. */
    public fun waitingToSend(gs: Set<ConfigGroup>): String = "Waiting to send: ${ConfigGroups.labels(gs)}."

    // ── A rocket's settings ──────────────────────────────────────────────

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
    private fun shownGroups(edition: AppEdition, families: List<BoardFamily?>): Set<ConfigGroup> {
        // Every section that not all boards have goes with the fins.
        val all = AppFeatures.ofRocket(edition, families).finControl
        return ConfigGroups.applyingTo(if (all) null else BoardFamily.BEETLE)
    }

    /** One board of a rocket, for [settingsNote]. */
    public data class RocketBoard(val name: String, val connected: Boolean, val canTake: Boolean)

    /** Where a change to a rocket's settings goes, by the [boards] that fly in it. */
    public fun settingsNote(boards: List<RocketBoard>): String {
        if (boards.isEmpty()) {
            return "No board flies in this rocket yet. Changes are saved to the rocket and sent to the board you put in it."
        }
        val connected = boards.filter { it.connected }
        val taking = connected.firstOrNull { it.canTake }
        return when {
            taking != null -> "${taking.name} is connected: changes are sent to it now."
            connected.isNotEmpty() ->
                "${connected.first().name} is connected but can't take changes yet. They are sent as soon as it can."
            else ->
                "Changes are saved to the rocket and sent to its boards the next time each one is connected and powered on."
        }
    }

    /** One of a rocket's boards that is owed [gs]. */
    public fun boardWaiting(board: String, gs: Set<ConfigGroup>): String =
        "$board: waiting to send ${ConfigGroups.labels(gs)}."

    /** After an edit in a connected board's settings: the rocket's [others] get it, too; null when it has none. */
    public fun savedNote(rocket: String, others: List<String>): String? {
        if (others.isEmpty()) return null
        val saved = "Saved to $rocket. Also sent to"
        if (others.size == 1) return "$saved ${others.single()} when it next connects."
        return "$saved ${others.dropLast(1).joinToString()} and ${others.last()} when they next connect."
    }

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

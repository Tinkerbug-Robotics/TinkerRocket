package com.tinkerbug.tinkerrocket.session

/**
 * What a failed update of one computer says (#2157, GAP-U7). iOS twin:
 * UpdateFailure.swift. Both are pinned, word for word, by
 * `tests_cpp/fixtures/app_behavior/update_failures.json`.
 *
 * [message] is for the person holding the phone: what the unit runs now, and
 * what to do next. [detail] is the unit's own word and the byte counts, shown
 * small under it for whoever is asked to help. Before this the screen printed
 * the detail alone ("Device refused OTA_BEGIN: bad_target"), which says
 * neither.
 *
 * The sentences say what THIS unit kept, never "nothing was installed": in an
 * update of the whole board the out computer may already have its new firmware
 * when the flight computer's transfer stops.
 */
public data class UpdateFailure(val message: String, val detail: String? = null)

/** The unit an update is for. It names the unit in every sentence. */
public enum class UpdateUnit(public val raw: String, public val label: String) {
    OUT_COMPUTER("outComputer", "out computer"),
    FLIGHT_COMPUTER("flightComputer", "flight computer"),
    BASE_STATION("baseStation", "base station");

    /** What the phone connects to. */
    public val board: String get() = if (this == BASE_STATION) "base station" else "board"

    /** What the phone has to stay next to. */
    public val near: String get() = if (this == BASE_STATION) "base station" else "rocket"

    public companion object {
        /** A base station has one computer, so [targetIsFc] is never true for it. */
        public fun of(targetIsFc: Boolean, isBaseStation: Boolean): UpdateUnit = when {
            isBaseStation -> BASE_STATION
            targetIsFc -> FLIGHT_COMPUTER
            else -> OUT_COMPUTER
        }

        public fun fromRaw(raw: String): UpdateUnit? = entries.firstOrNull { it.raw == raw }
    }
}

public object UpdateFailureText {
    private fun the(unit: UpdateUnit) = "the ${unit.label}"
    private fun The(unit: UpdateUnit) = "The ${unit.label}"
    private fun kept(unit: UpdateUnit) = "${The(unit)} keeps the firmware it had."
    private fun stayNear(unit: UpdateUnit) = "Keep the phone next to the ${unit.near} and try again."

    /** The flight computer's words arrive through the out computer with `fc_` in front. */
    private fun bare(err: String?): String = err.orEmpty().removePrefix("fc_")

    private fun refusal(unit: UpdateUnit, err: String?): UpdateFailure? =
        RocketUpdateText.boardRefusal(err, unit == UpdateUnit.BASE_STATION)?.let { UpdateFailure(it) }

    /**
     * The user stopped it. While the unit was checking the file ([whileChecking])
     * it may have finished first, so only its own version settles which it runs.
     */
    public fun cancelled(unit: UpdateUnit, whileChecking: Boolean): UpdateFailure = UpdateFailure(
        if (whileChecking) {
            "Update cancelled, but ${the(unit)} already had the whole file and may still switch " +
                "to it. Look at the firmware version it reports."
        } else {
            "Update cancelled. ${kept(unit)}"
        },
    )

    public fun fileTooSmall(unit: UpdateUnit, bytes: Int): UpdateFailure = UpdateFailure(
        "This file is too small to be firmware. ${kept(unit)} Choose the firmware file again.",
        "$bytes bytes",
    )

    /** The phone was not connected when the update was to start. */
    public fun notConnected(unit: UpdateUnit): UpdateFailure = UpdateFailure(
        "The phone is not connected to the ${unit.board}, so the update did not start. ${kept(unit)}",
    )

    /** The unit answered the start with a refusal; [err] is its word. */
    public fun startRefused(unit: UpdateUnit, err: String?): UpdateFailure =
        refusal(unit, err) ?: UpdateFailure(
            "${The(unit)} did not start the update, and keeps the firmware it had. Try again.",
            "Start refused: ${err ?: "unknown"}",
        )

    /**
     * The unit did not answer the start in time. The flight computer's own
     * sentence says when it can answer at all ([OtaBeginFailure]).
     */
    public fun startNotAnswered(unit: UpdateUnit, timeoutS: Long): UpdateFailure = UpdateFailure(
        if (unit == UpdateUnit.FLIGHT_COMPUTER) {
            OtaBeginFailure.flightComputer(timeoutS)
        } else {
            "${The(unit)} did not answer within $timeoutS s, so the update did not start. " +
                "It keeps the firmware it had. Try again."
        },
    )

    /** The unit refused a part of the file during the transfer. */
    public fun transferRefused(unit: UpdateUnit, err: String?, took: Long, total: Long): UpdateFailure {
        refusal(unit, err)?.let { return it }
        val detail = "Transfer refused: ${err ?: "unknown"}, $took of $total B taken"
        if (bare(err) == WRONG_FILE) return wrongFile(unit, detail)
        return UpdateFailure("The transfer stopped part-way. ${kept(unit)} ${stayNear(unit)}", detail)
    }

    /** The phone lost the unit during the transfer. */
    public fun linkLost(unit: UpdateUnit, sent: Long, total: Long): UpdateFailure = UpdateFailure(
        "The phone lost its connection during the transfer. ${kept(unit)} ${stayNear(unit)}",
        "Connection lost at $sent of $total B",
    )

    /** The phone's own write failed; [error] is the phone's word, when it gives one. */
    public fun writeFailed(unit: UpdateUnit, sent: Long, total: Long, error: String? = null): UpdateFailure =
        UpdateFailure(
            "The phone could not send part of the file. ${kept(unit)} ${stayNear(unit)}",
            "Write failed at $sent of $total B" + (error?.let { ": $it" } ?: ""),
        )

    /** The unit took the file and then refused it. */
    public fun checkFailed(unit: UpdateUnit, err: String?, took: Long, total: Long): UpdateFailure {
        refusal(unit, err)?.let { return it }
        val detail = "Check failed: ${err ?: "unknown"}, $took of $total B taken"
        return when (bare(err)) {
            WRONG_FILE -> wrongFile(unit, detail)
            "sha_mismatch", "size_mismatch" -> UpdateFailure(
                "The file did not arrive whole, so ${the(unit)} discarded it and keeps the " +
                    "firmware it had. ${stayNear(unit)}",
                detail,
            )
            else -> UpdateFailure(
                "${The(unit)} could not finish the update, and keeps the firmware it had. Try again.",
                detail,
            )
        }
    }

    /** The unit said it was checking the file and then said nothing more. */
    public fun checkStalled(unit: UpdateUnit, timeoutS: Long): UpdateFailure = UpdateFailure(
        "${The(unit)} began checking the file and then stopped answering for $timeoutS s. " +
            "Leave it on, and look at the firmware version it reports: if it is still the " +
            "old one, try again.",
    )

    /** The unit never said it had the file. */
    public fun checkSilent(unit: UpdateUnit, timeoutS: Long): UpdateFailure = UpdateFailure(
        "${The(unit)} did not confirm the file within $timeoutS s. Look at the firmware " +
            "version it reports: if it is still the old one, try again.",
    )

    /**
     * The unit took the update and restarted, and the phone did not find it
     * again. Never the flight computer: the phone's link is to the out computer,
     * which stays up.
     */
    public fun notBack(unit: UpdateUnit, timeoutS: Long): UpdateFailure = UpdateFailure(
        "${The(unit)} took the update and restarted, but the phone did not find it again " +
            "within $timeoutS s. Once it is connected again, check the firmware version it " +
            "reports. If the ${unit.board} does not show up, " +
            (if (unit == UpdateUnit.BASE_STATION) "switch it off and on again."
            else "disconnect the battery, wait 10 seconds, and connect it again."),
    )

    /**
     * How an update of the whole board reports a computer that failed: the
     * computer first, since some sentences name only the phone or the file.
     */
    public fun inBoardUpdate(computer: String, failure: UpdateFailure): String =
        "Updating the $computer stopped. ${failure.message}" + (failure.detail?.let { " ($it)" } ?: "")

    private fun wrongFile(unit: UpdateUnit, detail: String) = UpdateFailure(
        "${The(unit)} refused this file: it is firmware for something else. It keeps the " +
            "firmware it had. Choose the file made for it.",
        detail,
    )

    private const val WRONG_FILE = "image_identity_mismatch"
}

/**
 * What the one-computer update says while it runs and when it ends, and what
 * its button reads (#2157, GAP-U7 and GAP-U8). iOS twin: `UpdateScreenText` in
 * UpdateFailure.swift; pinned by the same file as the failures. Before this the
 * two apps had different buttons after a run, different advice about keeping
 * the phone near, and lines such as "Verifying SHA on device…".
 */
public object UpdateScreenText {
    private fun The(unit: UpdateUnit) = "The ${unit.label}"

    public const val READING: String = "Reading the file…"
    public const val SENDING: String = "Sending the file…"

    public fun checking(unit: UpdateUnit): String = "${The(unit)} is checking the file…"

    /**
     * The unit restarts into the new firmware. Only the phone's own link drops:
     * the flight computer restarts behind the out computer, which stays up.
     */
    public fun restarting(unit: UpdateUnit, reconnectS: Long): String =
        if (unit == UpdateUnit.FLIGHT_COMPUTER) {
            "The flight computer is restarting. Waiting for it to report its firmware version…"
        } else {
            "${The(unit)} is restarting. Waiting up to $reconnectS s for it to connect again…"
        }

    public const val UPDATED: String = "Updated"
    public const val WENT_BACK: String = "Not Updated"
    public const val NOT_REPORTED: String = "Version Not Reported"
    public const val FAILED: String = "Update Failed"

    /** The row labels under [UPDATED]. */
    public const val PREVIOUS: String = "Previous"
    public const val NOW_RUNNING: String = "Now Running"

    public fun wentBack(unit: UpdateUnit, version: String): String =
        "${The(unit)} is back on the firmware it had ($version): the new firmware did not " +
            "start. If that happens again, this file is the problem. Choose a file to try again."

    public fun notReported(unit: UpdateUnit): String =
        "${The(unit)} took the whole file and restarted, but has not reported which firmware " +
            "it runs, so the update cannot be confirmed."

    /** Shown until the run has ended. */
    public fun keepNear(unit: UpdateUnit): String =
        "Keep the phone next to the ${unit.near} and this app open until the update finishes. " +
            "If the new firmware does not start, the ${unit.label} goes back to the firmware it had."

    /**
     * The button that starts the update. After a failure it starts the same
     * file again; after a run that reached the unit it is off, and choosing a
     * file is the way to the next one.
     */
    public fun flash(failed: Boolean, targetIsFc: Boolean, name: String): String = when {
        failed -> "Try again"
        targetIsFc -> "Flash Flight Computer"
        else -> "Flash $name"
    }

    /** The Device box: which firmware a row is, and what it reads before the unit has said. */
    public fun firmwareLabel(unit: UpdateUnit): String = when (unit) {
        UpdateUnit.OUT_COMPUTER -> "Out Computer"
        UpdateUnit.FLIGHT_COMPUTER -> "Flight Computer"
        UpdateUnit.BASE_STATION -> "Firmware"
    }

    public const val VERSION_NOT_REPORTED: String = "Not Reported"
}

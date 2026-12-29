package com.tinkerbug.tinkerrocket.session

import java.util.Locale
import kotlin.math.floor

/** Why a download did not end with a saved file. */
public enum class DownloadFailure {
    /** The Bluetooth connection dropped while the file came. */
    DROPPED,

    /** The board ended it itself: flight computer off, in flight, or a read error. */
    STOPPED,

    /** Pieces are missing, or it went quiet. */
    INCOMPLETE,

    /** Nothing came at all. */
    NO_ANSWER,

    /** The board was still sending an earlier file. */
    BUSY,

    /** The request did not get to the board. */
    NOT_CONNECTED,

    /** It arrived, and this phone could not store it. */
    PHONE,
}

/** What stands where the list of flights would be. */
public enum class FilesEmptyState { CHECKING, OFF, EMPTY }

/**
 * The words of the Flights / LoRa Logs screen (#2157, T08-S1 to T08-S5). iOS
 * twin: FilesText.swift. Both suites run
 * tests_cpp/fixtures/app_behavior/files_text.json.
 */
public object FilesText {

    // --- The list ---

    /**
     * A rocket's flights can only be listed while its flight computer is on.
     * [railOn] is always false on a rocket heard through a base station, so a
     * base station's own list never counts as off.
     */
    public fun emptyState(baseStation: Boolean, hasReceivedTelemetry: Boolean, railOn: Boolean): FilesEmptyState =
        when {
            baseStation -> FilesEmptyState.EMPTY
            !hasReceivedTelemetry -> FilesEmptyState.CHECKING
            !railOn -> FilesEmptyState.OFF
            else -> FilesEmptyState.EMPTY
        }

    public fun emptyTitle(state: FilesEmptyState, baseStation: Boolean): String = when (state) {
        FilesEmptyState.CHECKING -> "Checking the board…"
        FilesEmptyState.OFF -> "The flight computer is off"
        FilesEmptyState.EMPTY -> if (baseStation) "No LoRa logs found" else "No flights found"
    }

    public fun emptyText(state: FilesEmptyState): String? = when (state) {
        FilesEmptyState.CHECKING -> null
        FilesEmptyState.OFF ->
            "Flights can be listed and downloaded only while it is on. Disconnect any unfired charges, " +
                "then tap Power On on the dashboard. The list then appears here."
        FilesEmptyState.EMPTY -> "Tap Refresh to load files."
    }

    // --- A failed download ---

    /**
     * What happened, whether anything was saved, and what to do. The rest is the
     * newest telemetry: it says why the board stopped the transfer.
     */
    public fun failure(
        reason: DownloadFailure,
        baseStation: Boolean,
        hasReceivedTelemetry: Boolean,
        railOn: Boolean,
        state: String,
    ): String {
        val board = if (baseStation) "base station" else "board"
        return when (reason) {
            DownloadFailure.DROPPED ->
                "The Bluetooth connection dropped. Nothing was saved. " +
                    "Reconnect, stay within a few steps of the $board, and download again."
            DownloadFailure.STOPPED -> when {
                baseStation ->
                    "The base station stopped the transfer. Nothing was saved. Download again. " +
                        "If it stops again, switch the base station off and on first."
                hasReceivedTelemetry && !railOn ->
                    "The flight computer is off, so the board can't send flights. Nothing was saved. " +
                        "Disconnect any unfired charges, tap Power On on the dashboard, then download again."
                hasReceivedTelemetry && state == "INFLIGHT" ->
                    "The rocket is in flight. Nothing was saved. Download again after it has landed."
                else ->
                    "The board stopped the transfer. Nothing was saved. Download again. " +
                        "If it stops again, restart the flight computer first."
            }
            DownloadFailure.INCOMPLETE ->
                "Part of the file did not arrive. Nothing was saved. " +
                    "Stay close, keep the app open, and download again."
            DownloadFailure.NO_ANSWER ->
                "The $board did not answer. Nothing was saved. " +
                    "Check that it is still connected, then download again."
            DownloadFailure.BUSY ->
                "The $board is still sending the last file. Wait until it is done, then download again."
            DownloadFailure.NOT_CONNECTED ->
                "Not connected to the $board. Reconnect, then download again."
            DownloadFailure.PHONE ->
                "This phone could not save the file. Free up some space on it, then download again."
        }
    }

    // --- Deleting from the board ---

    /**
     * Under the question whether to delete. [saved]: for each flight, whether
     * this phone has it; one that the app cannot tell counts as not saved.
     * [title] is that of the flight when there is only one.
     */
    public fun delete(title: String, saved: List<Boolean>, baseStation: Boolean): String {
        val board = if (baseStation) "base station" else "board"
        val noun = if (baseStation) "logs" else "flights"
        val n = saved.size
        val missing = saved.count { !it }
        if (n == 1) {
            return "Removes \"$title\" from the $board. " +
                if (missing == 0) "A copy is saved on this phone. This can't be undone."
                else "It is not saved on this phone, so it will be gone for good."
        }
        return "Removes $n $noun from the $board. " + when (missing) {
            0 -> (if (n == 2) "Both" else "All $n") + " are saved on this phone. This can't be undone."
            n -> "None of them is saved on this phone, so they will be gone for good."
            1 -> "1 is not saved on this phone and will be gone for good."
            else -> "$missing are not saved on this phone and will be gone for good."
        }
    }

    // --- Size and time ---

    /** "820 KB", "12.6 MB": 1024-based, as the boards' own storage is. */
    public fun size(bytes: Long): String =
        if (inKB(bytes)) "${kb(bytes)} KB" else "${mb(bytes)} MB"

    private fun kb(bytes: Long): Long = floor(bytes / 1024.0 + 0.5).toLong()
    private fun mb(bytes: Long): String = String.format(Locale.ROOT, "%.1f", bytes / 1048576.0)
    private fun inKB(bytes: Long): Boolean = kb(bytes) < 1024

    /** What a board sends over Bluetooth in a second, before it is measured. */
    private const val NOMINAL_BYTES_PER_SECOND = 30_000.0

    /** How long a download of so many bytes takes; null for a size the board did not give. */
    public fun estimate(bytes: Long): String? =
        if (bytes <= 0) null else duration(bytes / NOMINAL_BYTES_PER_SECOND)

    private fun duration(seconds: Double): String =
        if (seconds < 60) "under a minute" else "about ${floor(seconds / 60 + 0.5).toInt()} min"

    /** "4.2 of 12.6 MB · about 4 min left". [total] 0: the board gave no size. */
    public fun progress(received: Long, total: Long, secondsLeft: Double?): String {
        if (total <= 0) return size(received)
        // A log can grow while it is sent.
        val got = minOf(received, total)
        val sizes = if (inKB(total)) "${kb(got)} of ${kb(total)} KB" else "${mb(got)} of ${mb(total)} MB"
        return if (secondsLeft == null) sizes else "$sizes · ${duration(secondsLeft)} left"
    }

    /** The way from the board's files to the phone's, which work without one. */
    public const val SAVED_ON_PHONE: String = "Flights Saved on This Phone"

    /**
     * Whose files these are: with a rocket and a base station both connected,
     * either one's screen may be open.
     */
    public fun on(unitName: String): String? = if (unitName.isEmpty()) null else "On $unitName"

    /** That a download cannot be stopped, before one is started and while one runs. */
    public fun cannotStop(baseStation: Boolean, started: Boolean): String = when {
        !started -> "A download can't be stopped once it has started."
        baseStation -> "Stay close and keep the app open. A download can't be stopped."
        else ->
            "Stay close and keep the app open. A download can't be stopped, and the board takes " +
                "no commands until it is done, Power Off included."
    }

    // --- The storage card ---

    public const val STORAGE_RULE: String =
        "The board keeps your most recent flights. If it needs room for the next one, it deletes " +
            "the oldest when it gets ready to fly. Download the flights you want to keep."

    public const val STORAGE_DELETED: String =
        "The board deleted its oldest flights to make room. Any that were not downloaded are gone."
}

/** How fast a file comes, by its last ten seconds. */
public class TransferRate {
    private val samples = ArrayDeque<Pair<Double, Long>>()

    /** [received] bytes are here at [seconds], on any clock that only goes forward. */
    public fun note(seconds: Double, received: Long) {
        // Another file, or the same one again.
        if (samples.lastOrNull()?.let { it.second > received || it.first > seconds } == true) samples.clear()
        if (samples.isEmpty()) start = seconds
        samples.addLast(seconds to received)
        while (samples.size > 2 && samples[1].first <= seconds - WINDOW) samples.removeFirst()
    }

    private var start = 0.0

    /** Seconds until [total] bytes are here; null while that cannot be said. */
    public fun secondsLeft(total: Long): Double? {
        val (now, got) = samples.lastOrNull() ?: return null
        val (then, had) = samples.first()
        if (now - start < SETTLE || got <= had || got >= total) return null
        return (total - got) * (now - then) / (got - had)
    }

    private companion object {
        const val WINDOW = 10.0
        const val SETTLE = 5.0
    }
}

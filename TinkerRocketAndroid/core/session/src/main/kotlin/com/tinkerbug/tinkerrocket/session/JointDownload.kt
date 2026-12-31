package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FileInfo
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import java.time.DateTimeException
import java.time.LocalDateTime
import java.time.ZoneOffset

/**
 * One download for both logs of a flight (#2210). With a rocket and a base
 * station both connected, Download on a rocket's flight first gets the base
 * station's log of it (seconds), then the flight (minutes). Port of iOS
 * `JointDownload`; both suites run
 * tests_cpp/fixtures/app_behavior/joint_download.json.
 */
public object JointDownload {

    // --- Which log ---

    /** Which log of a base station's list to get with a rocket's flight. */
    public sealed interface Pick {
        public data class Log(val name: String) : Pick

        /** Nothing on this page is old enough, and another page follows. */
        public data object NextPage : Pick

        /** The base station has none from the time of this flight. */
        public data object NoLog : Pick

        /** The flight's name has no time: the rocket's clock was never set. */
        public data object CannotTell : Pick
    }

    /** The two clocks are each set by a phone, not always the same one. */
    public const val CLOCK_SLACK_S: Long = FlightPairing.CLOCK_SLACK_S

    /**
     * A base station starts its log when it first hears a rocket that has not
     * landed, which can be hours before the launch.
     */
    public const val LOOK_BACK_S: Long = 12 * 3600

    /**
     * A rocket names its flight at the landing and a base station its log at
     * the start, so the log is the newest one begun before the flight ended.
     * [logs]: one page of the base station's list, which is newest first.
     * Whether the log really is of this flight is `FlightPairing`'s to decide,
     * once both are on the phone.
     */
    public fun pick(flight: String, logs: List<String>, more: Boolean): Pick {
        val ended = timeInName(flight) ?: return Pick.CannotTell
        var newest: String? = null
        var newestBegan = Long.MIN_VALUE
        var olderSeen = false
        for (log in logs) {
            if (!log.startsWith("lora_") || !log.endsWith(".bin")) continue
            val began = timeInName(log) ?: continue
            when {
                began > ended + CLOCK_SLACK_S -> Unit
                began < ended - LOOK_BACK_S -> olderSeen = true
                newest == null || began > newestBegan -> {
                    newest = log
                    newestBegan = began
                }
            }
        }
        if (newest != null) return Pick.Log(newest)
        // A log from before the flight's time: the next page is older still.
        return if (more && !olderSeen && logs.isNotEmpty()) Pick.NextPage else Pick.NoLog
    }

    /**
     * The time in "flight_20261230_101500.bin" or "lora_20261230_101000.bin",
     * in seconds since 1970; null for a name without one. Both boards write UTC.
     */
    public fun timeInName(name: String): Long? {
        val rest = when {
            name.startsWith("flight_") -> name.substring(7)
            name.startsWith("lora_") -> name.substring(5)
            else -> return null
        }
        if (rest.length < 15 || rest[8] != '_') return null
        // A longer run of digits is a number, not a time.
        if (rest.length > 15 && rest[15] in '0'..'9') return null
        fun number(from: Int, count: Int): Int? {
            var n = 0
            for (i in from until from + count) {
                val c = rest[i]
                if (c !in '0'..'9') return null
                n = n * 10 + (c - '0')
            }
            return n
        }
        val year = number(0, 4) ?: return null
        val month = number(4, 2) ?: return null
        val day = number(6, 2) ?: return null
        val hour = number(9, 2) ?: return null
        val minute = number(11, 2) ?: return null
        val second = number(13, 2) ?: return null
        return try {
            LocalDateTime.of(year, month, day, hour, minute, second).toEpochSecond(ZoneOffset.UTC)
        } catch (_: DateTimeException) {
            null
        }
    }

    // --- What came of it ---

    public enum class Outcome {
        /** The log is on this phone now. */
        DOWNLOADED,

        /** It was here already. */
        SAVED,
        NO_LOG,
        CANNOT_TELL,

        /** The base station did not answer, or the log did not arrive whole. */
        FAILED,
    }

    // --- The words ---

    /** Under a rocket's list while a base station is connected too. */
    public const val BEFORE: String =
        "The base station is connected too, so a download gets its log of the flight first, then the " +
            "flight. Keep the phone near the rocket and the base station until both are saved. " +
            "A download can't be stopped once it has started."

    /** While the base station's log comes. */
    public const val GETTING: String =
        "Getting the base station's log of this flight first. Keep the phone near the rocket and the base station."

    /** Under the flight afterwards; null when there is nothing to say. */
    public fun text(outcome: Outcome): String? = when (outcome) {
        Outcome.DOWNLOADED, Outcome.SAVED -> null
        Outcome.NO_LOG -> "The base station has no log from the time of this flight."
        Outcome.CANNOT_TELL ->
            "This flight has no time in its name, so the app can't tell which of the base station's " +
                "logs is of it. Download that log from the base station's LoRa Logs."
        Outcome.FAILED ->
            "The base station's log of this flight was not downloaded. Download it from the base " +
                "station's LoRa Logs: the app then puts the two together."
    }
}

/**
 * Gets the base station's log of a rocket's flight (#2210): asks the base
 * station for its list a page at a time until [JointDownload] has picked a log
 * or knows there is none, then downloads it. Whatever comes of it, the flight
 * is downloaded after it. iOS `BaseLogFetch`.
 */
public object BaseLogFetch {

    /** The log is nearly always on the first page. */
    public const val MAX_PAGES: Int = 8

    /**
     * What came of getting the base station's log of the rocket's file
     * [flight] from [base]. A base station that does not answer a list within
     * [DeviceSession.FILE_LIST_ANSWER_MS] is given up.
     *
     * [isSaved]: this phone has that file of the base station already.
     * [download] gets it and keeps it, as the base station's own Files screen
     * does; true when it is on this phone then.
     *
     * Call it where [DeviceSession.downloadFile] may be called.
     */
    public suspend fun get(
        flight: String,
        base: DeviceSession,
        isSaved: (FileInfo) -> Boolean,
        download: suspend (FileInfo) -> Boolean,
    ): JointDownload.Outcome {
        if (JointDownload.timeInName(flight) == null) return JointDownload.Outcome.CANNOT_TELL
        if (!base.isConnected.value || base.isBusyWithFile) return JointDownload.Outcome.FAILED
        var page = 0
        try {
            while (true) {
                val logs = base.fileListPage(page) ?: return JointDownload.Outcome.FAILED
                val more = base.hasMoreFiles.value && page + 1 < MAX_PAGES
                when (val pick = JointDownload.pick(flight, logs.map { it.name }, more)) {
                    is JointDownload.Pick.Log -> {
                        val log = logs.first { it.name == pick.name }
                        if (isSaved(log)) return JointDownload.Outcome.SAVED
                        return if (download(log)) JointDownload.Outcome.DOWNLOADED else JointDownload.Outcome.FAILED
                    }
                    JointDownload.Pick.NextPage -> page += 1
                    JointDownload.Pick.NoLog -> return JointDownload.Outcome.NO_LOG
                    JointDownload.Pick.CannotTell -> return JointDownload.Outcome.CANNOT_TELL
                }
            }
        } finally {
            // The base station's own screen starts at its first page.
            if (page != 0 && base.isConnected.value && !base.isBusyWithFile) base.requestFileList(0)
        }
    }
}

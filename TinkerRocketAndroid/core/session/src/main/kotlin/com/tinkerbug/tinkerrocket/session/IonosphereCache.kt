package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.Klobuchar
import kotlinx.coroutines.CancellationException
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Deferred
import kotlinx.coroutines.async
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.int
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import kotlinx.serialization.json.put
import java.io.ByteArrayInputStream
import java.io.ByteArrayOutputStream
import java.io.File
import java.io.IOException
import java.time.Instant
import java.time.LocalDate
import java.time.ZoneOffset
import java.util.zip.GZIPInputStream

/**
 * The GPS broadcast ionosphere kept on the phone (#1600 phase 5): the last
 * [Klobuchar] set read from NOAA's navigation file, with the file's date and
 * when it was fetched, so a launch site with no signal still has the set
 * fetched at home.
 *
 * One small JSON file, written beside and renamed into place as
 * [FirmwareCache] writes, and read back through [Klobuchar]'s own checks: a
 * file that does not make a valid set is no set.
 */
public class IonosphereCache(private val file: File) {

    public data class Entry(
        val klobuchar: Klobuchar,
        /** When the phone read it, epoch millis. */
        val fetchedAtMs: Long,
    )

    /** The stored set, or null if there is none or it is unreadable. */
    public fun load(): Entry? = try {
        val o = Json.parseToJsonElement(file.readText()).jsonObject
        Entry(
            Klobuchar(
                raw = o["raw"]!!.jsonArray.map { it.jsonPrimitive.int },
                gpsDay = o["gps_day"]!!.jsonPrimitive.int,
            ),
            fetchedAtMs = o["fetched_at_ms"]!!.jsonPrimitive.long,
        )
    } catch (_: Exception) {
        null
    }

    public fun store(entry: Entry): Boolean = try {
        file.parentFile?.mkdirs()
        val json = buildJsonObject {
            put("raw", JsonArray(entry.klobuchar.raw.map { JsonPrimitive(it) }))
            put("gps_day", entry.klobuchar.gpsDay)
            put("fetched_at_ms", entry.fetchedAtMs)
        }
        // A killed app must not leave half a file under the real name.
        val tmp = File(file.path + ".part")
        tmp.writeText(json.toString())
        tmp.renameTo(file)
    } catch (_: Exception) {
        false
    }
}

/**
 * Keeps an [IonosphereCache] current from NOAA's CORS archive (#1600 phase
 * 5): the set each rocket link sends as command 84 ([IonosphereOffer]).
 *
 * The file is `brdcDDD0.YYn.gz` ([Klobuchar.noaaUrl]): GPS RINEX 2, gzip,
 * with `ION ALPHA` / `ION BETA` in its header.  Today's (by the UTC date)
 * exists from early in the day and grows through it; yesterday's is the
 * fallback for a 404 just after midnight or a failed fetch.  Nothing is
 * fetched while the held set is today's.
 *
 * Nothing ever waits on the network: refreshes run in the background, at
 * app start, at each rocket connection and when the phone comes back online,
 * and a set that lands goes out with the rocket's next status frame.  Without
 * one the rocket uses its pad survey; it judges a set's age by its own
 * receiver.  The GNSS page shows the phone's set and, when it is not today's
 * and the phone is online, a Download button ([download]).
 */
public class IonosphereSource(
    /** Where refreshes run: they outlive whoever asked for them. */
    private val scope: CoroutineScope,
    private val cache: IonosphereCache,
    /**
     * An HTTP GET: the body, or null on any failure.  [HttpIonosphereFetch]
     * in the app; tests hand in gzip bytes they built.
     */
    private val fetch: suspend (String) -> ByteArray?,
    /** Epoch millis — injected, never the wall clock directly. */
    private val clock: () -> Long = System::currentTimeMillis,
) {
    private val _held = MutableStateFlow(cache.load())

    /** The set on the phone; null if it has never read one. */
    public val held: StateFlow<IonosphereCache.Entry?> = _held.asStateFlow()

    private var refresh: Deferred<IonosphereCache.Entry?>? = null

    private val _refreshing = MutableStateFlow(false)

    /** A refresh is in flight. */
    public val refreshing: StateFlow<Boolean> = _refreshing.asStateFlow()

    private val _lastDownload = MutableStateFlow<IonosphereDownload?>(null)

    /** How the last [download] went; null until one has run. */
    public val lastDownload: StateFlow<IonosphereDownload?> = _lastDownload.asStateFlow()

    /** The GPS day of today's file, by the phone's clock (UTC). */
    public fun todayGpsDay(): Int = Klobuchar.gpsDay(todayUtc())

    /** The UTC date by the phone's clock: whose file a refresh wants. */
    public fun todayUtc(): LocalDate =
        Instant.ofEpochMilli(clock()).atOffset(ZoneOffset.UTC).toLocalDate()

    /** Is the held set from today's file? */
    public fun isCurrent(): Boolean =
        (_held.value?.klobuchar?.gpsDay ?: 0) >= Klobuchar.gpsDay(todayUtc())

    /**
     * Fetch in the background unless the held set is today's.  The app calls
     * it at start, and each rocket link at its first 0xD0 frame; it never
     * blocks.
     * Returns the refresh to wait on — the running one, if there is one — or
     * null when there is nothing to do.
     */
    @Synchronized
    public fun refreshIfStale(): Deferred<IonosphereCache.Entry?>? {
        if (isCurrent()) return null
        return running() ?: start(recordOutcome = false)
    }

    /**
     * The GNSS page's Download button: fetch now, and say how it went in
     * [lastDownload].  The running refresh, if there is one (its outcome is
     * not recorded: the page shows it as in progress).
     */
    @Synchronized
    public fun download(): Deferred<IonosphereCache.Entry?> =
        running() ?: start(recordOutcome = true)

    private fun running(): Deferred<IonosphereCache.Entry?>? = refresh?.takeIf { it.isActive }

    private fun start(recordOutcome: Boolean): Deferred<IonosphereCache.Entry?> {
        _refreshing.value = true
        return scope.async {
            // A refresh that throws must not take a rocket link with it.
            val got = try {
                fetchLatest()
            } catch (e: CancellationException) {
                _refreshing.value = false
                throw e
            } catch (_: Exception) {
                null
            }
            if (recordOutcome) {
                _lastDownload.value = got?.let { IonosphereDownload.Got(it.klobuchar.gpsDay) }
                    ?: IonosphereDownload.Failed
            }
            _refreshing.value = false
            got
        }.also { refresh = it }
    }

    /** Today's file, else yesterday's; the first that reads is stored. */
    private suspend fun fetchLatest(): IonosphereCache.Entry? {
        val today = todayUtc()
        for (date in listOf(today, today.minusDays(1))) {
            val gz = fetch(Klobuchar.noaaUrl(date)) ?: continue
            val text = gunzip(gz, MAX_TEXT_BYTES)?.decodeToString() ?: continue
            val k = Klobuchar.fromRinexHeader(text, Klobuchar.gpsDay(date)) ?: continue
            // Never backwards: a refresh that reached only yesterday's file
            // must not replace today's set.
            val held = _held.value
            if (held != null && held.klobuchar.gpsDay > k.gpsDay) return IonosphereCache.Entry(k, clock())
            val entry = IonosphereCache.Entry(k, clock())
            cache.store(entry)
            _held.value = entry
            return entry
        }
        return null
    }

    public companion object {
        /**
         * The inflated file is read no further than this: the header is at
         * the top, a whole day's file is a few hundred KB, and a wrong URL
         * must not fill the heap.
         */
        public const val MAX_TEXT_BYTES: Int = 4 * 1024 * 1024

        /**
         * The content of [gz], at most [maxBytes] of it; null if it is not
         * gzip at all.  A body cut short keeps what inflated before the cut,
         * since the header it is read for comes first.
         */
        public fun gunzip(gz: ByteArray, maxBytes: Int): ByteArray? {
            val input = try {
                GZIPInputStream(ByteArrayInputStream(gz))
            } catch (_: IOException) {
                return null
            }
            val out = ByteArrayOutputStream()
            try {
                input.use { copyCapped(it, out, maxBytes) }
            } catch (_: IOException) {
                // truncated or corrupt past this point: keep what came out
            }
            return out.toByteArray()
        }
    }
}

/** How the GNSS page's last Download went (iOS `IonosphereDownload`). */
public sealed interface IonosphereDownload {
    /** A set came: the day of its file (today's, or yesterday's before today's is posted). */
    public data class Got(val gpsDay: Int) : IonosphereDownload

    /** Neither file read. */
    public data object Failed : IonosphereDownload
}

/**
 * When a rocket gets the phone's set (iOS `IonosphereOffer`): command 84 on
 * its own, sent from the rocket's 0xD0 status, and command 75 (Gyro
 * Calibration) for firmware from before command 84.
 */
public object IonosphereOffer {
    /**
     * The phone's set when the rocket should have it: newer than the set the
     * rocket reports storing (its 0xD0 `ionoGpsDay`; 0: none, or no report)
     * and than any already offered on this connection.  Null otherwise, so an
     * older phone never replaces a newer set and a refused offer is not
     * repeated every second.
     */
    public fun setToSend(phone: Klobuchar?, rocketDay: Int, offeredDay: Int = 0): Klobuchar? =
        phone?.takeIf { it.gpsDay > rocketDay && it.gpsDay > offeredDay }
}

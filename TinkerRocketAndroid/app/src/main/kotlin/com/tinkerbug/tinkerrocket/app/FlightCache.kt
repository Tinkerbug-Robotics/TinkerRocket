package com.tinkerbug.tinkerrocket.app

import android.content.Context
import android.content.Intent
import androidx.core.content.FileProvider
import java.io.File
import java.time.Instant
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.CsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FlightFigures
import com.tinkerbug.tinkerrocket.protocol.FlightFiles
import com.tinkerbug.tinkerrocket.protocol.FlightSettingsData
import com.tinkerbug.tinkerrocket.protocol.FlightSource
import com.tinkerbug.tinkerrocket.protocol.FlightSummary
import com.tinkerbug.tinkerrocket.protocol.MessageParser
import com.tinkerbug.tinkerrocket.protocol.MsgType
import com.tinkerbug.tinkerrocket.session.SavedFlightText
import com.tinkerbug.tinkerrocket.session.UnitSystem

/**
 * On-phone flight storage — the iOS FileCache mirror.
 *
 * `filesDir/BinaryCache` and `filesDir/CSVCache`: durable app files, NEVER
 * `cacheDir`, because the OS may purge that under storage pressure and this is
 * field data that only exists here until it's exported.
 *
 * Extracted from FilesScreen for #635: nothing about reading these needs a BLE
 * connection, but they used to be private to the screen that does. Saved
 * Flights browses the same layout with no device attached.
 */
internal object FlightCache {

    fun binDir(context: Context): File =
        File(context.filesDir, "BinaryCache").apply { mkdirs() }

    fun csvDir(context: Context): File =
        File(context.filesDir, "CSVCache").apply { mkdirs() }

    fun binFileFor(context: Context, name: String): File =
        File(binDir(context), name)

    // #1062: a legacy base-station log is ALREADY a .csv (pre-a53d337 boards
    // wrote ASCII); appending a second extension pointed hasCsv, Share and
    // Chart at a "lora_003.csv.csv" that was never written.
    fun csvFileFor(context: Context, name: String): File =
        File(csvDir(context), if (name.endsWith(".csv")) name else name.removeSuffix(".bin") + ".csv")

    fun summaryFileFor(context: Context, name: String): File =
        File(csvDir(context), name.removeSuffix(".bin") + ".json")

    private fun isUnitId(id: String): Boolean =
        id.length in 1..16 && id.all { it in '0'..'9' || it in 'a'..'f' || it in 'A'..'F' }

    /**
     * The name a board's flight is cached under on this phone. Boards name logs
     * on their own — `flight_<n>.bin` when no phone has synced the time — so
     * two boards can both write `flight_3.bin`, and caching by that name alone
     * let the second download replace the first board's flight. The unit ID
     * keeps them apart: "flight_3.bin" from a1cae150 is cached as
     * "flight_3__a1cae150.bin", and its CSV and summary follow. Only rocket
     * flights (`flight_*`); base-station logs keep their names. An empty or
     * malformed unit ID keeps the board's name, as before. Same as iOS
     * `FileCache.cacheName(for:unitID:)`.
     */
    fun cacheName(boardName: String, unitId: String): String {
        if (!boardName.startsWith("flight_") || !isUnitId(unitId)) return boardName
        val dot = boardName.lastIndexOf('.')
        val stem = if (dot > 0) boardName.substring(0, dot) else boardName
        val ext = if (dot > 0) boardName.substring(dot) else ""
        if (stem.endsWith("__$unitId")) return boardName
        return "${stem}__$unitId$ext"
    }

    /** The unit ID a cache name carries ("flight_3__a1cae150.bin" -> "a1cae150"), or null. */
    fun unitIdInCacheName(name: String): String? {
        val stem = name.substringBeforeLast('.')
        val i = stem.lastIndexOf("__")
        if (i < 0) return null
        return stem.substring(i + 2).takeIf(::isUnitId)
    }

    /**
     * The name this unit's copy of a board file is cached under: the
     * unit-qualified name, or the board's own name for a copy downloaded before
     * unit IDs were added that is not known to be another unit's (its summary's
     * `source.unit_id`). An old copy with no `source` keeps reading as
     * downloaded, as it did before. Same as iOS `BLEDevice.cachedName(for:)`.
     */
    fun cachedName(context: Context, boardName: String, unitId: String): String {
        val qualified = cacheName(boardName, unitId)
        if (qualified == boardName) return qualified
        if (binFileFor(context, qualified).exists() || csvFileFor(context, qualified).exists()) return qualified
        val legacy = binFileFor(context, boardName).exists() || csvFileFor(context, boardName).exists()
        if (!legacy) return qualified
        val owner = summaryFileFor(context, boardName).takeIf { it.exists() }
            ?.let { runCatching { FlightSummary.sourceFromJson(it.readText()) }.getOrNull() }
            ?.unitId
        return if (owner == null || owner == unitId) boardName else qualified
    }

    /**
     * #1658: the FC's board for a flight whose summary predates
     * `settings.board`, read from the first flight-settings frame in its log.
     * null when the log predates the field (v9, #413) or cannot be read. It
     * reads the whole .bin, so call it off the main thread.
     */
    fun boardFromLog(bin: File): String? = runCatching {
        MessageParser.firstFrame(bin.readBytes(), MsgType.FLIGHT_SETTINGS)
            ?.let { FlightSettingsData.decode(it.payload) }
            ?.boardRevName
    }.getOrNull()

    /**
     * One downloaded flight as it exists on the phone.
     *
     * A flight can be half-present: the download writes the `.bin` first and
     * keeps it even if CSV conversion throws, deliberately, so a converter bug
     * never costs the data. So [csv] is nullable and the UI has to cope with a
     * `.bin` that can't be charted yet.
     */
    data class SavedFlight(
        val name: String,          // "flight_20260729_163740.bin"
        val bin: File?,
        val csv: File?,
        val sizeBytes: Long,
        val lastModified: Long,
        /** The numbers from the `.json` sidecar (#1091 item 4). */
        val figures: FlightFigures = FlightFigures(),
        /**
         * A base station's log: the flights heard in it (of the one rocket, for
         * a per-rocket CSV). Null when the summary predates them;
         * [refreshSummary] works them out.
         */
        val radioFlights: List<FlightFigures>? = null,
        /**
         * #1658: the rocket and computer it was downloaded from (summary
         * `source`); null for flights downloaded before the app recorded it.
         */
        val source: FlightSource? = null,
        /**
         * #1658: the FC's board from the log (summary `settings.board`). null
         * when the summary predates the field; the row then reads the log.
         */
        val fcBoard: String? = null,
        /**
         * One rocket's CSV of a base-station log ([bsLogSplit] is set by
         * [listSavedFlights] for "lora_X_rocketN.csv"): the rocket, and the
         * combined log it was split from. Null for the combined log and for
         * everything else.
         */
        val bsLogSplit: FlightFiles.BsRocketSplit? = null,
    ) {
        /** The rocket a per-rocket CSV holds; null for every other entry. */
        val bsLogRocketId: Int? get() = bsLogSplit?.rocketId

        /** The `.bin`-form name of the log a per-rocket CSV was split from. */
        val bsLogName: String? get() = bsLogSplit?.combined?.let { it.removeSuffix(".csv") + ".bin" }

        /** What a base station heard, and not a rocket's own log. */
        val isLoraLog: Boolean get() = name.startsWith("lora_")

        /** When it flew, from its name; null when the board had no time. */
        val flightDate: Instant? get() = FlightFiles.flightTimestampUtc(csvName)

        /** By its cached name ([cachedName]): a legacy base-station log's is a CSV's. */
        fun isNamed(cachedName: String): Boolean = name == cachedName || csvName == cachedName

        private val csvName: String get() = name.removeSuffix(".bin") + ".csv"

        /**
         * Saved by an app from before some of the numbers, with the log to work
         * them out from.
         */
        val needsNewSummary: Boolean get() = when {
            bin == null || csv == null -> false
            isLoraLog -> radioFlights == null
            else -> (figures.version ?: 1) < FlightSummary.CURRENT_VERSION
        }

        /** The family of the board that flew it; null when neither the summary nor the log says. */
        val boardFamily: BoardFamily?
            get() = BoardFamily.of(source?.fcBoard ?: fcBoard, source?.ocBoard, source?.fcFw, source?.ocFw)

        /** Its highest altitude and speed, for a list. */
        fun headline(system: UnitSystem): String? =
            if (isLoraLog) radioFlights?.let { SavedFlightText.radioHeadline(it, system) }
            else SavedFlightText.headline(figures, system)

        /**
         * A unit-qualified cache name reads "flight_3 · a1cae150"; one rocket's
         * CSV of a base-station log reads "lora_20261024_101500 · Rocket 2".
         */
        val displayName: String get() {
            bsLogSplit?.let { return "${it.combined.removeSuffix(".csv")} · Rocket ${it.rocketId}" }
            val stem = name.removeSuffix(".bin")
            val unit = unitIdInCacheName(name) ?: return stem
            return stem.dropLast(unit.length + 2) + " · " + unit
        }
        val hasCsv: Boolean get() = csv != null
        /** #1067: a bin-only flight (converter failed) is still exportable. */
        val hasAnyFile: Boolean get() = bin != null || csv != null
    }

    /**
     * Everything downloaded to this phone, newest first.
     *
     * Unions both directories rather than listing one: a `.bin` whose CSV
     * conversion failed still belongs in the list (it can be shared and
     * re-converted), and a `.csv` whose `.bin` was cleared is still chartable.
     *
     * A base-station log that holds several rockets also has one CSV per
     * rocket ([cacheBaseStationCsvs]). Each is its own entry, right under the
     * log in rocket order, sharing the log's `.bin` (iOS
     * `FileCache.listCachedFlights`).
     */
    fun listSavedFlights(context: Context): List<SavedFlight> {
        val bins = binDir(context).listFiles()?.filter { it.isFile && it.name.endsWith(".bin") }
            ?: emptyList()
        val allCsvs = csvDir(context).listFiles()?.filter { it.isFile && it.name.endsWith(".csv") }
            ?: emptyList()
        val (splitCsvs, csvs) = allCsvs.partition { FlightFiles.bsRocketSplit(it.name) != null }

        val names = LinkedHashSet<String>()
        bins.forEach { names += it.name }
        csvs.forEach { names += it.name.removeSuffix(".csv") + ".bin" }

        val flights = names.map { name ->
            val bin = bins.firstOrNull { it.name == name }
            val csv = csvs.firstOrNull { it.name == name.removeSuffix(".bin") + ".csv" }
            // #1658: one read, three independent decodes (#1077): a block that
            // fails to parse never blanks another.
            val summaryText = summaryFileFor(context, name).takeIf { it.exists() }
                ?.let { runCatching { it.readText() }.getOrNull() }
            SavedFlight(
                name = name,
                bin = bin,
                csv = csv,
                // Prefer the .bin's size — it's what came off the board, and
                // what a "how big was this flight" glance means.
                sizeBytes = bin?.length() ?: csv?.length() ?: 0L,
                lastModified = maxOf(bin?.lastModified() ?: 0L, csv?.lastModified() ?: 0L),
                figures = summaryText?.let(FlightFigures::fromJson) ?: FlightFigures(),
                radioFlights = if (name.startsWith("lora_")) summaryText?.let(FlightFigures::radioFromJson) else null,
                source = summaryText?.let(FlightSummary::sourceFromJson),
                fcBoard = summaryText?.let(FlightSummary::boardFromJson),
            )
        }
        val splits = splitCsvs.map { csv ->
            val split = FlightFiles.bsRocketSplit(csv.name)!!
            val logBin = split.combined.removeSuffix(".csv") + ".bin"
            // The log's summary has every rocket's flights.
            val heard = flights.firstOrNull { it.name == logBin }?.radioFlights
            SavedFlight(
                name = csv.name.removeSuffix(".csv") + ".bin",
                // The log's .bin rides along on Share: the post-flight tools
                // read the binary, and it belongs to every rocket in it.
                bin = bins.firstOrNull { it.name == logBin },
                csv = csv,
                // Its own size: the shared .bin's would read as if each rocket
                // had the whole log.
                sizeBytes = csv.length(),
                lastModified = csv.lastModified(),
                bsLogSplit = split,
                radioFlights = heard?.filter { it.rocketId == split.rocketId },
            )
        }
        return newestFirst(flights + splits)
    }

    /**
     * The newest flight first; one whose name has no date goes by its
     * download (iOS `listCachedFlights`). Each base-station log's per-rocket
     * CSVs come right under it in rocket order. They are written a moment
     * after the combined one, so their own dates would put them above it; they
     * sort by the log's.
     */
    private fun newestFirst(all: List<SavedFlight>): List<SavedFlight> {
        val dates = all.associate { it.name to (it.flightDate?.toEpochMilli() ?: it.lastModified) }
        fun date(f: SavedFlight): Long = dates[f.bsLogName] ?: dates.getValue(f.name)
        return all.sortedWith(
            compareByDescending<SavedFlight> { date(it) }
                .thenBy { it.bsLogName ?: it.name }
                .thenBy { it.bsLogRocketId ?: -1 },
        )
    }

    /**
     * Render a base-station log into the CSV cache: the combined CSV under the
     * usual name and, when the log holds more than one rocket, one CSV per
     * rocket ID beside it. A single-rocket log gets no split, because it would
     * be the combined file again. Splits left by an earlier rendering of the
     * same log are removed first, so a re-download cannot leave a rocket that
     * is no longer in it. The flights heard go beside them, in the summary
     * file (T08-S12). Returns how many per-rocket CSVs were written.
     * iOS `FileCache.cacheBaseStationLogCSVs`.
     */
    fun cacheBaseStationCsvs(context: Context, name: String, rendered: BsLogCsvGenerator.Rendered): Int {
        val combined = csvFileFor(context, name)
        combined.writeText(rendered.combined)
        summaryFileFor(context, name).writeText(rendered.summaryJson)
        removeBaseStationSplits(context, combined.name)
        if (rendered.byRocket.size < 2) return 0
        for (r in rendered.byRocket) {
            File(csvDir(context), FlightFiles.bsRocketCsvName(combined.name, r.rocketId)).writeText(r.csv)
        }
        return rendered.byRocket.size
    }

    /**
     * Work the summary of an older download out again from its log, for the
     * numbers it was saved without. What the summary says about where the
     * flight came from stays: the log doesn't know all of it. Reads the whole
     * log, so call it off the main thread. The flight as it is now; null when
     * the log can't be read. iOS `FileCache.refreshSummary(of:)`.
     */
    fun refreshSummary(context: Context, flight: SavedFlight): SavedFlight? = runCatching {
        val bin = flight.bin?.takeIf { flight.needsNewSummary } ?: return null
        val json = if (flight.isLoraLog) {
            BsLogCsvGenerator().summaryJson(bin.readBytes())
        } else {
            val summary = CsvGenerator().summary(bin.readBytes())
            summary.copy(source = flight.source ?: summary.source).toJson()
        }
        summaryFileFor(context, flight.bsLogName ?: flight.name).writeText(json)
        savedFlight(context, flight.name)
    }.getOrNull()

    /** A saved flight by its cached name ([cachedName]). */
    fun savedFlight(context: Context, name: String): SavedFlight? =
        listSavedFlights(context).firstOrNull { it.isNamed(name) }

    private fun removeBaseStationSplits(context: Context, combinedCsvName: String) {
        csvDir(context).listFiles()
            ?.filter { FlightFiles.bsRocketSplit(it.name)?.combined == combinedCsvName }
            ?.forEach { runCatching { it.delete() } }
    }

    /**
     * #1067: share a flight as every file that exists for it — the raw `.bin`,
     * the converted `.csv` and the `.json` summary — through the app's
     * FileProvider, as iOS does. The post-flight tools take the `.bin` as
     * their only input; sharing the CSV alone stranded every Android log on
     * the phone, and once the board copy was deleted that was the only copy.
     * No-op if none of the files exist. `file_paths.xml` already exposes all
     * of filesDir, so BinaryCache needs no manifest change.
     */
    /**
     * #1080: delete one downloaded flight from THIS PHONE — the .bin, the
     * .csv and the summary sidecar together, the way iOS's swipe-to-delete
     * does. Both platforms store downloads in durable storage on purpose (a
     * purgeable cache dir would lose a flight the operator has not exported
     * yet), so nothing reclaims the space on its own: before this the only
     * remedy on Android was Settings -> Clear storage, which also takes the
     * profiles, the checklists and the offline map tiles with it.
     *
     * Deliberately NOT a device delete: the board keeps its copy (BLE cmd 3
     * is the other verb, on the Files screen).
     */
    fun deleteSavedFlight(context: Context, flight: SavedFlight) {
        // One rocket's CSV of a shared base-station log: the .bin and the
        // combined CSV belong to every rocket in it, so they stay.
        if (flight.bsLogSplit != null) {
            flight.csv?.let { runCatching { it.delete() } }
            return
        }
        // A base-station log takes its per-rocket CSVs with it.
        if (flight.name.startsWith("lora_")) {
            removeBaseStationSplits(context, csvFileFor(context, flight.name).name)
        }
        listOfNotNull(
            flight.bin,
            flight.csv,
            summaryFileFor(context, flight.name).takeIf { it.exists() },
        ).forEach { runCatching { it.delete() } }
    }

    /**
     * What sharing them sends: each one's CSV, log and summary, once: the
     * rockets of one base station log share its .bin and its summary.
     */
    fun files(context: Context, flights: List<SavedFlight>): List<File> = flights
        .flatMap { listOfNotNull(it.bin, it.csv, summaryFileFor(context, it.bsLogName ?: it.name)) }
        .filter { it.exists() }.distinct()

    fun share(context: Context, flights: List<SavedFlight>) {
        val present = files(context, flights)
        if (present.isEmpty()) return
        val uris = ArrayList(present.map {
            FileProvider.getUriForFile(context, "${context.packageName}.files", it)
        })
        val label = present.firstOrNull { it.name.endsWith(".bin") }?.name ?: present.first().name
        context.startActivity(
            Intent.createChooser(
                Intent(Intent.ACTION_SEND_MULTIPLE).apply {
                    type = "*/*"
                    putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris)
                    addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
                },
                "Share ${if (flights.size > 1) "${flights.size} flights" else label.removeSuffix(".bin")}",
            ),
        )
    }

    /**
     * #854 item 2: "already downloaded" used to be `csv.exists()`, so a short
     * transfer that got written rendered as complete forever, with no way to
     * re-pull until the cache was cleared. The download keeps the raw bytes
     * (`binFileFor`), so when the board advertises a size, the cached copy
     * counts only if it matches — the same rule as iOS's
     * `isFlightCached(_:expectedSize:)`. With no advertised size, existence
     * is all there is to go on.
     */
    fun isCachedComplete(context: Context, name: String, expectedSize: Long): Boolean {
        if (!csvFileFor(context, name).exists()) return false
        if (expectedSize <= 0L) return true
        val raw = binFileFor(context, name)
        return raw.exists() &&
            FlightFiles.cachedSizeSatisfiesListing(raw.length(), expectedSize, shortDownload(context, name))
    }

    private const val SHORT_DOWNLOADS = "flight_cache_short_downloads"

    /**
     * A download the board ended itself short of its listing, kept (see
     * DownloadResult.Success.isShortOfListing): remember both sizes so the row
     * reads as downloaded for THAT listing instead of offering the same short
     * download forever. iOS: FileCache.recordShortDownload.
     */
    fun recordShortDownload(context: Context, name: String, listedSize: Long, receivedSize: Long) {
        context.getSharedPreferences(SHORT_DOWNLOADS, Context.MODE_PRIVATE).edit()
            .putString(name, "$listedSize:$receivedSize").apply()
    }

    fun shortDownload(context: Context, name: String): FlightFiles.ShortDownload? {
        val v = context.getSharedPreferences(SHORT_DOWNLOADS, Context.MODE_PRIVATE)
            .getString(name, null) ?: return null
        val parts = v.split(':')
        val listed = parts.getOrNull(0)?.toLongOrNull() ?: return null
        val received = parts.getOrNull(1)?.toLongOrNull() ?: return null
        return FlightFiles.ShortDownload(listed, received)
    }
}

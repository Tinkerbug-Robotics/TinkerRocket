package com.tinkerbug.tinkerrocket.app

import android.content.Context
import android.content.Intent
import android.util.Log
import androidx.core.content.FileProvider
import java.io.File
import java.time.Instant
import java.util.UUID
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.BsLogCsvGenerator
import com.tinkerbug.tinkerrocket.protocol.CsvGenerator
import com.tinkerbug.tinkerrocket.protocol.FlightBaseLogs
import com.tinkerbug.tinkerrocket.protocol.FlightFigures
import com.tinkerbug.tinkerrocket.protocol.FlightFile
import com.tinkerbug.tinkerrocket.protocol.FlightFiles
import com.tinkerbug.tinkerrocket.protocol.FlightPairing
import com.tinkerbug.tinkerrocket.protocol.FlightSettingsData
import com.tinkerbug.tinkerrocket.protocol.FlightSource
import com.tinkerbug.tinkerrocket.protocol.FlightSummary
import com.tinkerbug.tinkerrocket.protocol.MessageParser
import com.tinkerbug.tinkerrocket.protocol.MsgType
import com.tinkerbug.tinkerrocket.session.SavedFlightText
import com.tinkerbug.tinkerrocket.session.UnitSystem
import kotlin.math.abs
import kotlin.math.roundToLong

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

    /** #2210: a base station log on a rocket flight's page. */
    data class BaseLogOnFlight(
        val log: SavedFlight,
        /** How it came to be there. */
        val basis: FlightPairing.Basis,
        /** The flight in that log; null where the app cannot tell which it is. */
        val heard: FlightFigures?,
        /**
         * This rocket's CSV of a log that holds several rockets; null for a
         * log of one rocket, which has none.
         */
        val split: SavedFlight? = null,
    ) {
        /**
         * What the flight's page opens: this rocket's part of the log where
         * the log has parts.
         */
        val shown: SavedFlight get() = split ?: log
    }

    /**
     * #2210: a base station log with a flight's rocket and flight ID that was
     * not put on it.
     */
    data class RefusedBaseLog(val log: SavedFlight, val why: FlightPairing.Why)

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
        /** A base station's log: its summary's version (a rocket's is in [figures]). */
        val radioVersion: Int? = null,
        // #2210: one flight, both logs. Worked out by [listSavedFlights] from
        // the summaries (FlightPairing), not kept in any file.
        /** A rocket's flight: the base station logs that heard it. */
        val baseLogs: List<BaseLogOnFlight> = emptyList(),
        /**
         * A rocket's flight: logs with its rocket and flight ID that were not
         * put on it, and why.
         */
        val refusedBaseLogs: List<RefusedBaseLog> = emptyList(),
        /**
         * A base station's log, or one rocket's CSV of it: the rocket flights
         * it is on, by name. It is on their pages then, and no entry of its own.
         */
        val onFlights: List<String> = emptyList(),
        /**
         * A base station's log of several rockets: its per-rocket CSVs that
         * are entries of their own, by name (a rocket with no flight of this
         * log on this phone). The log stays on the phone while it has one.
         */
        val listedParts: List<String> = emptyList(),
    ) {
        /** An entry of its own in Saved Flights. */
        val isListed: Boolean get() = onFlights.isEmpty()

        /**
         * A base station's log: deleting the entries [going] takes it along.
         * It stays while another flight has it, or another rocket's CSV of it
         * is an entry of its own. iOS `CachedFlight.goes(with:)`.
         */
        fun goesWith(going: Set<String>): Boolean =
            onFlights.all { it in going } && listedParts.all { it in going }

        /**
         * The name its log has on the board ("lora_20261230_101000.bin"; one
         * from before the binary logs is a CSV there, "lora_003.csv"): what a
         * flight's summary names a base station log by, on both phones.
         */
        val logName: String get() = bin?.name ?: bsLogSplit?.combined ?: csvName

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
            isLoraLog -> radioFlights == null || (radioVersion ?: 1) < FlightSummary.CURRENT_VERSION
            else -> (figures.version ?: 1) < FlightSummary.CURRENT_VERSION
        }

        /** What FlightPairing goes by for a rocket's flight. */
        val pairingFacts: FlightPairing.Rocket get() = FlightPairing.Rocket(
            name = name,
            networkId = figures.radio?.networkId ?: source?.networkId,
            rocketId = figures.radio?.rocketId ?: source?.rocketId,
            flightIds = figures.radio?.flightIds.orEmpty() + listOfNotNull(source?.flightId),
            frames = figures.radio?.frames?.toSet(),
            maxAltitudeM = figures.maxAltitudeM,
            landing = figures.landing,
            endedAt = flightDate,
            added = figures.baseLogs.added,
            removed = figures.baseLogs.removed,
        )

        /**
         * What FlightPairing goes by for the flights in a base station's log.
         * The times are from the start of the log, which its name gives where
         * a phone had set the base station's clock.
         */
        val heardFacts: List<FlightPairing.Heard> get() {
            val began = flightDate
            fun at(seconds: Double?): Instant? = seconds?.let { began?.plusMillis((it * 1000).roundToLong()) }
            return radioFlights.orEmpty().mapIndexedNotNull { index, flight ->
                val rocket = flight.rocketId ?: return@mapIndexedNotNull null
                FlightPairing.Heard(
                    log = logName, index = index,
                    networkId = flight.radio?.networkId, rocketId = rocket,
                    flightIds = flight.radio?.flightIds.orEmpty(),
                    frames = flight.radio?.frames?.toSet(),
                    maxAltitudeM = flight.maxAltitudeM, landing = flight.landing,
                    landed = flight.landingHeard,
                    from = at(flight.fromS), to = at(flight.toS),
                )
            }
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

        /**
         * #2210: shared as one flight file ([flightFile]): a rocket's flight
         * that has its log. A base station's log, and a flight saved without
         * its log, go as the files they are.
         */
        val goesAsFlightFile: Boolean get() = !isLoraLog && bin != null

        /**
         * The tables of the flight, for a spreadsheet: its CSV and those of
         * the base station logs on it, this rocket's part of a log that has
         * parts. The flight file leaves them out. iOS `CachedFlight.tables`.
         */
        val tables: List<File> get() = (listOfNotNull(csv) + baseLogs.mapNotNull { it.shown.csv }).distinct()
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
            val figures = summaryText?.let(FlightFigures::fromJson) ?: FlightFigures()
            SavedFlight(
                name = name,
                bin = bin,
                csv = csv,
                // Prefer the .bin's size — it's what came off the board, and
                // what a "how big was this flight" glance means.
                sizeBytes = bin?.length() ?: csv?.length() ?: 0L,
                lastModified = maxOf(bin?.lastModified() ?: 0L, csv?.lastModified() ?: 0L),
                figures = figures,
                radioFlights = if (name.startsWith("lora_")) summaryText?.let(FlightFigures::radioFromJson) else null,
                source = summaryText?.let(FlightSummary::sourceFromJson),
                fcBoard = summaryText?.let(FlightSummary::boardFromJson),
                radioVersion = figures.version.takeIf { name.startsWith("lora_") },
            )
        }
        val splits = splitCsvs.map { csv ->
            val split = FlightFiles.bsRocketSplit(csv.name)!!
            val logBin = split.combined.removeSuffix(".csv") + ".bin"
            // The log's summary has every rocket's flights.
            val log = flights.firstOrNull { it.name == logBin }
            val heard = log?.radioFlights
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
                radioVersion = log?.radioVersion,
            )
        }
        return newestFirst(putLogsOnFlights(flights + splits))
    }

    /**
     * #2210: which base station log is of which rocket flight, from the
     * summaries alone (FlightPairing). Each flight gets its logs, and each log
     * the flights it is on. Of a log that holds several rockets, each rocket's
     * CSV goes with that rocket's flights, whose page opens it. iOS
     * `FileCache.putLogsOnFlights`.
     */
    private fun putLogsOnFlights(all: List<SavedFlight>): List<SavedFlight> {
        val logs = all.filter { it.isLoraLog && it.bsLogSplit == null }
        if (logs.isEmpty()) return all
        val rockets = all.filter { !it.isLoraLog }
        val pairs = FlightPairing.pair(
            rockets = rockets.map { it.pairingFacts },
            heard = logs.flatMap { it.heardFacts },
            logs = logs.map { it.logName },
        )
        if (pairs.links.isEmpty() && pairs.refusals.isEmpty()) return all

        val logsByName = logs.associateBy { it.logName }
        /** The flight in the log that a link is of; null where the app cannot tell. */
        fun heard(link: FlightPairing.Link): FlightFigures? =
            link.index?.let { logsByName[link.log]?.radioFlights?.getOrNull(it) }
        // One rocket's CSV of a log, by the log and the rocket. It goes with
        // that rocket's flights: the flight heard, else the flight's own rocket.
        fun part(link: FlightPairing.Link, flight: SavedFlight): Pair<String, Int>? =
            (heard(link)?.rocketId ?: flight.pairingFacts.rocketId)?.let { link.log to it }
        val flightsOfPart = mutableMapOf<Pair<String, Int>, List<String>>()
        for (rocket in rockets) {
            for (link in pairs.links[rocket.name].orEmpty()) {
                val key = part(link, rocket) ?: continue
                flightsOfPart[key] = (flightsOfPart[key].orEmpty() + rocket.name).distinct()
            }
        }
        // Another rocket's CSV, with no flight of its own here, stays an entry.
        val parts = all.filter { it.bsLogSplit != null }.associate { csv ->
            val key = csv.logName to csv.bsLogSplit!!.rocketId
            key to csv.copy(onFlights = flightsOfPart[key].orEmpty())
        }
        val whole = logs.associate { log ->
            log.logName to log.copy(
                onFlights = pairs.flights(log.logName),
                listedParts = parts.filter { (key, csv) -> key.first == log.logName && csv.isListed }
                    .map { it.value.name }.sorted(),
            )
        }
        return all.map { flight ->
            when {
                flight.bsLogSplit != null -> parts[flight.logName to flight.bsLogSplit.rocketId] ?: flight
                flight.isLoraLog -> whole[flight.logName] ?: flight
                else -> flight.copy(
                    baseLogs = pairs.links[flight.name].orEmpty().distinctBy { it.log }.mapNotNull { link ->
                        val log = whole[link.log] ?: return@mapNotNull null
                        BaseLogOnFlight(log, link.basis, heard(link), split = part(link, flight)?.let { parts[it] })
                    },
                    refusedBaseLogs = pairs.refusals[flight.name].orEmpty().mapNotNull { refusal ->
                        whole[refusal.log]?.let { RefusedBaseLog(it, refusal.why) }
                    },
                )
            }
        }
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
        val file = summaryFileFor(context, flight.bsLogName ?: flight.name)
        if (flight.isLoraLog) {
            file.writeText(BsLogCsvGenerator().summaryJson(bin.readBytes()))
        } else {
            val summary = CsvGenerator().summary(bin.readBytes()).let { it.copy(source = flight.source ?: it.source) }
            // #2210: what was decided by hand about its base station logs
            // stays, as the file has it now: reading the log takes seconds, and
            // a log may have been taken off on the flight's page meanwhile.
            synchronized(summaryLock) {
                file.writeText(summary.copy(baseLogs = baseLogDecisions(context, flight.name)).toJson())
            }
        }
        savedFlight(context, flight.name)
    }.getOrNull()

    /** One at a time reads a flight's summary, changes it and writes it back. */
    private val summaryLock = Any()

    /**
     * #2210: a base station log's summary from before the app kept what puts
     * a log on a flight is worked out again from its log. They are small, so
     * every one is done at once; a rocket's own summary waits for its page (a
     * rocket's log takes seconds to read). Reads the logs, so call it off the
     * main thread. True when a summary changed. iOS
     * `FileCache.refreshBaseLogSummaries`.
     */
    fun refreshBaseLogSummaries(context: Context): Boolean {
        var changed = false
        for (log in listSavedFlights(context)) {
            if (!log.isLoraLog || log.bsLogSplit != null || !log.needsNewSummary) continue
            if (refreshSummary(context, log) != null) changed = true
        }
        return changed
    }

    /**
     * #2210: put a base station log on a flight by hand, or take it off.
     * [logName] is the log's [SavedFlight.logName]. Kept in the flight's
     * summary file (`base_logs`), which is made if the flight has none; every
     * other key in it stays. False when it could not be written. iOS
     * `FileCache.setBaseLog`.
     */
    fun setBaseLog(context: Context, logName: String, on: Boolean, flight: SavedFlight): Boolean {
        if (flight.isLoraLog) return false
        val file = summaryFileFor(context, flight.name)
        return runCatching {
            synchronized(summaryLock) {
                val old = file.takeIf { it.exists() }?.readText()
                val decided = old?.let(FlightFigures::fromJson)?.baseLogs ?: FlightBaseLogs()
                file.writeText(decided.with(logName, on).writtenInto(old))
            }
        }.isSuccess
    }

    /**
     * #2210: what a person decided about the base station logs of the flight
     * saved under [name], so reading its log again, or a new download of it,
     * keeps them. null: nothing.
     */
    fun baseLogDecisions(context: Context, name: String): FlightBaseLogs? =
        summaryFileFor(context, name).takeIf { it.exists() }
            ?.let { runCatching { it.readText() }.getOrNull() }
            ?.let(FlightFigures::fromJson)?.baseLogs?.takeUnless { it.isEmpty }

    /** A saved flight by its cached name ([cachedName]). */
    fun savedFlight(context: Context, name: String): SavedFlight? =
        listSavedFlights(context).firstOrNull { it.isNamed(name) }

    private fun removeBaseStationSplits(context: Context, combinedCsvName: String) {
        csvDir(context).listFiles()
            ?.filter { FlightFiles.bsRocketSplit(it.name)?.combined == combinedCsvName }
            ?.forEach { runCatching { it.delete() } }
    }

    /**
     * #2210: delete saved flights, each with the base station logs on it that
     * are then on no other flight. A log two flights share goes with the last
     * of them. iOS `FileCache.deleteSavedFlights`.
     */
    fun deleteSavedFlights(context: Context, flights: List<SavedFlight>) {
        // As the phone has them now, before anything goes: a log taken off a
        // flight on its page a moment ago is no longer that flight's to take
        // along.
        val names = flights.map { it.name }.toSet()
        val on = listSavedFlights(context).filter { it.name in names }.flatMap { it.baseLogs }
        flights.forEach { deleteSavedFlight(context, it) }
        // A log goes, its rockets' CSVs with it, when nothing left on the
        // phone is of it. Else only the CSV of the rocket whose flight went,
        // unless another flight of that rocket still opens it.
        on.map { it.log }.distinctBy { it.name }.filter { it.goesWith(names) }
            .forEach { deleteSavedFlight(context, it) }
        on.mapNotNull { it.split }.distinctBy { it.name }.filter { it.goesWith(names) }
            .forEach { deleteSavedFlight(context, it) }
    }

    /**
     * How many of the flights' base station logs deleting them takes along:
     * those on no other flight, with no other rocket's CSV still an entry.
     * iOS `FileCache.logsGoing(with:)`.
     */
    fun logsGoing(flights: List<SavedFlight>): Int {
        val going = flights.map { it.name }.toSet()
        return flights.flatMap { it.baseLogs }.map { it.log }.distinctBy { it.name }.count { it.goesWith(going) }
    }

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
     * Their files as they are: each one's CSV, log and summary, and those of
     * the base station logs on it with its own rocket's CSV of each (#2210),
     * once: the rockets of one base station log share its .bin and its
     * summary, and two flights may share a log. What sharing sends of a base
     * station's log, and of a flight saved without its log.
     */
    fun files(context: Context, flights: List<SavedFlight>): List<File> = flights
        .flatMap { flight -> listOf(flight) + flight.baseLogs.flatMap { listOfNotNull(it.log, it.split) } }
        .flatMap { listOfNotNull(it.bin, it.csv, summaryFileFor(context, it.bsLogName ?: it.name)) }
        .filter { it.exists() }.distinct()

    /**
     * As iOS trims a rocket's name, so both phones write the same name in a
     * flight file. The characters are those of iOS's `whitespacesAndNewlines`,
     * each by its number: Kotlin's `trim` takes U+001C to U+001F as well and
     * leaves U+0085 and U+200B.
     */
    private fun trimmed(text: String): String = text.trim {
        it in '\u0009'..'\u000D' || it == ' ' || it == '\u0085' || it == '\u00A0' || it == '\u1680' ||
            it in '\u2000'..'\u200B' || it == '\u2028' || it == '\u2029' || it == '\u202F' || it == '\u205F' ||
            it == '\u3000'
    }

    /**
     * #2210: the flight as one flight file, which is what sharing sends of a
     * rocket's flight: its log, its summary and the logs of the base stations
     * that heard it. null for a base station's log and for a flight saved
     * without its log, which go as the files they are. iOS
     * `CachedFlight.flightFile`.
     */
    fun flightFile(context: Context, flight: SavedFlight): FlightFile.Flight? {
        val log = flight.bin?.takeIf { flight.goesAsFlightFile } ?: return null
        // The ID the rocket listed the flight with; else the one its frames
        // carry, where they carry one and no other.
        val listed = flight.source?.flightId ?: 0
        val sent = flight.figures.radio?.flightIds.orEmpty()
        return FlightFile.Flight(
            log = log,
            summary = summaryFileFor(context, flight.name).takeIf { it.exists() },
            rocket = flight.source?.rocketProfile?.let(::trimmed)?.takeIf { it.isNotEmpty() },
            networkId = flight.figures.radio?.networkId ?: flight.source?.networkId,
            rocketId = flight.figures.radio?.rocketId ?: flight.source?.rocketId,
            flightId = if (listed != 0) listed else sent.singleOrNull(),
            // The log whole, once, and not this rocket's CSV of it. A log from
            // before #850 is its CSV.
            baseLogs = flight.baseLogs
                .mapNotNull { on -> (on.log.bin ?: on.log.csv)?.let { FlightFile.BaseLog(it, on.basis) } }
                .distinctBy { it.file.name },
        )
    }

    /** Who wrote a flight file, for its manifest: "TinkerRocket Android 1.0.3 (d7017c0)". */
    val flightFileMadeBy: String get() = "TinkerRocket Android $APP_BUILD"

    /**
     * Where the flight files written for shares are, a folder for each share
     * ([ShareFolders]). The cache folder: each is made again from the saved
     * logs when it is shared again, so Android may clear it.
     * `file_paths.xml` hands it to the FileProvider.
     */
    fun sharesDir(context: Context): File = File(context.cacheDir, "Shares")

    /**
     * Removes the folders of earlier shares that are more than a day old
     * ([ShareFolders.isLeftOver]). Android never says when a share is over,
     * and a mail app may read the file long after the chooser closed, so a
     * share's folder is not removed when the chooser has started: it goes when
     * the next share starts, and at the app's start.
     */
    fun removeOldShares(context: Context, nowMs: Long = System.currentTimeMillis()) {
        sharesDir(context).listFiles()
            ?.filter { it.isDirectory && ShareFolders.isLeftOver(it.name, nowMs) }
            ?.forEach { runCatching { it.deleteRecursively() } }
    }

    /**
     * #2210: what a share of saved flights hands out. A rocket's flight goes
     * as one flight file (.trflight), written for this share, with its log,
     * its summary and its base station logs in it. A base station's log, a
     * flight saved without its log, and a flight whose file could not be
     * written go as the files they are, each once. Writes the flight files,
     * so it takes as long as copying the logs does. iOS
     * `ShareHelper.sheet(forFlights:)`.
     */
    fun shared(context: Context, flights: List<SavedFlight>, nowMs: Long = System.currentTimeMillis()): List<File> {
        removeOldShares(context, nowMs)
        val folder = File(sharesDir(context), ShareFolders.name(nowMs))
        val asFiles = mutableListOf<SavedFlight>()
        val flightFiles = flights.mapNotNull { flight ->
            writeFlightFile(context, flight, folder) ?: run { asFiles += flight; null }
        }
        return flightFiles + files(context, asFiles)
    }

    /**
     * The flight's file, written in [folder]; null where the flight does not
     * go as one ([flightFile]) or the file could not be written.
     */
    private fun writeFlightFile(context: Context, flight: SavedFlight, folder: File): File? {
        val parts = flightFile(context, flight) ?: return null
        return runCatching {
            folder.mkdirs()
            File(folder, FlightFile.nameFor(parts.log)).also { FlightFile.write(parts, flightFileMadeBy, it) }
        }.onFailure { Log.w("FlightCache", "no flight file for ${flight.name}", it) }.getOrNull()
    }

    /**
     * Share saved flights through the app's FileProvider ([shared]): a
     * rocket's flight as one flight file (#2210), anything else as every file
     * that exists for it (#1067: the raw `.bin`, the converted `.csv` and the
     * `.json` summary). The post-flight tools take the flight file or the
     * `.bin`; sharing the CSV alone stranded every Android log on the phone,
     * and once the board copy was deleted that was the only copy. No-op if
     * there is nothing to send.
     */
    fun share(context: Context, flights: List<SavedFlight>) {
        val present = shared(context, flights)
        if (present.isEmpty()) return
        val label = present.firstOrNull { it.extension == FlightFile.FILE_EXTENSION || it.extension == "bin" }
            ?.nameWithoutExtension ?: present.first().name
        send(context, present, "Share ${if (flights.size > 1) "${flights.size} flights" else label}")
    }

    /** #2210: share the flight's tables ([SavedFlight.tables]), which its flight file leaves out. */
    fun shareTables(context: Context, flight: SavedFlight) {
        send(context, flight.tables.filter { it.exists() }, "Share ${flight.name.removeSuffix(".bin")} CSV")
    }

    /**
     * Hands [files] to the chooser. One file is sent as one, which more apps
     * take than a list of one. Any type, as before: the chooser then offers
     * every app that takes a file, and Android has no type of its own for a
     * `.trflight`.
     */
    private fun send(context: Context, files: List<File>, title: String) {
        if (files.isEmpty()) return
        val uris = ArrayList(files.map { FileProvider.getUriForFile(context, "${context.packageName}.files", it) })
        val send = if (uris.size == 1) {
            Intent(Intent.ACTION_SEND).putExtra(Intent.EXTRA_STREAM, uris.first())
        } else {
            Intent(Intent.ACTION_SEND_MULTIPLE).putParcelableArrayListExtra(Intent.EXTRA_STREAM, uris)
        }
        send.type = "*/*"
        send.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION)
        context.startActivity(Intent.createChooser(send, title))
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

/**
 * The folders of the flight files written for shares (#2210), one for each
 * share: "share-<when it was made, in ms>-<a random ID>". The time is in the
 * name so that how old a folder is does not depend on what the file system
 * says of it.
 */
internal object ShareFolders {

    private const val PREFIX = "share-"

    /** How long a share's folder stays: whoever was handed the file has read it by then. */
    const val KEEP_MS: Long = 24 * 60 * 60 * 1000L

    fun name(nowMs: Long, id: String = UUID.randomUUID().toString()): String = "$PREFIX$nowMs-$id"

    /** When the folder was made; null: it is no share's folder. */
    fun madeAt(name: String): Long? =
        name.takeIf { it.startsWith(PREFIX) }?.removePrefix(PREFIX)?.substringBefore('-')?.toLongOrNull()

    /**
     * Left by a share of more than a day ago, so it can go. One dated more
     * than a day ahead goes too: the phone's clock was set back, and it would
     * else stay until the clock has caught up. Anything that is not a share's
     * folder stays.
     */
    fun isLeftOver(name: String, nowMs: Long): Boolean {
        val made = madeAt(name) ?: return false
        return abs(nowMs - made) > KEEP_MS
    }
}

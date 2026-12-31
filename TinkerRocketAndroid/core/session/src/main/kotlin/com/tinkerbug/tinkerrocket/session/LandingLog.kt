package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import kotlinx.coroutines.withContext
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonNull
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.JsonPrimitive
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.intOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.longOrNull
import java.io.File
import java.util.UUID

/** One saved flight, as the map's Saved Landings list draws it. */
public data class SavedLanding(
    val id: String,
    val rocketName: String,
    val networkId: Int,
    val rocketId: Int,
    val launchedAtMs: Long,
    /** The last frame heard from this flight. */
    val lastHeardAtMs: Long,
    val lastPosition: Position?,
    val prediction: Prediction?,
    /** When the rocket first reported LANDED; null if it never did (the link dropped first). */
    val landedAtMs: Long?,
    /**
     * The highest altitude and speed the rocket reported during it, as heard
     * (T08-S11); null in an entry saved before the app kept them.
     */
    val maxAltitudeM: Double? = null,
    val maxSpeedMps: Double? = null,
    /**
     * #2210: the flight ID the rocket sent during it, which its own log and
     * the base station's log of this flight have too; null when none was
     * heard (a rocket that sends none, or one on a direct link).
     */
    val flightId: Int? = null,
) {
    /** The last usable fix heard ([LastValidRocketFix]'s rule). */
    public data class Position(
        val latitude: Double,
        val longitude: Double,
        /** Barometric altitude above the pad (m) in the same frame; null when it had none. */
        val altitudeM: Double?,
        val numSats: Int,
        val heardAtMs: Long,
    )

    /** The last landing prediction made for this flight. */
    public data class Prediction(
        val latitude: Double,
        val longitude: Double,
        /**
         * Uncertainty radius (m), fixed when it was made (#191). 0: a rough one,
         * which claims none ([LandingPrediction.isRough]).
         */
        val radiusM: Double,
        /** How high the rocket was when it was made (m above the pad). */
        val fromAltitudeM: Double,
        val madeAtMs: Long,
    ) {
        val isRough: Boolean get() = radiusM == 0.0
    }

    val key: RocketKey get() = RocketKey(networkId, rocketId)
    val landed: Boolean get() = landedAtMs != null

    /**
     * Where to walk: the last position heard once the rocket reported LANDED,
     * else the prediction (the link dropped in the air), else whatever there is.
     * (latitude, longitude).
     */
    public fun walkTarget(): Pair<Double, Double>? {
        val heard = lastPosition?.let { it.latitude to it.longitude }
        val predicted = prediction?.let { it.latitude to it.longitude }
        return if (landed) heard ?: predicted else predicted ?: heard
    }
}

/**
 * Saved landings — port of iOS `LandingLog.swift`: the last three flights'
 * landing information, on disk, so a flyer whose app was closed or killed
 * before they reached the rocket can still walk to it.  The rocket's marker
 * ([FleetManager]'s fix cache) and the live prediction ([LandingPredictor])
 * are in memory only, so an app that died on the walk out lost both.
 *
 * What counts as a landing: nothing waits for one event.  A record opens on
 * the first frame that says the rocket has launched (launch flag, INFLIGHT or
 * LANDED) and every later frame of that flight updates it: the last position
 * heard, with its altitude and when, the last landing prediction, and whether
 * the rocket reported LANDED.  It goes to disk at most once a second, and at
 * once when it opens or lands, so the file always holds what the app last
 * heard, whichever way the flight ends:
 *  - LANDED reported: the position keeps updating for [LANDED_SETTLE_MS],
 *    then freezes, so carrying the rocket back does not move it.
 *  - The link dropped first (usual at touchdown): the last position and
 *    prediction heard stay saved.
 *  - The app was killed: the file has everything up to the second before.
 * A pad frame ends the rocket's flight, so the next launch opens a new record;
 * so does a launched frame for a rocket whose flight already landed.  After a
 * restart, frames from a rocket whose newest record was heard less than
 * [REJOIN_WINDOW_MS] ago continue that record.  Simulated flights are never
 * saved, and the demo fleet is never wired to it.
 *
 * Single-writer: every `note*` / [flush] call runs on [scope]'s thread (the
 * fleet scope); the file is written on [ioDispatcher].
 */
public class LandingLog(
    private val file: File?,
    private val scope: CoroutineScope,
    private val clock: () -> Long = System::currentTimeMillis,
    private val ioDispatcher: CoroutineDispatcher = Dispatchers.IO,
) {
    public companion object {
        public const val KEEP: Int = 3
        public const val LANDED_SETTLE_MS: Long = 60_000
        public const val REJOIN_WINDOW_MS: Long = 30 * 60_000L
        public const val WRITE_EVERY_MS: Long = 1_000

        /**
         * Two keys name one rocket when the ids match and the networks match or
         * one is not known yet: frames heard before the identity readback are
         * keyed under network 0 (the fix cache has the same window).
         */
        public fun sameRocket(a: RocketKey, b: RocketKey): Boolean =
            a.rocketId == b.rocketId &&
                (a.networkId == b.networkId || a.networkId == 0 || b.networkId == 0)

        /**
         * The rocket a session's frame belongs to: a relayed frame names it
         * (`rid`), a direct link's is its own.  Null before the link knows.
         */
        public fun keyFor(session: DeviceSession, frame: TelemetryData): RocketKey? {
            val id = session.identity.value
            val rid = frame.sourceRocketId?.takeIf { it > 0 } ?: id.rocketId?.takeIf { it > 0 } ?: return null
            return RocketKey(id.networkId ?: 0, rid)
        }
    }

    private val _landings = MutableStateFlow<List<SavedLanding>>(emptyList())

    /** Newest first, at most [KEEP]; updated when the file is written. */
    public val landings: StateFlow<List<SavedLanding>> = _landings.asStateFlow()

    /**
     * The name a link gives the rocket ([RocketSubject.givenName]), asked when
     * a record opens and again at each write (an identity readback can name it
     * after the first frame).  Without one the record is "Rocket <n>": it
     * outlives what My Devices has on that Board ID.
     */
    public var nameFor: (RocketKey) -> String? = { null }

    private var records: List<SavedLanding> = emptyList()
    private val openFlight = mutableMapOf<RocketKey, String>()
    private val padSeen = mutableSetOf<RocketKey>()
    private var dirty = false
    private var lastWriteAtMs: Long? = null
    private var writeTimer: Job? = null
    /** The newest snapshot waiting for the writer, and the writer itself. */
    private var pendingWrite: List<SavedLanding>? = null
    private var writer: Job? = null

    init {
        load()
    }

    // ── Feeding it ──────────────────────────────────────────────────────

    /** Every rocket frame, each rocket under its own key (relayed and direct). */
    public fun noteFrame(t: TelemetryData, key: RocketKey) {
        if (key.rocketId <= 0 || t.dataStatus != TelemetryData.DataStatus.LIVE || t.simActive) return
        val now = clock()
        val launched = t.launchFlag || t.state == "INFLIGHT" || t.state == "LANDED"
        val landedNow = t.landedFlag || t.state == "LANDED"

        if (!launched) {
            // On the pad, or powered up again after the recovery: its flight
            // is over, and the next launch is a new one.
            openKey(key)?.let { openFlight.remove(it) }
            if (padSeen.none { sameRocket(it, key) }) padSeen += key
            return
        }

        var urgent = false
        var index = openIndex(key, now)
        if (index != null && records[index].landedAtMs != null && !landedNow) {
            // Flying again after a landing the app never saw end: a new flight.
            openKey(key)?.let { openFlight.remove(it) }
            index = null
        }
        val i = index ?: open(key, now).also { urgent = true }

        val before = records[i]
        var r = before.copy(
            lastHeardAtMs = now,
            maxAltitudeM = highest(before.maxAltitudeM, t.maxAltM),
            maxSpeedMps = highest(before.maxSpeedMps, t.maxSpeedMps),
            // #2210: the rocket takes a new ID only when it gets ready for its
            // next flight, and by then this record is closed.
            flightId = t.flightId ?: before.flightId,
        )
        if (r.networkId == 0 && key.networkId != 0) r = r.copy(networkId = key.networkId)
        if (landedNow && r.landedAtMs == null) {
            r = r.copy(landedAtMs = now)
            urgent = true
        }
        val frozen = r.landedAtMs?.let { now - it > LANDED_SETTLE_MS } ?: false
        val fix = LastValidRocketFix.fromTelemetry(t, key.rocketId, now)
        if (!frozen && fix != null) {
            r = r.copy(
                lastPosition = SavedLanding.Position(
                    latitude = fix.latitude, longitude = fix.longitude,
                    altitudeM = t.pressureAlt?.toDouble(),
                    numSats = fix.numSats, heardAtMs = now,
                ),
            )
        }
        if (r != before) {
            records = records.toMutableList().also { it[i] = r }
            markDirty(urgent)
        }
    }

    /**
     * The rocket sends its own maxima, and nothing or zero once it is off or
     * armed again: only a higher one counts.
     */
    private fun highest(kept: Double?, heard: Float?): Double? =
        if (heard == null || !heard.isFinite() || heard <= 0) kept else maxOf(kept ?: 0.0, heard.toDouble())

    /**
     * The landing predictor's latest, with the frame it was made from.  Kept
     * only for a flight in progress, and only from a frame past burnout (or
     * apogee, or landed): before that the predictor's output is the pad pin.
     */
    public fun notePrediction(p: LandingPrediction, frame: TelemetryData, key: RocketKey) {
        if (!(frame.burnoutFlag || frame.pastApogee || frame.landedFlag)) return
        val id = openKey(key)?.let { openFlight[it] } ?: return
        val i = records.indexOfFirst { it.id == id }.takeIf { it >= 0 } ?: return
        val saved = SavedLanding.Prediction(
            latitude = p.landingLat, longitude = p.landingLon,
            radiusM = p.uncertaintyMeters,
            fromAltitudeM = p.snapshotAltAglFt * 0.3048,
            madeAtMs = p.sampleAtMs,
        )
        if (records[i].prediction == saved) return
        val first = records[i].prediction == null
        records = records.toMutableList().also { it[i] = it[i].copy(prediction = saved) }
        markDirty(urgent = first)
    }

    // ── Disk ────────────────────────────────────────────────────────────

    /** Publish and write now if anything changed. */
    public fun flush() {
        if (!dirty) return
        dirty = false
        lastWriteAtMs = clock()
        // Names can arrive after the first frame (identity readback); only a
        // flight in progress takes the rocket's current name.
        val open = openFlight.values.toSet()
        records = records.map { r ->
            val name = if (r.id in open) nameFor(r.key)?.takeIf { it.isNotEmpty() } else null
            if (name != null && name != r.rocketName) r.copy(rocketName = name) else r
        }
        _landings.value = records
        if (file == null) return
        pendingWrite = records
        if (writer?.isActive != true) {
            writer = scope.launch {
                while (true) {
                    val snapshot = pendingWrite ?: break
                    pendingWrite = null
                    val text = encode(snapshot)
                    withContext(ioDispatcher) {
                        runCatching {
                            file.parentFile?.mkdirs()
                            val tmp = File(file.parentFile, file.name + ".tmp")
                            tmp.writeText(text)
                            if (!tmp.renameTo(file)) {
                                file.writeText(text)
                                tmp.delete()
                            }
                        }
                    }
                }
            }
        }
    }

    private fun markDirty(urgent: Boolean) {
        dirty = true
        val now = clock()
        val last = lastWriteAtMs
        if (urgent || last == null || now - last >= WRITE_EVERY_MS) {
            flush()
            return
        }
        // Write the rest a second later even if no frame follows: the last
        // frame before the link drops is the one that matters most.
        if (writeTimer?.isActive == true) return
        writeTimer = scope.launch {
            delay(WRITE_EVERY_MS)
            flush()
        }
    }

    private fun load() {
        val f = file ?: return
        val text = runCatching { if (f.exists()) f.readText() else null }.getOrNull() ?: return
        records = decode(text).sortedByDescending { it.launchedAtMs }.take(KEEP)
        _landings.value = records
    }

    // ── Flights ─────────────────────────────────────────────────────────

    private fun openKey(key: RocketKey): RocketKey? = openFlight.keys.firstOrNull { sameRocket(it, key) }

    /**
     * The record this rocket's frames update: its open flight, else (after a
     * restart) its newest record if heard recently and not ended on the pad.
     */
    private fun openIndex(key: RocketKey, now: Long): Int? {
        openKey(key)?.let { k ->
            val i = records.indexOfFirst { it.id == openFlight[k] }
            if (i >= 0) return i
            openFlight.remove(k) // dropped off the end of the list
        }
        if (padSeen.any { sameRocket(it, key) }) return null
        val i = records.indexOfFirst {
            sameRocket(it.key, key) && now - it.lastHeardAtMs < REJOIN_WINDOW_MS
        }
        if (i < 0) return null
        openFlight[key] = records[i].id
        return i
    }

    /** Open a record for a new flight, newest first; drop the oldest past [KEEP]. */
    private fun open(key: RocketKey, now: Long): Int {
        padSeen.removeAll { sameRocket(it, key) }
        val name = nameFor(key)?.takeIf { it.isNotEmpty() } ?: "Rocket ${key.rocketId}"
        val r = SavedLanding(
            id = UUID.randomUUID().toString(), rocketName = name,
            networkId = key.networkId, rocketId = key.rocketId,
            launchedAtMs = now, lastHeardAtMs = now,
            lastPosition = null, prediction = null, landedAtMs = null,
        )
        records = (listOf(r) + records).take(KEEP)
        openKey(key)?.let { openFlight.remove(it) }
        openFlight[key] = r.id
        return 0
    }

    // ── JSON (the JsonElement API; this module has no serialization plugin) ──

    private fun encode(list: List<SavedLanding>): String {
        fun num(v: Number?): JsonElement = if (v == null) JsonNull else JsonPrimitive(v)
        val arr = JsonArray(
            list.map { r ->
                JsonObject(
                    mapOf(
                        "id" to JsonPrimitive(r.id),
                        "rocketName" to JsonPrimitive(r.rocketName),
                        "networkId" to JsonPrimitive(r.networkId),
                        "rocketId" to JsonPrimitive(r.rocketId),
                        "launchedAtMs" to JsonPrimitive(r.launchedAtMs),
                        "lastHeardAtMs" to JsonPrimitive(r.lastHeardAtMs),
                        "landedAtMs" to num(r.landedAtMs),
                        "maxAltitudeM" to num(r.maxAltitudeM),
                        "maxSpeedMps" to num(r.maxSpeedMps),
                        "flightId" to num(r.flightId),
                        "lastPosition" to (
                            r.lastPosition?.let { p ->
                                JsonObject(
                                    mapOf(
                                        "latitude" to JsonPrimitive(p.latitude),
                                        "longitude" to JsonPrimitive(p.longitude),
                                        "altitudeM" to num(p.altitudeM),
                                        "numSats" to JsonPrimitive(p.numSats),
                                        "heardAtMs" to JsonPrimitive(p.heardAtMs),
                                    ),
                                )
                            } ?: JsonNull
                            ),
                        "prediction" to (
                            r.prediction?.let { p ->
                                JsonObject(
                                    mapOf(
                                        "latitude" to JsonPrimitive(p.latitude),
                                        "longitude" to JsonPrimitive(p.longitude),
                                        "radiusM" to JsonPrimitive(p.radiusM),
                                        "fromAltitudeM" to JsonPrimitive(p.fromAltitudeM),
                                        "madeAtMs" to JsonPrimitive(p.madeAtMs),
                                    ),
                                )
                            } ?: JsonNull
                            ),
                    ),
                )
            },
        )
        return JsonObject(mapOf("version" to JsonPrimitive(1), "landings" to arr)).toString()
    }

    private fun decode(text: String): List<SavedLanding> = runCatching {
        val root = Json.parseToJsonElement(text).jsonObject
        root["landings"]!!.jsonArray.mapNotNull { e ->
            runCatching {
                val o = e.jsonObject
                fun JsonObject.d(k: String) = this[k]?.jsonPrimitive?.doubleOrNull
                fun JsonObject.l(k: String) = this[k]?.jsonPrimitive?.longOrNull
                fun JsonObject.i(k: String) = this[k]?.jsonPrimitive?.intOrNull
                fun JsonObject.obj(k: String) = (this[k] as? JsonObject)
                SavedLanding(
                    id = o["id"]!!.jsonPrimitive.content,
                    rocketName = o["rocketName"]!!.jsonPrimitive.content,
                    networkId = o.i("networkId")!!,
                    rocketId = o.i("rocketId")!!,
                    launchedAtMs = o.l("launchedAtMs")!!,
                    lastHeardAtMs = o.l("lastHeardAtMs")!!,
                    landedAtMs = o.l("landedAtMs"),
                    maxAltitudeM = o.d("maxAltitudeM"),
                    maxSpeedMps = o.d("maxSpeedMps"),
                    // Not in an entry an older app saved.
                    flightId = o.i("flightId")?.takeIf { it in 1..65535 },
                    lastPosition = o.obj("lastPosition")?.let { p ->
                        SavedLanding.Position(
                            latitude = p.d("latitude")!!, longitude = p.d("longitude")!!,
                            altitudeM = p.d("altitudeM"), numSats = p.i("numSats")!!,
                            heardAtMs = p.l("heardAtMs")!!,
                        )
                    },
                    prediction = o.obj("prediction")?.let { p ->
                        SavedLanding.Prediction(
                            latitude = p.d("latitude")!!, longitude = p.d("longitude")!!,
                            radiusM = p.d("radiusM")!!, fromAltitudeM = p.d("fromAltitudeM")!!,
                            madeAtMs = p.l("madeAtMs")!!,
                        )
                    },
                )
            }.getOrNull()
        }
    }.getOrDefault(emptyList())
}

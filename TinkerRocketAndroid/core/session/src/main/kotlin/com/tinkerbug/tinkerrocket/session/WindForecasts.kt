package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.buildJsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import kotlinx.serialization.json.put
import java.io.File
import java.time.Instant
import java.time.LocalDate
import java.time.ZoneId
import java.time.ZoneOffset
import java.time.temporal.ChronoUnit

/** The forecast winds at one place for a launch day, as Open-Meteo answered. */
public data class WindDays(
    val lat: Double,
    val lon: Double,
    /** The UTC days in the answer. */
    val first: LocalDate,
    val last: LocalDate,
    val fetchedAtMs: Long,
    /** Open-Meteo's own JSON, read again for each hour. */
    val answer: String,
) {
    /** The winds of the hour of [timeMs]; null where the answer does not hold. */
    public fun profile(timeMs: Long): WindProfile? {
        val hour = Instant.ofEpochMilli(timeMs).truncatedTo(ChronoUnit.HOURS)
        val index = ChronoUnit.HOURS.between(first.atStartOfDay(ZoneOffset.UTC).toInstant(), hour).toInt()
        return parseOpenMeteoWinds(answer, hourUtc = index, lat = lat, lon = lon)
            ?.copy(hourMs = hour.toEpochMilli(), fetchedAtMs = fetchedAtMs)
    }

    /** Holds for a launch at [timeMs] at this place, or near enough for a forecast. */
    public fun covers(lat: Double, lon: Double, timeMs: Long): Boolean =
        utcDay(timeMs) in first..last && DriftCast.haversineM(this.lat, this.lon, lat, lon) <= NEAR_M

    public companion object {
        /** The forecast's own grid is about this coarse. */
        public const val NEAR_M: Double = 25_000.0

        internal fun utcDay(timeMs: Long): LocalDate =
            Instant.ofEpochMilli(timeMs).atZone(ZoneOffset.UTC).toLocalDate()

        /** The UTC days that the launch day at the field touches. */
        public fun of(timeMs: Long, zone: ZoneId): ClosedRange<LocalDate> {
            val day = Instant.ofEpochMilli(timeMs).atZone(zone).toLocalDate()
            val end = day.plusDays(1).atStartOfDay(zone).toInstant().toEpochMilli() - 1
            return utcDay(day.atStartOfDay(zone).toInstant().toEpochMilli())..utcDay(end)
        }
    }
}

/**
 * The winds of every landing prediction, the planned one and the live one
 * (#2157 `GAP-U9`, C6).  Each fetch brings the whole launch day, which stays
 * on the phone: at a field with no signal a prediction made at home can be
 * made again, for another hour or another apogee.
 *
 * One small JSON file, written as [IonosphereCache] writes.
 * iOS: WindForecasts.swift.
 */
public class WindForecasts(
    private val file: File?,
    private val clock: () -> Long = System::currentTimeMillis,
    private val zone: () -> ZoneId = ZoneId::systemDefault,
    private val fetch: (lat: Double, lon: Double, first: LocalDate, last: LocalDate) -> WindAnswer = ::fetchOpenMeteo,
) {
    /** Newest first. */
    private var days: List<WindDays> = load()

    /**
     * The winds at the pad for the hour of [timeMs]: a new forecast, else the
     * saved one that holds there, else why there is none.  Blocking: call off
     * the main thread.
     */
    public fun winds(lat: Double, lon: Double, timeMs: Long): WindFetchResult {
        val want = WindDays.of(timeMs, zone())
        var first = want.start
        var last = want.endInclusive
        var answer = fetch(lat, lon, first, last)
        // The last day of the forecast has no day after it.
        if (answer is WindAnswer.Refused && first != last) {
            first = WindDays.utcDay(timeMs)
            last = first
            answer = fetch(lat, lon, first, last)
        }
        val failure = when (answer) {
            is WindAnswer.Body -> {
                val new = WindDays(lat, lon, first, last, clock(), answer.json)
                val profile = new.profile(timeMs)
                if (profile != null) {
                    if (profile.layers.isNotEmpty()) keep(new)
                    return WindFetchResult.Fetched(profile)
                }
                WindFetchResult.INVALID_RESPONSE
            }
            is WindAnswer.Refused -> WindFetchResult.api(answer.reason)
            is WindAnswer.Failed -> answer.message
        }
        return saved(lat, lon, timeMs)?.let(WindFetchResult::Fetched) ?: WindFetchResult.Failed(failure)
    }

    /** The newest saved forecast for the hour of [timeMs], without asking for a new one. */
    @Synchronized
    public fun saved(lat: Double, lon: Double, timeMs: Long): WindProfile? =
        days.firstNotNullOfOrNull { d ->
            if (d.covers(lat, lon, timeMs)) d.profile(timeMs)?.takeIf { it.layers.isNotEmpty() } else null
        }

    @Synchronized
    private fun keep(new: WindDays) {
        val today = WindDays.utcDay(clock())
        days = (
            listOf(new) + days.filter {
                val same = it.first == new.first && it.last == new.last &&
                    DriftCast.haversineM(it.lat, it.lon, new.lat, new.lon) < SAME_PLACE_M
                !same && it.last >= today.minusDays(1)
            }
            ).take(MOST)
        store()
    }

    private fun load(): List<WindDays> = try {
        Json.parseToJsonElement(file!!.readText()).jsonArray.map { it.jsonObject }.map { o ->
            fun day(key: String) = LocalDate.parse(o[key]!!.jsonPrimitive.content)
            WindDays(
                lat = o["lat"]!!.jsonPrimitive.double, lon = o["lon"]!!.jsonPrimitive.double,
                first = day("first"), last = day("last"),
                fetchedAtMs = o["fetched_at_ms"]!!.jsonPrimitive.long,
                answer = o["answer"]!!.jsonPrimitive.content,
            )
        }
    } catch (_: Exception) {
        emptyList()
    }

    private fun store() {
        val to = file ?: return
        val json = JsonArray(
            days.map { d ->
                buildJsonObject {
                    put("lat", d.lat); put("lon", d.lon)
                    put("first", d.first.toString()); put("last", d.last.toString())
                    put("fetched_at_ms", d.fetchedAtMs)
                    put("answer", d.answer)
                }
            },
        )
        // A killed app must not leave half a file under the real name.
        runCatching {
            to.parentFile?.mkdirs()
            val tmp = File(to.path + ".part")
            tmp.writeText(json.toString())
            tmp.renameTo(to)
        }
    }

    private companion object {
        /** Days and fields kept: about 15 kB each. */
        const val MOST = 12
        const val SAME_PLACE_M = 1_000.0
    }
}

/** What the forecast server said. */
public sealed interface WindAnswer {
    public data class Body(val json: String) : WindAnswer

    /** It answered with an error of its own: a day past the forecast, for one. */
    public data class Refused(val reason: String) : WindAnswer
    public data class Failed(val message: String) : WindAnswer
}

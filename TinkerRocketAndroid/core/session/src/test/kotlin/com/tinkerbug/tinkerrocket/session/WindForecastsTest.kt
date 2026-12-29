package com.tinkerbug.tinkerrocket.session

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.contentOrNull
import kotlinx.serialization.json.double
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import kotlinx.serialization.json.long
import org.junit.jupiter.api.io.TempDir
import java.io.File
import java.time.LocalDate
import java.time.OffsetDateTime
import java.time.ZoneId
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull

/**
 * The winds kept on the phone, and the words of a prediction
 * (tests_cpp/fixtures/app_behavior/drift_prediction.json).
 * iOS twin: WindForecastsTests.swift.
 */
class WindForecastsTest {

    @TempDir lateinit var dir: File

    private val shared: JsonObject = Json.parseToJsonElement(
        File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("drift_prediction.json").readText(),
    ).jsonObject

    private fun cases(block: String, count: Int) =
        shared[block]!!.jsonArray.map { it.jsonObject }.also { assertEquals(count, it.size, "the fixture lost its cases") }

    private fun JsonObject.str(k: String) = this[k]!!.jsonPrimitive.contentOrNull
    private fun JsonObject.num(k: String) = this[k]!!.jsonPrimitive.double
    private fun JsonObject.yes(k: String) = this[k]!!.jsonPrimitive.boolean
    private fun ms(text: String) = OffsetDateTime.parse(text).toInstant().toEpochMilli()

    /** Hourly winds at one level whose speed is the hour's number in the answer. */
    private fun body(first: LocalDate, last: LocalDate): WindAnswer {
        val hours = generateSequence(first) { it.plusDays(1) }.takeWhile { it <= last }.count() * 24
        return WindAnswer.Body(
            """{"elevation":0.0,"hourly":{"time":[${(0 until hours).joinToString { "\"t$it\"" }}],
            "wind_speed_1000hPa":[${(0 until hours).joinToString()}],
            "wind_direction_1000hPa":[${(0 until hours).joinToString { "270" }}]}}""",
        )
    }

    private val file get() = File(dir, "winds/forecasts.json")
    private val asked = mutableListOf<ClosedRange<LocalDate>>()
    private var now = ms("2026-12-28T04:12Z")
    private var online = true

    private fun forecasts(zone: String = "America/Denver") = WindForecasts(file, { now }, { ZoneId.of(zone) }) { _, _, a, b ->
        asked += a..b
        if (online) body(a, b) else WindAnswer.Failed(WindFetchResult.NO_CONNECTION)
    }

    @Test
    fun theWholeDayAtTheField_isAskedFor() {
        for (one in cases("days", 3)) {
            asked.clear()
            forecasts(one.str("zone")!!).winds(40.0, -105.0, ms(one.str("launch")!!))
            assertEquals(
                listOf(LocalDate.parse(one.str("first"))..LocalDate.parse(one.str("last"))), asked.toList(), one.str("name"),
            )
        }
    }

    /** `GAP-U9`: made at home the evening before, and there at the field with no signal. */
    @Test
    fun aSavedForecast_isUsedWithNoConnection() {
        val at = ms("2026-12-29T20:00Z")
        val home = assertIs<WindFetchResult.Fetched>(forecasts().winds(40.0, -105.0, at)).profile
        assertEquals(20.0, home.layers.last().speedKts, "the 20th hour")
        assertEquals(at, home.hourMs)
        assertEquals(now, home.fetchedAtMs)

        online = false
        val fetchedAt = now
        now += 30 * 3_600_000L
        for (one in cases("kept", 6)) {
            val lon = -105.0 + one.num("km") / 111.195 / Math.cos(Math.toRadians(40.0))
            val launch = ms(one.str("launch")!!)
            // A new one each time: from the file, as after a restart.
            val w = forecasts().winds(40.0, lon, launch)
            if (one.yes("uses")) {
                val p = assertIs<WindFetchResult.Fetched>(w, one.str("name")).profile
                assertEquals(fetchedAt, p.fetchedAtMs, one.str("name"))
                assertEquals(((launch - ms("2026-12-29T00:00Z")) / 3_600_000).toDouble(), p.layers.last().speedKts, one.str("name"))
            } else {
                assertEquals(WindFetchResult.Failed(WindFetchResult.NO_CONNECTION), w, one.str("name"))
            }
        }
    }

    @Test
    fun aNewForecast_takesThePlaceOfTheOldOne() {
        val at = ms("2026-12-29T20:00Z")
        forecasts().winds(40.0, -105.0, at)
        now += 3_600_000
        forecasts().winds(40.0001, -105.0, at)
        assertEquals(now, forecasts().saved(40.0, -105.0, at)?.fetchedAtMs)
        assertEquals(1, Json.parseToJsonElement(file.readText()).jsonArray.size)
        // Old days go.
        now = ms("2027-02-01T00:00Z")
        forecasts().winds(40.0, -105.0, now)
        assertEquals(1, Json.parseToJsonElement(file.readText()).jsonArray.size)
        assertNull(forecasts().saved(40.0, -105.0, at))
    }

    /** The last day of the forecast has no day after it. */
    @Test
    fun aRefusal_isAskedAgainForTheOneDay_andIsSaidInItsOwnWords() {
        val refused = WindAnswer.Refused("end_date is out of allowed range")
        val one = WindForecasts(null, { now }, { ZoneId.of("America/Denver") }) { _, _, a, b ->
            if (a == b) body(a, b) else refused
        }
        val at = ms("2026-12-30T03:00Z")
        assertEquals(3.0, assertIs<WindFetchResult.Fetched>(one.winds(40.0, -105.0, at)).profile.layers.last().speedKts)
        val none = WindForecasts(null, { now }, { ZoneId.of("UTC") }) { _, _, _, _ -> refused }
        assertEquals(
            WindFetchResult.Failed("Wind forecast: end_date is out of allowed range"), none.winds(40.0, -105.0, at),
        )
    }

    @Test
    fun aFileThatIsNotOurs_isNoForecast() {
        file.parentFile.mkdirs()
        file.writeText("[{\"lat\":1}]")
        assertNull(forecasts().saved(40.0, -105.0, now))
        assertIs<WindFetchResult.Fetched>(forecasts().winds(40.0, -105.0, now))
        assertNotNull(forecasts().saved(40.0, -105.0, now))
    }

    // ── The words ────────────────────────────────────────────────────────

    @Test
    fun theWordsOnTheMap() {
        for (one in cases("live", 6)) {
            val system = UnitSystem.valueOf(one.str("system")!!.uppercase())
            assertEquals(one.str("title"), DriftPredictionText.title(one.num("radiusM"), system), one.str("name"))
            assertEquals(
                one["lines"]!!.jsonArray.map { it.jsonPrimitive.content },
                DriftPredictionText.lines(
                    one["ageS"]!!.jsonPrimitive.long, one.yes("landed"), one.yes("rough"), one.yes("winds"),
                ),
                one.str("name"),
            )
        }
    }

    @Test
    fun theWordsOfThePlan() {
        for (system in UnitSystem.entries) {
            val key = system.name.lowercase()
            for (one in cases("wind", 2)) assertEquals(one.str(key), DriftPredictionText.wind(one.num("kt"), system))
            for (one in cases("padFar", 2)) assertEquals(one.str(key), DriftPredictionText.padFar(one.num("m"), system))
            val s = shared["share"]!!.jsonObject
            fun at(k: String, i: Int) = s[k]!!.jsonArray[i].jsonPrimitive.double
            val p = DriftPrediction(
                launchLat = at("pad", 0), launchLon = at("pad", 1), landingLat = at("landing", 0), landingLon = at("landing", 1),
                track = emptyList(), windProfile = WindProfile(emptyList(), 0.0, 0.0, 0.0),
                apogeeFt = s.num("apogeeFt"), distanceM = s.num("distanceM"), bearingDeg = s.num("bearingDeg"),
                descentTimeS = s.num("descentS"),
            )
            assertEquals(s.str(key), DriftPredictionText.share(p, s.str("rocket")!!, s.str("launch")!!, s.str("forecast"), system))
        }
    }
}

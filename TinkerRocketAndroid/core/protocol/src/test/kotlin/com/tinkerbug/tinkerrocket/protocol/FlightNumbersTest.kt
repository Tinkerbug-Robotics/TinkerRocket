package com.tinkerbug.tinkerrocket.protocol

import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.ByteArrayOutputStream
import java.io.File
import kotlin.math.max
import kotlin.math.pow
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull

/**
 * The numbers a flight's summary holds (#2157, T08-S8), against the web flight
 * report's for the flights in this repository
 * (tests_cpp/fixtures/app_behavior/flight_numbers.json). iOS twin:
 * FlightNumbersTests.swift.
 */
class FlightNumbersTest {

    @Test
    fun theNumbersAreTheFlightReports() {
        val fixtures = File(System.getProperty("tr.appBehaviorFixtures")!!)
        val root = fixtures.parentFile.parentFile.parentFile
        val file = Json.parseToJsonElement(fixtures.resolve("flight_numbers.json").readText()).jsonObject
        val within = file.getValue("within").jsonPrimitive.double
        val altitudeWithin = file.getValue("altitude_within_m").jsonPrimitive.double
        fun JsonObject.number(k: String) = getValue(k).jsonPrimitive.doubleOrNull
        for (f in file.getValue("logs").jsonArray.map { it.jsonObject }) {
            val log = f.getValue("log").jsonPrimitive.content
            val s = CsvGenerator().summary(root.resolve(log).readBytes())
            fun check(value: Double?, key: String) {
                val report = f.number(key)
                if (report == null) assertNull(value, "$log: $key")
                else assertEquals(report, assertNotNull(value, "$log: $key"), report * within, "$log: $key")
            }
            assertEquals(f.number("max_altitude_m")!!, s.maxAltitudeM!!, altitudeWithin, log)
            check(s.descentRateDrogueMps, "descent_drogue_mps")
            check(s.descentRateMainMps, "descent_main_mps")
            assertEquals(f.number("max_accel_g")!!, s.maxThrustAccelMps2!! / 9.80665, 0.002, log)
            assertEquals(f.number("flight_time_s")!!, s.flightTimeS!!, 0.002, log)
            val (lat, lon) = f.getValue("landing").jsonArray.map { it.jsonPrimitive.double }
            assertEquals(lat, s.landing!!.lat, 1e-5, log)
            assertEquals(lon, s.landing!!.lon, 1e-5, log)
            assertEquals(true, s.landing!!.landed, log)
            assertEquals(emptyList(), s.pyroEvents, "$log: none fired, which is not the same as not known")
            assertEquals(3, s.summaryVersion)
        }
    }

    // ── What those flights don't show ───────────────────────────────────

    private val pad = 101_325.0
    private val launchUs = 3_000_000L

    /** Up to 1,000 m at 12 s, then down at 20 m/s, and at 5 m/s under 200 m. */
    private fun height(tUs: Long): Double {
        val t = tUs * 1e-6
        return when {
            t < 3 -> 0.0
            t <= 12 -> 1000 - (1000.0 / 81.0) * (t - 12) * (t - 12)
            t <= 52 -> 1000 - 20 * (t - 12)
            else -> max(0.0, 200 - 5 * (t - 52))
        }
    }

    /** Charges whose pressure reads as 200 m of height for a second. */
    private fun baro(vararg charges: Long): List<Pair<Long, Double>> =
        (0L..95_000_000L step 10_000).map { t ->
            val pulse = charges.any { t >= it && t <= it + 1_000_000 }
            t to pad * (1 - (height(t) + (if (pulse) 200 else 0)) / 44_330).pow(5.255)
        }

    @Test
    fun aMainAfterADrogue_hasItsOwnRate() {
        // Landed at 92 s: the halves are 12 to 52 s and 52 to 92 s.
        val r = FlightNumbers.descentRates(baro(12_100_000), pad, launchUs, 92_000_000, listOf(12_100_000))
        assertEquals(20.0, r.drogue!!, 0.5)   // the pulse outlasts the first second
        assertEquals(5.0, r.main!!, 0.1)
    }

    /** The barometer's highest point can be the edge of a charge's cut. */
    @Test
    fun theGnss_timesTheApogee_ifItAgreesWithTheBarometer() {
        // 10 Hz, over the top `topAt` seconds in; a glitch before the climb.
        fun gnss(topAt: Double) = (0 until 300).map { i ->
            val t = i * 0.1
            GnssDataSi(
                timeUs = i * 100_000L, year = 2026, month = 1, day = 1, hour = 0, minute = 0, second = 0,
                milliSecond = 0, fixMode = 3, numSats = 12, pdop = 1.0, lat = 40.0, lon = -74.0, alt = 0.0,
                velE = 0.0, velN = 0.0, velU = if (i < 30) (if (i == 10) -5.0 else 0.0) else 10 * (topAt - t) + 0.5,
                hAcc = 1.0, vAcc = 1.0,
            )
        }
        // The barometer's top is at 12 s.
        fun rate(gnss: List<GnssDataSi>) =
            FlightNumbers.descentRates(baro(), pad, launchUs, 92_000_000, emptyList(), gnss).drogue!!
        val alone = rate(emptyList())
        assertNotEquals(alone, rate(gnss(topAt = 13.0)), "1 s off: the GNSS's")
        assertEquals(alone, rate(gnss(topAt = 14.0)), "2 s off: the barometer's")
        assertEquals(alone, rate(gnss(topAt = 13.0).take(5)), "too few to tell")
    }

    @Test
    fun tooShortOrTooLowAFlight_hasNoRate() {
        val none = FlightNumbers.Descent(null, null)
        assertEquals(none, FlightNumbers.descentRates(baro().map { it.first to pad }, pad, launchUs, 92_000_000, emptyList()))
        assertEquals(none, FlightNumbers.descentRates(baro(), pad, launchUs, 15_000_000, emptyList()))
    }

    private fun nonSensor(tUs: Long, fired: Int = 0): Pair<Long, NonSensorDataSi> {
        val out = ByteArrayOutputStream()
        repeat(4) { out.write(((tUs shr (8 * it)) and 0xFF).toInt()) }
        out.write(ByteArray(10 + 24 + 2 + 2))   // attitude, positions, flags, rate
        out.write(fired)
        out.write(0)
        return tUs to SensorConverter().convertNonSensor(NonSensorData.decode(out.toByteArray())!!)
    }

    /**
     * The bit comes up when the 0.2 s pulse ends; the charge's own pressure and
     * an earlier one's stay out of the height.
     */
    @Test
    fun aFire_hasItsTimeAndTheHeightJustBeforeIt() {
        // Channel 1 at 12.1 s; channel 2 at 12.6 s, inside the first one's
        // pulse; channel 4 at 50 s.
        val log = listOf(
            nonSensor(2_000_000), nonSensor(12_300_000, 0x02), nonSensor(12_800_000, 0x0A), nonSensor(50_200_000, 0x8A),
        )
        val events = FlightNumbers.pyroEvents(
            log, baro(12_100_000, 50_000_000), pad, launchUs, listOf(12_100_000, 12_600_000, 50_000_000),
        )
        assertEquals(listOf(1, 2, 4), events.map { it.ch })
        assertEquals(listOf<Double?>(9.1, 9.6, 47.0), events.map { it.firedTimeS })
        assertEquals(999.0, events[0].firedAltAglM!!, 2.0)
        assertEquals(1000.0, events[1].firedAltAglM!!, 2.0)   // the last reading before the first charge
        assertEquals(240.0, events[2].firedAltAglM!!, 2.0)
    }

    /** A bit left up from a ground test, or a log without a barometer. */
    @Test
    fun aFireBeforeLaunch_isNotOfThisFlight() {
        val events = FlightNumbers.pyroEvents(
            listOf(nonSensor(1_000_000, 0x02), nonSensor(9_000_000, 0x0A)), emptyList(), null, launchUs, emptyList(),
        )
        assertEquals(listOf(FlightPyroEvent(2, 5.8, null)), events)
    }

    @Test
    fun theThrust_isWhatTheRocketHeld_notAShock() {
        // 60 m/s² for a second at 1 kHz, with a 3 ms knock of 400.
        val along = (2_900_000L until 6_000_000L step 1_000).map { t ->
            t to when {
                t < 3_000_000 || t > 4_000_000 -> 9.8
                t in 3_500_000..3_502_000 -> 400.0
                else -> 60.0
            }
        }
        assertEquals(60.0, FlightNumbers.maxThrustAccel(along, launchUs, 4_100_000, null, emptyList()))
        assertNull(
            FlightNumbers.maxThrustAccel(along, launchUs, null, null, emptyList()),
            "nothing says where the thrust ended",
        )
    }
}

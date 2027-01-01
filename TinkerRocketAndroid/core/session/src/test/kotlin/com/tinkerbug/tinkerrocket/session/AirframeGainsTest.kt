package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import com.tinkerbug.tinkerrocket.session.AirframeGains.Complex
import com.tinkerbug.tinkerrocket.session.AirframeGains.Flight
import com.tinkerbug.tinkerrocket.session.AirframeGains.Gains
import com.tinkerbug.tinkerrocket.session.AirframeGains.NotYet
import com.tinkerbug.tinkerrocket.session.AirframeGains.Problem
import com.tinkerbug.tinkerrocket.session.AirframeGains.WorkedOut
import kotlinx.serialization.json.Json
import kotlinx.serialization.json.JsonObject
import kotlinx.serialization.json.boolean
import kotlinx.serialization.json.double
import kotlinx.serialization.json.doubleOrNull
import kotlinx.serialization.json.jsonArray
import kotlinx.serialization.json.jsonObject
import kotlinx.serialization.json.jsonPrimitive
import java.io.File
import java.util.UUID
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue
import kotlin.test.fail

/**
 * An airframe's numbers and the steering gains worked out from them, against
 * the cases that the simulator's calculation writes
 * (tests_cpp/fixtures/app_behavior/airframe_gains.json); and what becomes of
 * both in the rocket's files.  iOS twin: AirframeGainsTests.swift.
 */
class AirframeGainsTest {

    private val shared: JsonObject by lazy {
        val f = File(System.getProperty("tr.appBehaviorFixtures") ?: "").resolve("airframe_gains.json")
        if (!f.isFile) fail("missing shared fixture at ${f.absolutePath}")
        Json.parseToJsonElement(f.readText()).jsonObject
    }
    private val cases by lazy { shared["cases"]!!.jsonArray.map { it.jsonObject } }

    private fun JsonObject.text(k: String) = this[k]!!.jsonPrimitive.content
    private fun JsonObject.number(k: String) = this[k]!!.jsonPrimitive.double
    private fun JsonObject.child(k: String) = this[k]!!.jsonObject

    /** The airframe of the case [name]. */
    private fun airframe(name: String): Airframe = airframeOf(cases.single { it.text("name") == name }.child("airframe"))

    private fun workedOut(a: Airframe, settings: RocketProfile = RocketProfile.makeDefault("", 0L)): WorkedOut =
        assertIs<WorkedOut>(AirframeGains.workOut(a, Flight.of(settings)))

    // ── The calculation ──────────────────────────────────────────────────

    @Test
    fun everyCaseOfTheSharedTable() {
        assertTrue(cases.size >= 19, "the table lost its cases")
        for (c in cases) {
            val name = c.text("name")
            val expect = c.child("expect")
            val f = c.child("flight")
            val flight = Flight(
                posGain = f.number("posGain"), velGain = f.number("velGain"), startDelay = f.number("startDelay"),
                startSpeed = f.number("startSpeed"), minSpeed = f.number("minSpeed"),
            )
            val out = AirframeGains.workOut(airframe(name), flight)
            expect["problem"]?.jsonPrimitive?.content?.let { problem ->
                assertEquals(problem, assertIs<NotYet>(out, name).problem.name.lowercase(), name)
            }
            if ("problem" in expect) continue

            assertIs<WorkedOut>(out, name)
            val gains = expect.child("gains")
            assertEquals(
                Gains(gains.number("accelToFin"), gains.number("gainFallSpeed"), gains.number("rateDamp"), gains.number("boostTilt")),
                out.gains, name,
            )
            assertEquals(expect.number("factor"), out.factor, name)
            assertEquals(expect["maxFin"]!!.jsonPrimitive.doubleOrNull, out.maxFin, name)
            assertEquals(expect["ok"]!!.jsonPrimitive.boolean, out.ok, name)
            assertEquals(expect["motorLines"]!!.jsonArray.map { it.jsonPrimitive.content }, out.motorLines, name)
            assertEquals(expect.number("calibers"), out.calibers, 2e-3, name)
            val motors = expect["motors"]!!.jsonArray.map { it.jsonObject }
            assertEquals(motors.map { it.text("name") to it["ok"]!!.jsonPrimitive.boolean }, out.motors.map { it.name to it.ok }, name)
            for ((m, got) in motors zip out.motors) {
                assertEquals(m.number("damping"), got.damping, 2e-3, name)
                assertEquals(m.number("damping_speed"), got.dampingSpeed, 2e-3, name)
                assertEquals(m.number("reserve"), got.reserve, 2e-3, name)
                assertEquals(m.number("reserve_speed"), got.reserveSpeed, 2e-3, name)
            }
        }
    }

    @Test
    fun theTexts_areTheSharedOnes() {
        assertEquals(
            shared.child("texts").mapValues { it.value.jsonPrimitive.content },
            Problem.entries.associate { it.name.lowercase() to it.text } +
                mapOf("none_pass" to AirframeGains.NONE_PASS, "reduced" to AirframeGains.REDUCED),
        )
    }

    /** (s + 1)(s + 30)(s² + 4)(s² + 2s + 101), and a root at 0. */
    @Test
    fun theRoots_ofAPolynomial() {
        val c = doubleArrayOf(1.0, 33.0, 197.0, 3_323.0, 3_802.0, 12_764.0, 12_120.0, 0.0)
        for (unit in listOf(1.0, 5.0, 20.0)) {
            val roots = AirframeGains.roots(c, unit).sortedWith(compareBy({ Math.round(it.re) }, { Math.round(it.im) }))
            val expected = listOf(
                Complex(-30.0, 0.0), Complex(-1.0, -10.0), Complex(-1.0, 0.0), Complex(-1.0, 10.0),
                Complex(0.0, -2.0), Complex(0.0, 0.0), Complex(0.0, 2.0),
            )
            for ((e, got) in expected zip roots) {
                assertEquals(e.re, got.re, 1e-9, "in units of $unit")
                assertEquals(e.im, got.im, 1e-9, "in units of $unit")
            }
            assertEquals(expected.size, roots.size)
        }
    }

    @Test
    fun aNumberThatIsNotFinite_isAMissingOne() {
        val a = airframe("3 in testbed, both motors")
        val flight = Flight.of(RocketProfile.makeDefault("", 0L))
        for (bad in listOf(Double.NaN, Double.POSITIVE_INFINITY, -1.0, 0.0)) {
            assertEquals(NotYet(Problem.MISSING), AirframeGains.workOut(a.copy(tabForceN = bad), flight))
            val motor = a.withMotor(1) { it.copy(topSpeed = bad) }
            assertEquals(NotYet(Problem.MOTOR_MISSING), AirframeGains.workOut(motor, flight))
        }
    }

    @Test
    fun whatTheCheckTakesFromTheSettings() {
        val settings = RocketProfile.makeDefault("", 0L).copy(
            pnKpPos = 0.5f, pnKdVel = 1.25f, rollDelayMs = 750, rollMinSpeedMps = 20f, pnMinSpeed = 12.5f,
        )
        assertEquals(Flight(posGain = 0.5, velGain = 1.25, startDelay = 0.75, startSpeed = 20.0, minSpeed = 12.5), Flight.of(settings))
    }

    // ── The rocket's file ────────────────────────────────────────────────

    private val atlas = """{"id":"AAAAAAAA-BBBB-CCCC-DDDD-EEEEEEEEEEEE","name":"Atlas","mainRateFps":14"""

    @Test
    fun theAirframe_roundTrips_underTheSharedKeys() {
        val a = airframe("3 in testbed, both motors")
        val r = Rocket(name = "Atlas", createdAtMs = 1_700_000_000_000, updatedAtMs = 1_700_000_000_000, airframe = a)
        assertEquals(2, a.motors.size)
        assertEquals(r, RocketCodec.decode(RocketCodec.encode(r), 0))
        val stored = Json.parseToJsonElement(RocketCodec.encode(r)).jsonObject.child("airframe")
        assertEquals(cases.first().child("airframe"), stored)
    }

    @Test
    fun aRocketWithoutAnAirframe_hasNoKeyForIt_andAnOldFileReads() {
        val old = assertNotNull(RocketCodec.decode("$atlas}", 0))
        assertNull(old.airframe)
        assertEquals(14.0, old.mainRateFps)
        assertTrue("airframe" !in RocketCodec.encode(old))
    }

    @Test
    fun aMalformedAirframe_isNone_andTheRocketStays() {
        for (bad in listOf("null", "5", "\"none\"", "[1]", "true")) {
            val r = assertNotNull(RocketCodec.decode("""$atlas,"airframe":$bad}""", 0), bad)
            assertEquals(listOf("Atlas", 14.0, null), listOf(r.name, r.mainRateFps, r.airframe), bad)
        }
    }

    @Test
    fun aNumberThatIsMissing_isNotEnteredYet() {
        fun read(json: String) = RocketCodec.decode("""$atlas,"airframe":$json}""", 0)?.airframe
        assertEquals(Airframe(), read("{}"))
        assertEquals(
            Airframe(cfdSpeed = 80.0, motors = listOf(AirframeMotor("H242", thrustN = 153.0), AirframeMotor(topSpeed = 208.0))),
            read("""{"cfdSpeed":80,"tabForceN":"much","motors":[{"name":"H242","thrustN":153},{"topSpeed":208,"name":3},7]}"""),
        )
        assertEquals(Airframe(servoLagMs = 75.0), read("""{"servoLagMs":75,"motors":"two"}"""))
    }

    // ── The store ────────────────────────────────────────────────────────

    private fun withStore(test: (store: RocketProfileStore, reloaded: () -> RocketProfileStore) -> Unit) {
        val dir = File(System.getProperty("java.io.tmpdir"), "airframe-${UUID.randomUUID()}")
        val storage = MemProfileStorage()
        try {
            test(RocketProfileStore(dir, storage) { 1_000 }) { RocketProfileStore(dir, storage) { 1_000 } }
        } finally {
            dir.deleteRecursively()
        }
    }

    /** It is no setting: no board is owed anything, and the rocket owns nothing by it. */
    @Test
    fun editingTheAirframe_owesNothing_andACopyOfTheRocketHasIt() = withStore { store, reloaded ->
        val a = airframe("3 in testbed, both motors")
        val id = store.addRocket("Atlas").id
        store.moveBoard("b1", id)
        val before = store.settingsOf(id)
        store.updateRocket(id) { it.copy(airframe = a) }
        val copy = assertNotNull(store.duplicateRocket(id)).id
        store.updateRocket(id) { it.copy(airframe = a.withoutMotor(0)) }
        for (s in listOf(store, reloaded())) {
            assertEquals(a.copy(motors = a.motors.drop(1)), s.rocket(id)?.airframe)
            assertEquals(a, s.rocket(copy)?.airframe)
            assertEquals(before, s.settingsOf(id))
            for (rocket in listOf(id, copy)) assertEquals(emptySet(), s.ownedBy(rocket))
            assertEquals(emptySet(), s.owedTo("b1"))
        }
    }

    /** As the same numbers typed on the settings screen would be: owned, and owed to the rocket's boards. */
    @Test
    fun theGains_goInTheSettings_likeATypedEdit() = withStore { store, _ ->
        val id = store.addRocket("Atlas").id
        store.moveBoard("b1", id)
        val before = assertNotNull(store.settingsOf(id))
        val out = workedOut(airframe("3 in testbed, both motors"), before)
        store.edit(id, mutate = out::putIn)
        val group = setOf(ConfigGroup.FLIGHT_STABILIZATION)
        val after = assertNotNull(store.settingsOf(id))
        assertEquals(
            before.copy(
                pnAccelToFin = 2.5f, pnGainFallSpeed = 79f, pnRateDamp = 34f, pnBoostTilt = 34f, pnMaxFinDeg = 15f,
                ownedGroups = group,
            ),
            after,
        )
        assertEquals(group, store.owedTo("b1"))
        assertEquals(after, out.putIn(after), "they are in the settings")
        assertNull(SettingsLimits.refusal(ConfigGroup.FLIGHT_STABILIZATION, after))
    }

    @Test
    fun withoutTheTorqueNumbers_maxFinStays() {
        val settings = RocketProfile.makeDefault("", 0L).copy(pnMaxFinDeg = 7f)
        val out = workedOut(airframe("67 mm rocket, no torque numbers"), settings)
        assertEquals(
            settings.copy(pnAccelToFin = 2.5f, pnGainFallSpeed = 49f, pnRateDamp = 11f, pnBoostTilt = 20f), out.putIn(settings),
        )
    }
}

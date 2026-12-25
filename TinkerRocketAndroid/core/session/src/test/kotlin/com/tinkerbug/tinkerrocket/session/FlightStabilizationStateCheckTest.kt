package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.RocketFlightStabilizationExtras
import com.tinkerbug.tinkerrocket.protocol.TelemetryCharMessage
import com.tinkerbug.tinkerrocket.protocol.TelemetryDispatch
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * GTV Blue, 2026-11-01: the app showed station-keeping ON and the flight
 * computer flew with it OFF.  The flight computer's own on/off now rides
 * config_guid ("gen"); the app compares against that alone (iOS
 * FlightStabilizationStateReadbackTests).
 */
class FlightStabilizationStateCheckTest {

    private fun guidFrame(law: Int = 0, genTail: String): String {
        val p = RocketProfile.makeDefault("x", 0)
        return """{"type":"config_guid","gng":${p.pnNavGain},"gma":${p.pnMaxAccel},""" +
            """"gaf":${p.pnAccelToFin},"gmf":${p.pnMaxFinDeg},"gms":${p.pnMinSpeed},""" +
            """"gcd":${p.pnCoastDelayMs},"gtm":${p.pnTargetMode},"gte":${p.pnTargetE},""" +
            """"gtn":${p.pnTargetN},"gta":${p.pnTargetAltM},"gkp":${p.pnKpPos},""" +
            """"gkd":${p.pnKdVel},"glw":$law$genTail}"""
    }

    private fun parsedExtras(frame: String): RocketFlightStabilizationExtras? {
        val msg = TelemetryDispatch.parse(frame)
        assertIs<TelemetryCharMessage.ConfigGuid>(msg)
        return msg.extras
    }

    private fun extras(enabled: Boolean?, law: Int = 0): RocketFlightStabilizationExtras {
        val p = RocketProfile.makeDefault("x", 0)
        return RocketFlightStabilizationExtras(
            navGain = p.pnNavGain, maxAccel = p.pnMaxAccel, accelToFin = p.pnAccelToFin,
            maxFinDeg = p.pnMaxFinDeg, minSpeed = p.pnMinSpeed, coastDelayMs = p.pnCoastDelayMs,
            targetMode = p.pnTargetMode, targetE = p.pnTargetE, targetN = p.pnTargetN,
            targetAltM = p.pnTargetAltM, kpPos = p.pnKpPos, kdVel = p.pnKdVel,
            flightStabilizationLaw = law, enabled = enabled,
        )
    }

    private fun profile(flightStabilization: Boolean, law: Int = 0): RocketProfile =
        RocketProfile.makeDefault("GTV", 0).copy(flightStabilizationEnabled = flightStabilization, pnFlightStabilizationLaw = law)

    private fun config(fc: Boolean?, law: Int = 0, ge: Boolean = true): RocketConfig =
        RocketConfig(flightStabilizationEnabled = ge, flightStabilizationExtras = extras(fc, law))

    private fun check(
        p: RocketProfile?,
        c: RocketConfig?,
        connected: Boolean = true,
        baseStation: Boolean = false,
    ) = FlightStabilizationStateCheck.evaluate(p, c, connected, baseStation)

    // ── Parsing ──

    @Test fun genIsTheFlightComputersOnOff() {
        assertEquals(false, parsedExtras(guidFrame(genTail = ""","gen":false"""))?.enabled)
        assertEquals(true, parsedExtras(guidFrame(genTail = ""","gen":true"""))?.enabled)
    }

    @Test fun withoutGenTheFrameStillParsesButIsUnvouched() {
        val e = parsedExtras(guidFrame(genTail = ""))
        assertEquals(0, e?.flightStabilizationLaw)
        assertNull(e?.enabled)
        assertNull(RocketConfig(flightStabilizationEnabled = true, flightStabilizationExtras = e).flightStabilizationEnabledOnFlightComputer)
    }

    // ── The check ──

    @Test fun gtvBlueProfileOnRocketOff() {
        val c = check(profile(true, law = 1), config(fc = false, law = 1))
        assertEquals(FlightStabilizationStateCheck.RocketOff, c)
        assertTrue(c.isMismatch)
        assertEquals("Flight stabilization is OFF on this board, ON in the rocket's settings", c.message)
    }

    @Test fun profileOffRocketOn() {
        val c = check(profile(false), config(fc = true))
        assertEquals(FlightStabilizationStateCheck.RocketOn, c)
        assertEquals("Flight stabilization is ON on this board, OFF in the rocket's settings", c.message)
    }

    @Test fun agreementSaysNothing() {
        assertEquals(FlightStabilizationStateCheck.Agrees, check(profile(true, 1), config(fc = true, law = 1)))
        assertEquals(FlightStabilizationStateCheck.Agrees, check(profile(false), config(fc = false)))
        assertNull(FlightStabilizationStateCheck.Agrees.message)
    }

    @Test fun bothOnDifferentLaws() {
        val c = check(profile(true, law = 1), config(fc = true, law = 0))
        assertEquals(FlightStabilizationStateCheck.LawDiffers(rocket = 0, profile = 1), c)
        assertEquals("Flight stabilization law is PN on this board, station-keep in the rocket's settings", c.message)
    }

    @Test fun aFlightStabilizationProfileWithoutTheFlightComputersWordIsUnverified() {
        val p = profile(true)
        listOf(
            check(p, config(fc = true), connected = false) to "not connected",
            check(p, config(fc = true), baseStation = true) to "connect to the board directly to check",
            check(p, null) to "the board's settings not read yet",
            check(p, RocketConfig()) to "flight computer not reporting (power it on)",
            check(p, config(fc = null)) to "this board's firmware doesn't report it",
        ).forEach { (c, why) ->
            assertEquals(FlightStabilizationStateCheck.Unverified(why), c)
            assertFalse(c.isMismatch)
        }
    }

    @Test fun aRollProfileWithNothingToCompareIsQuiet() {
        val p = profile(false)
        assertEquals(FlightStabilizationStateCheck.NotApplicable, check(p, null))
        assertEquals(FlightStabilizationStateCheck.NotApplicable, check(p, config(fc = null)))
        assertEquals(FlightStabilizationStateCheck.NotApplicable, check(null, config(fc = true)))
    }

    // ── Adoption ──

    @Test fun adoptionTakesOnlyTheFlightComputersOnOff() {
        fun link(c: RocketConfig) = SettingsLink(report = c, mainReported = true)
        val stale = link(config(fc = null, ge = true))
        val kept = stale.reported(ConfigGroup.FLIGHT_STABILIZATION, over = profile(false))
        assertEquals(false, kept?.flightStabilizationEnabled, "the out computer's copy is not adopted")
        assertFalse(stale.vouches(ConfigGroup.FLIGHT_STABILIZATION), "nor does it make the group the rocket's own")

        val fc = link(config(fc = true))
        val taken = fc.reported(ConfigGroup.FLIGHT_STABILIZATION, over = profile(false))
        assertEquals(true, taken?.flightStabilizationEnabled, "the flight computer's own word wins (#915)")
        assertTrue(fc.vouches(ConfigGroup.FLIGHT_STABILIZATION))
    }

    // ── Preflight ──

    @Test fun settingsStepBlocksOnAMismatch() {
        val base = PreflightAutoContext(
            isConnected = true, hasTelemetry = true,
            syncState = ActiveRocketSyncer.SyncState.Synced,
        )
        assertEquals(
            PreflightAutoStatus.Pending("Flight stabilization is OFF on this board, ON in the rocket's settings"),
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED, base.copy(flightStabilization = FlightStabilizationStateCheck.RocketOff),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED, base.copy(flightStabilization = FlightStabilizationStateCheck.Agrees),
            ),
        )
        assertEquals(
            PreflightAutoStatus.Satisfied,
            PreflightChecklist.autoStatus(
                PreflightItemKind.SETTINGS_SYNCED,
                base.copy(
                    flightStabilization =
                        FlightStabilizationStateCheck.Unverified("this board's firmware doesn't report it"),
                ),
            ),
            "older out computers never say; the dashboard carries that line",
        )
    }
}

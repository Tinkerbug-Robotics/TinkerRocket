package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.test.TestScope
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.currentTime
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * A relayed rocket on the ground in a region with an hourly airtime limit
 * spaces its frames out (one every ~32 s in India, ~41 s in China, ~81 s in
 * Israel at SF8). The app must show it as paced between those frames, not
 * stale, and not lost; and never loosen anything in flight. iOS twin:
 * LoraPadPacingTests.swift.
 */
class LoraPadPacingTest {

    private val israel = 12
    private val china = 15
    private val india = 14
    private val eu = 9
    private val us = 1

    private fun duty(code: Int) = LoraRegion.profile(code)!!.dutyPermille

    // ── The firmware's numbers ───────────────────────────────────────────

    /**
     * Printed from the firmware's own loraTimeOnAirMs / loraRegionPadGapMs
     * (RocketComputerTypes.h, LoraRegion.h) for the 55-byte FAST and 25-byte
     * SLOW frames, CR 4/5, 12-symbol preamble.
     */
    @Test
    fun timeOnAir_matchesFirmware() {
        assertEquals(102L, LoraPadPacing.timeOnAirMs(55, 8, 250.0, 5))
        assertEquals(61L, LoraPadPacing.timeOnAirMs(25, 8, 250.0, 5))
        assertEquals(112L, LoraPadPacing.timeOnAirMs(55, 7, 125.0, 5))
        assertEquals(66L, LoraPadPacing.timeOnAirMs(25, 7, 125.0, 5))
        assertEquals(203L, LoraPadPacing.timeOnAirMs(55, 8, 125.0, 5))
        assertEquals(386L, LoraPadPacing.timeOnAirMs(55, 10, 250.0, 5))
        assertEquals(243L, LoraPadPacing.timeOnAirMs(25, 10, 250.0, 5))
        assertEquals(304L, LoraPadPacing.timeOnAirMs(55, 11, 500.0, 5))
        assertEquals(366L, LoraPadPacing.timeOnAirMs(55, 9, 125.0, 5))
        assertEquals(690L, LoraPadPacing.timeOnAirMs(55, 10, 125.0, 5))
    }

    @Test
    fun padGap_matchesFirmware() {
        assertEquals(1211L, LoraPadPacing.padGapMs(duty(eu), 8, 250.0, 5))
        assertEquals(9731L, LoraPadPacing.padGapMs(duty(eu), 10, 250.0, 5))
        assertEquals(81200L, LoraPadPacing.padGapMs(duty(israel), 8, 125.0, 5))
        assertEquals(44800L, LoraPadPacing.padGapMs(duty(israel), 7, 125.0, 5))
        assertEquals(276000L, LoraPadPacing.padGapMs(duty(israel), 10, 125.0, 5))
        assertEquals(32480L, LoraPadPacing.padGapMs(duty(india), 8, 125.0, 5))
        assertEquals(40800L, LoraPadPacing.padGapMs(duty(china), 8, 250.0, 5))
        assertEquals(0L, LoraPadPacing.padGapMs(duty(us), 8, 250.0, 5))
    }

    /** In flight nothing is spaced; landed, at most 10 s; an unnamed state loosens nothing. */
    @Test
    fun expectedGap_byState() {
        fun gap(state: String) = LoraPadPacing.expectedGapMs(duty(israel), 8, 125.0, 5, state)
        assertEquals(81200L, gap("READY"))
        assertEquals(81200L, gap("PRELAUNCH"))
        assertEquals(81200L, gap("INIT"))
        assertEquals(0L, gap("INFLIGHT"))
        assertEquals(10_000L, gap("LANDED"))
        assertEquals(0L, gap("UNKNOWN"))
        assertEquals(0L, gap(""))
        assertEquals(
            1211L, LoraPadPacing.expectedGapMs(duty(eu), 8, 250.0, 5, "LANDED"),
            "landed keeps the pad's spacing when it is under the 10 s floor",
        )
    }

    // ── A relayed rocket ─────────────────────────────────────────────────

    private fun telemetry(region: Int?, state: String) = TelemetryData(loraRegion = region, state = state)

    @Test
    fun relayGap_usesTheRocketsRegionThenTheBaseStations() {
        // No base-station readback: the region's rendezvous preset (Israel 125 kHz) at SF8.
        assertEquals(81200L, LoraPadPacing.relayGapMs(telemetry(israel, "READY"), null, false))
        // The base station's own modulation wins over the preset.
        var cfg = RocketConfig(loraSF = 7, loraBwKHz = 125f, loraCR = 5)
        assertEquals(44800L, LoraPadPacing.relayGapMs(telemetry(israel, "READY"), cfg, false))
        // No report from the rocket yet: the region the base station heard ("lrr"), then its own.
        cfg = cfg.copy(loraRocketRegion = china, loraSF = 8, loraBwKHz = 250f)
        assertEquals(40800L, LoraPadPacing.relayGapMs(telemetry(null, "READY"), cfg, false))
        cfg = cfg.copy(loraRocketRegion = 0, loraRegion = india, loraBwKHz = 125f)
        assertEquals(32480L, LoraPadPacing.relayGapMs(telemetry(null, "READY"), cfg, false))
        // Nothing known: the usual rate.
        assertEquals(0L, LoraPadPacing.relayGapMs(telemetry(null, "READY"), null, false))
        // No limit, flight, and a rocket seen sending at the full rate: the usual rate.
        assertEquals(0L, LoraPadPacing.relayGapMs(telemetry(us, "READY"), null, false))
        assertEquals(0L, LoraPadPacing.relayGapMs(telemetry(israel, "INFLIGHT"), null, false))
        assertEquals(0L, LoraPadPacing.relayGapMs(telemetry(israel, "READY"), null, true))
    }

    // ── Full rate seen on the air ────────────────────────────────────────

    @Test
    fun recentFrames_fourFramesInOneStateWithin2_5s_isFullRate() {
        var f = LoraPadPacing.RecentFrames()
        for (i in 0 until 4) f = f.plus(i * 500L, "READY")
        assertTrue(f.sendingFast)
    }

    /**
     * One paced packet reaches the app up to three times inside 3 s (the
     * packet, then the base station's 2 s re-push while it is still live).
     */
    @Test
    fun recentFrames_pacedPacketAndRePushes_isNotFullRate() {
        var f = LoraPadPacing.RecentFrames()
        for (t in listOf(0L, 100L, 2100L)) f = f.plus(t, "READY")
        assertFalse(f.sendingFast, "three frames are one packet at most")
        f = f.plus(81_200, "READY")
        assertFalse(f.sendingFast)
        f = f.plus(81_300, "READY").plus(83_300, "READY")
        assertFalse(f.sendingFast)
    }

    @Test
    fun recentFrames_aStateChangeIsNotFullRate() {
        var f = LoraPadPacing.RecentFrames()
        for (i in 0 until 3) f = f.plus(i * 500L, "INFLIGHT")
        f = f.plus(1500, "LANDED")
        assertFalse(f.sendingFast, "the first landed frame starts the landed spacing")
    }

    // ── Thresholds ───────────────────────────────────────────────────────

    @Test
    fun thresholds() {
        assertEquals(3000L, LoraPadPacing.staleAfterMs(0))
        assertEquals(3000L, LoraPadPacing.staleAfterMs(1211), "10 % at SF8: the usual 3 s")
        assertEquals(43800L, LoraPadPacing.staleAfterMs(40800))
        assertEquals(60000L, LoraPadPacing.lostAfterMs(0))
        assertEquals(60000L, LoraPadPacing.lostAfterMs(10000))
        assertEquals(243600L, LoraPadPacing.lostAfterMs(81200))
    }

    @Test
    fun freshness_pacedBetweenFrames_thenStale_thenLost() {
        fun at(ageMs: Long) = RocketFreshness.from(1_000_000L - ageMs, 1_000_000L, 81200)
        assertEquals(RocketFreshness.Paced(1000, 81200), at(1000))
        assertEquals(RocketFreshness.Paced(60000, 81200), at(60000))
        assertEquals(RocketFreshness.Paced(84000, 81200), at(84000))
        assertEquals(RocketFreshness.Stale(85000), at(85000), "3 s past the due frame")
        assertEquals(RocketFreshness.Stale(243000), at(243000))
        assertIs<RocketFreshness.Lost>(at(244000), "three missed frames")
    }

    @Test
    fun freshness_usualRateIsUnchanged() {
        fun at(ageMs: Long, gap: Long) = RocketFreshness.from(1_000_000L - ageMs, 1_000_000L, gap)
        assertEquals(RocketFreshness.Live, at(2000, 0))
        assertEquals(RocketFreshness.Stale(4000), at(4000, 0))
        assertEquals(RocketFreshness.Stale(4000), at(4000, 1211), "10 % at SF8 keeps the usual 3 s")
        assertEquals(RocketFreshness.Stale(59000), at(59000, 0))
        assertIs<RocketFreshness.Lost>(at(61000, 0))
    }

    @Test
    fun paced_isNotDimmed() {
        assertEquals(1f, RocketFreshness.Paced(30_000, 41_000).cardOpacity)
    }

    // ── Words ────────────────────────────────────────────────────────────

    @Test
    fun words() {
        assertEquals("~41 s", LoraPadPacing.gapText(40800))
        assertEquals("~5 min", LoraPadPacing.gapText(276000))
        assertEquals("Packets every ~41 s", LoraPadPacing.bannerTitle(40800))
        assertEquals(
            "Last 12 s ago, next in about 29 s. " +
                "The China airtime limit spaces packets while the rocket is on the ground.",
            LoraPadPacing.bannerDetail(12000, 40800, "China"),
        )
        assertEquals(
            "Last 42 s ago, next one due now. " +
                "The region's airtime limit spaces packets while the rocket is on the ground.",
            LoraPadPacing.bannerDetail(42000, 40800, null),
        )
    }

    // ── Through a base station ───────────────────────────────────────────

    private fun TestScope.baseStation(): Pair<DeviceSession, FakeFirmware> {
        val fw = FakeFirmware(backgroundScope).apply {
            configJson = null
            configPyroJson = null
            configIdentityJson =
                """{"type":"config_identity","uid":"bs","un":"TR-B-Test","nid":5,"dt":"B"}"""
            pushEchoWithConfig = false
        }
        val session = DeviceSession(
            scope = backgroundScope,
            transport = fw,
            connectedDeviceName = "TR-B-Test",
            clock = { currentTime },
        )
        session.start()
        runCurrent()
        advanceTimeBy(1100)
        runCurrent()
        return session to fw
    }

    private fun FakeFirmware.relay(rid: Int, state: String = "READY", region: Int? = 12) {
        val lrg = region?.let { ",\"lrg\":$it" } ?: ""
        emitTelemetryJson("{\"rid\":$rid,\"run\":\"R$rid\",\"st\":\"$state\"$lrg}")
    }

    private fun FakeFirmware.device(session: DeviceSession) = FleetDevice(
        deviceId = "id:bs",
        advertisedName = "TR-B-Test",
        generation = 1,
        session = session,
        transport = this,
        deviceType = session.identity.value.deviceType,
    )

    @Test
    fun roster_relayedRocketOnAPacedPad_isPacedNotStale() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        val heardAt = currentTime
        advanceTimeBy(30_000)
        runCurrent()
        val subject = RocketRoster.build(listOf(fw.device(bs)), known = emptyList()).first { it.key?.rocketId == 1 }
        assertEquals(RocketFreshness.Paced(currentTime - heardAt, 81200), subject.freshness(currentTime))
    }

    @Test
    fun roster_sameRocketInFlight_keepsTheUsualRule() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1, state = "INFLIGHT")
        runCurrent()
        advanceTimeBy(5_000)
        runCurrent()
        val subject = RocketRoster.build(listOf(fw.device(bs)), known = emptyList()).first { it.key?.rocketId == 1 }
        assertIs<RocketFreshness.Stale>(subject.freshness(currentTime), "a flight dropout must show after 3 s")
    }

    /**
     * The dashboard's banner reads focusedPadPacing; the pyro gates read
     * effectiveDataStatus, which keeps the 3 s rule.
     */
    @Test
    fun focusedRocket_pacedForTheBanner_strictForPyro() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        runCurrent()
        advanceTimeBy(30_000)
        runCurrent()
        val pacing = assertNotNull(bs.focusedPadPacing.value)
        assertEquals(81200L, pacing.gapMs)
        assertEquals("Israel", pacing.regionName)
        assertEquals(TelemetryData.DataStatus.STALE, bs.effectiveDataStatus.value, "the pyro gates keep the 3 s rule")

        advanceTimeBy(60_000)
        runCurrent()
        assertNull(bs.focusedPadPacing.value, "the next frame is late: stale again")
        // The map's colors still know the spacing (#2157, T05-S1): aging, not
        // the red of a rocket nobody hears.
        assertEquals(81200L, bs.focusedPadGapMs)
        assertEquals(AgeGrade.AGING, AgeGrade.of(90_000, bs.focusedPadGapMs))
    }

    @Test
    fun focusedRocket_noLimit_noPacing() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1, region = us)
        runCurrent()
        advanceTimeBy(10_000)
        runCurrent()
        assertNull(bs.focusedPadPacing.value)
        assertEquals(0L, bs.focusedPadGapMs)
        assertEquals(TelemetryData.DataStatus.STALE, bs.effectiveDataStatus.value)
    }

    /** Two paced rockets: the pinned one keeps the focus between its frames. */
    @Test
    fun focusPin_holdsAcrossAPacedGap() = runTest {
        val (bs, fw) = baseStation()
        fw.relay(1)
        fw.relay(2)
        runCurrent()
        assertEquals(1, bs.focusRocketId.value)
        advanceTimeBy(40_000)   // past the usual 15 s and the 20 s grace, inside 81 s
        fw.relay(2)
        runCurrent()
        assertEquals(1, bs.focusRocketId.value, "a paced rocket between frames is not gone")

        advanceTimeBy(50_000)   // 90 s: its frame is late
        fw.relay(2)
        runCurrent()
        assertEquals(2, bs.focusRocketId.value)
    }
}

package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

private typealias SH = TelemetryData.SensorHealth

/**
 * Port of iOS TelemetryDataTests.swift — identical inputs and expected
 * values (never weaken an iOS pin), plus explicit pins on the ASYMMETRIC
 * decode leniency in both directions (#293/#571): tolerant integer keys must
 * degrade one field, strict float/string keys must fail the whole frame.
 *
 * No golden fixtures exist for telemetry (the corpus is binary wire frames;
 * telemetry is BLE JSON), so these are hand-written pins from the iOS suite.
 */
class TelemetryDataTest {

    private fun decodeOk(json: String): TelemetryData =
        assertNotNull(TelemetryData.decode(json), "frame must decode: $json")

    // ── JSON decoding ─────────────────────────────────────────────────────

    @Test
    fun `nominal payload decodes through the short keys`() {
        val t = decodeOk(
            """
            {
                "soc": 85.0,
                "vol": 3.85,
                "cur": 450.0,
                "lat": 33.7,
                "lon": -118.4,
                "st": "INFLIGHT",
                "nsat": 12,
                "gdop": 1.5,
                "q0": 0.707,
                "q1": 0.0,
                "q2": 0.0,
                "q3": 0.707
            }
            """.trimIndent()
        )
        assertEquals(85.0f, assertNotNull(t.soc), 0.1f)
        assertEquals(3.85f, assertNotNull(t.voltage), 0.01f)
        assertEquals(33.7, assertNotNull(t.latitude), 1e-6)
        assertEquals("INFLIGHT", t.state)
        assertEquals(12, t.numSats)
        // gdop is vestigial on iOS (absent from CodingKeys, never decoded) —
        // pin that the decoder leaves it null even when the key is present.
        assertNull(t.gdop)
    }

    @Test
    fun `integer fields tolerate float and string`() {
        // #571: completes the #293 hardening — EVERY integer key must survive
        // firmware-contract drift emitting it as a float or string; one
        // off-type field (e.g. "rid" on a relayed frame) must degrade a single
        // field, not make the rocket vanish from the BS dashboard.
        val t = decodeOk(
            """{"st":"INFLIGHT","nsat":7.0,"rid":"3","frx":"1000","fdr":2.0,
                "hch":"5","nidd":4.0,"h":"9","slrm":"120","ds":1.0}"""
        )
        assertEquals(7, t.numSats)
        assertEquals(3, t.sourceRocketId, "rid is the multi-rocket demux key")
        assertEquals(1000L, t.framesRx)
        assertEquals(2L, t.framesDrop)
        assertEquals(5, t.hopChannel)
        assertEquals(4, t.netidDrops)
        assertEquals(9, t.sensorHealth)
        assertEquals(120, t.bsLogSilenceRemainingS)
        assertEquals(TelemetryData.DataStatus.STALE, t.dataStatus)
        assertEquals("INFLIGHT", t.state, "frame must decode as a whole")
    }

    @Test
    fun `flexInt truncates floats toward zero like Swift Int(d)`() {
        assertEquals(-2, decodeOk("""{"nsat":-2.7}""").numSats)
        assertEquals(3, decodeOk("""{"nsat":"3.9"}""").numSats)
        assertEquals(0, decodeOk("""{"nsat":0.5}""").numSats)
    }

    @Test
    fun `garbage in a tolerant integer key degrades the field not the frame`() {
        // Swift flexInt: bool/array/non-numeric string all fail every branch →
        // nil → default, and the frame survives.
        val t = decodeOk("""{"st":"INFLIGHT","fs":true,"nsat":"twelve","hch":[1]}""")
        assertEquals("INFLIGHT", t.state)
        assertEquals(0, t.flightStatusBits)
        assertEquals(0, t.numSats)
        assertNull(t.hopChannel)
    }

    // ── Strictness (both directions — do NOT weaken either) ───────────────

    @Test
    fun `float key holding a string fails the whole frame`() {
        // iOS decodeIfPresent(Float) throws on a string and the caller's
        // catch discards the frame — the Kotlin port must be exactly as
        // strict, not more lenient (#293/#571 shipped bugs both directions).
        assertNull(TelemetryData.decode("""{"vol":"3.85"}"""))
        assertNull(TelemetryData.decode("""{"st":"INFLIGHT","q0":"1.0"}"""))
    }

    @Test
    fun `double key holding a string fails the whole frame`() {
        assertNull(TelemetryData.decode("""{"lat":"33.7","lon":-118.4}"""))
    }

    @Test
    fun `string key holding a number fails the whole frame`() {
        assertNull(TelemetryData.decode("""{"st":123}"""))
        assertNull(TelemetryData.decode("""{"run":42}"""))
    }

    @Test
    fun `int key holding a numeric string still decodes`() {
        val t = decodeOk("""{"nsat":"12","vol":3.85}""")
        assertEquals(12, t.numSats)
        assertEquals(3.85f, assertNotNull(t.voltage), 0.01f)
    }

    @Test
    fun `malformed json returns null`() {
        assertNull(TelemetryData.decode("{not json"))
        assertNull(TelemetryData.decode("[1,2,3]"))   // non-object top level
    }

    // ── Two rockets under one ID (#1650) ──────────────────────────────────

    @Test
    fun `dup decodes tolerantly and absent means clear`() {
        assertTrue(decodeOk("""{"rid":2,"dup":1}""").duplicateIdSuspected)
        assertFalse(decodeOk("""{"rid":2}""").duplicateIdSuspected)
        // Tolerant like every integer key (#571).
        assertEquals(1, decodeOk("""{"rid":2,"dup":"1"}""").duplicateId)
        // Any nonzero value counts: it gates pyro, so the unexpected blocks.
        assertTrue(decodeOk("""{"rid":2,"dup":3}""").duplicateIdSuspected)
    }

    // ── Which board is on a relayed board ID ("rui") ─────────────────────

    @Test
    fun `rui keeps an ID, an empty string and an absent key apart`() {
        assertEquals("a1b2c3d4", decodeOk("""{"rid":1,"rui":"a1b2c3d4","st":"READY"}""").sourceUnitId)
        // Empty is the base station taking its word back, not an absent key.
        assertEquals("", decodeOk("""{"rid":1,"rui":"","st":"READY"}""").sourceUnitId)
        // An older base station or rocket sends no key.
        assertNull(decodeOk("""{"rid":1,"run":"Atlas","st":"READY"}""").sourceUnitId)
        // An off-type rui reads as not sent, and must not fail the frame.
        val bogus = decodeOk("""{"rid":1,"rui":7,"st":"READY"}""")
        assertNull(bogus.sourceUnitId)
        assertEquals("READY", bogus.state)
        assertEquals(1, bogus.sourceRocketId)
        assertNull(decodeOk("""{"rid":1,"rui":null}""").sourceUnitId)
    }

    // ── Hop-state keys (#150) ─────────────────────────────────────────────

    @Test
    fun `hop state keys decode when present and stay null when absent`() {
        val t1 = decodeOk("""{"st":"PRELAUNCH","hch":42,"nidd":7}""")
        assertEquals(42, t1.hopChannel)
        assertEquals(7, t1.netidDrops)

        val t2 = decodeOk("""{"st":"PRELAUNCH"}""")
        assertNull(t2.hopChannel, "fixed-mode frames omit hch entirely")
        assertNull(t2.netidDrops, "healthy-nid frames omit nidd entirely")

        // "szd" — the sibling counter (#838 item 4).  The base station has
        // emitted it since #570 and this decoder ignored it, so a rocket and
        // base station flashed from different builds produced a silent
        // blackout: every frame dropped, nidd stays 0 because the netid never
        // gets read, and the only counter that HAD the answer was discarded.
        val t3 = decodeOk("""{"st":"PRELAUNCH","szd":12}""")
        assertEquals(12, t3.sizeDrops)
        assertNull(t3.netidDrops, "a protocol mismatch is not a netid mismatch")

        // Same lenient-optional contract as nidd: omitted when healthy, and an
        // off-type value must not fail the whole frame.
        assertNull(decodeOk("""{"st":"PRELAUNCH"}""").sizeDrops)
        assertEquals(7, decodeOk("""{"st":"PRELAUNCH","szd":"7"}""").sizeDrops)
        assertEquals(4, decodeOk("""{"st":"PRELAUNCH","szd":4.0}""").sizeDrops)
        assertNull(decodeOk("""{"st":"PRELAUNCH","szd":"bogus"}""").sizeDrops)

        // Both faults at once — a mixed-build pair at a site with another
        // pair nearby.  They are independent counters and must both survive.
        val t4 = decodeOk("""{"st":"PRELAUNCH","nidd":3,"szd":9}""")
        assertEquals(3, t4.netidDrops)
        assertEquals(9, t4.sizeDrops)
    }

    @Test
    fun `nidh names the network the base station drops, beside nidd`() {
        // 2026-12-11: a rocket on 153, the base station on 240. The base
        // station now sends the ID of the last frame it dropped with the count.
        val t = decodeOk("""{"st":"PRELAUNCH","nidd":37,"nidh":153}""")
        assertEquals(37, t.netidDrops)
        assertEquals(153, t.netidHeard)
        // 0 is a real ID (a device with no network set), not "absent".
        assertEquals(0, decodeOk("""{"st":"PRELAUNCH","nidd":2,"nidh":0}""").netidHeard)
        // Older firmware: the count alone.
        assertNull(decodeOk("""{"st":"PRELAUNCH","nidd":2}""").netidHeard)
        // Lenient like nidd: an off-type value must not fail the whole frame.
        assertEquals(153, decodeOk("""{"st":"PRELAUNCH","nidd":2,"nidh":"153"}""").netidHeard)
        assertNull(decodeOk("""{"st":"PRELAUNCH","nidd":2,"nidh":"bogus"}""").netidHeard)
    }

    @Test
    fun `bscn carries the seconds left in the base station's noise scan`() {
        // 2026-12-11: the boot scan (or a requested one) sends the seconds
        // left; absent when no scan runs. iOS: testJSONDecode_BaseScanSecondsLeft.
        assertEquals(8, decodeOk("""{"st":"READY","bscn":8}""").bsScanS)
        assertNull(decodeOk("""{"st":"READY"}""").bsScanS)
        assertEquals(3, decodeOk("""{"st":"READY","bscn":"3"}""").bsScanS)
        val bogus = decodeOk("""{"st":"READY","bscn":"bogus"}""")
        assertNull(bogus.bsScanS)
        assertEquals("READY", bogus.state)
    }

    // ── Missing keys → defaults ───────────────────────────────────────────

    @Test
    fun `empty object decodes with defaults`() {
        val t = decodeOk("{}")
        assertNull(t.soc)
        assertNull(t.latitude)
        assertEquals("UNKNOWN", t.state)
        assertEquals(0, t.numSats)
        assertEquals("", t.activeFile)
        assertEquals(0L, t.framesRx)
        assertEquals(TelemetryData.DataStatus.LIVE, t.dataStatus)
        assertEquals(0L, t.dataAgeMs)
        assertFalse(t.fieldsTrimmed)
    }

    @Test
    fun `unknown ds raw value reads as LIVE`() {
        // Swift DataStatus(rawValue: 9) is nil → .live
        assertEquals(TelemetryData.DataStatus.LIVE, decodeOk("""{"ds":9}""").dataStatus)
        assertEquals(TelemetryData.DataStatus.SYNCING, decodeOk("""{"ds":2}""").dataStatus)
    }

    /** #2210: what a base station relays of the rocket's flight ID; 0 is the rocket's word for none. */
    @Test
    fun `the flight ID is a number from 1 to 65535 and else none`() {
        assertEquals(529, decodeOk("""{"st":"INFLIGHT","fid":529}""").flightId)
        assertEquals(1, decodeOk("""{"fid":1}""").flightId)
        assertEquals(65535, decodeOk("""{"fid":65535}""").flightId)
        // As every whole number of a frame may come (#571).
        assertEquals(529, decodeOk("""{"fid":"529"}""").flightId)
        assertEquals(529, decodeOk("""{"fid":529.0}""").flightId)
        for (none in listOf("0", "-1", "65536", "70000", "5000000000", "null", "\"\"", "\"x\"", "true", "[529]")) {
            assertNull(decodeOk("""{"st":"INFLIGHT","fid":$none}""").flightId, none)
        }
        assertNull(decodeOk("""{"st":"INFLIGHT"}""").flightId, "most frames have none")
    }

    @Test
    fun `u32 and u16 conversions clamp like Swift clamping inits`() {
        // UInt32(clamping:) and UInt16(clamping:) — negative → 0, over → max.
        val t = decodeOk("""{"frx":-5,"fdr":5000000000,"age":-1,"slrm":70000}""")
        assertEquals(0L, t.framesRx)
        assertEquals(4294967295L, t.framesDrop)
        assertEquals(0L, t.dataAgeMs)
        assertEquals(65535, t.bsLogSilenceRemainingS)
    }

    // ── Flight status bitfield (#138 MTU pack) ────────────────────────────
    // b0=lnch b1=vapo b2=aapo b3=land b4=pwr b5=cam b6=log b7=bslog
    // b8=sim (#393) b9=burnout (#191)

    @Test
    fun `flight status bits all resolve`() {
        val allSet = decodeOk("""{"fs":255}""")
        assertTrue(allSet.launchFlag)
        assertTrue(allSet.velApo)
        assertTrue(allSet.altApo)
        assertTrue(allSet.landedFlag)
        assertTrue(allSet.pwrPinOn)
        assertTrue(allSet.cameraRecording)
        assertTrue(allSet.loggingActive)
        assertTrue(allSet.bsLoggingActive)

        // 0x55 = 0b0101_0101 — even bits: lnch, aapo, pwr, log.  Verifies each
        // property reads its assigned bit (not an off-by-one shift).
        val evenSet = decodeOk("""{"fs":85}""")
        assertTrue(evenSet.launchFlag)
        assertFalse(evenSet.velApo)
        assertTrue(evenSet.altApo)
        assertFalse(evenSet.landedFlag)
        assertTrue(evenSet.pwrPinOn)
        assertFalse(evenSet.cameraRecording)
        assertTrue(evenSet.loggingActive)
        assertFalse(evenSet.bsLoggingActive)
    }

    @Test
    fun `fs bits 8 and 9 are sim and burnout`() {
        val both = decodeOk("""{"fs":768}""")   // 0x300
        assertTrue(both.simActive)
        assertTrue(both.burnoutFlag)
        val simOnly = decodeOk("""{"fs":256}""")
        assertTrue(simOnly.simActive)
        assertFalse(simOnly.burnoutFlag)
        // 255 sets b0..b7 only — neither high bit.
        val low = decodeOk("""{"fs":255}""")
        assertFalse(low.simActive)
        assertFalse(low.burnoutFlag)
    }

    @Test
    fun `missing fs key means all flags false`() {
        val t = decodeOk("{}")
        assertEquals(0, t.flightStatusBits)
        assertFalse(t.launchFlag)
        assertFalse(t.altApo)
        assertFalse(t.landedFlag)
        assertFalse(t.bsLoggingActive)
    }

    // ── Pyro status bitfield ("ps") ───────────────────────────────────────
    // b0 = global armed, then (cont, fired) pairs for channels 1..4.

    @Test
    fun `pyro status bits resolve per channel`() {
        // armed + ch1 cont + ch3 fired: 0x001 | 0x002 | 0x040 = 0x043
        val t = decodeOk("""{"ps":67}""")
        assertTrue(t.pyroArmed)
        assertTrue(t.pyroCont(1))
        assertFalse(t.pyroFired(1))
        assertFalse(t.pyroCont(3))
        assertTrue(t.pyroFired(3))
        assertFalse(t.pyroCont(2))
        assertFalse(t.pyroFired(4))
        // Out-of-range channels read false, matching the Swift default case.
        assertFalse(t.pyroCont(0))
        assertFalse(t.pyroFired(5))

        val all = decodeOk("""{"ps":511}""")   // 9 bits set
        assertTrue(all.pyroArmed)
        for (ch in 1..4) {
            assertTrue(all.pyroCont(ch))
            assertTrue(all.pyroFired(ch))
        }
    }

    // ── Quaternion-derived attitude ───────────────────────────────────────

    @Test
    fun `identity quaternion yields zero euler angles`() {
        // The roll/pitch/yaw properties reject near-zero norms, so use a valid
        // unit quaternion, not defaults.
        val t = TelemetryData(q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f)
        assertEquals(1.0f, assertNotNull(t.q0), 1e-6f)
        assertEquals(0.0f, assertNotNull(t.roll), 1e-3f)
        assertEquals(0.0f, assertNotNull(t.pitch), 1e-3f)
        assertEquals(0.0f, assertNotNull(t.yaw), 1e-3f)
    }

    @Test
    fun `malformed quaternion yields null attitude`() {
        // All-zeros (uninitialized EKF) fails the norm window.
        val zeros = TelemetryData(q0 = 0.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f)
        assertNull(zeros.roll)
        assertNull(zeros.pitch)
        assertNull(zeros.yaw)
        // Missing components → null.
        assertNull(TelemetryData(q0 = 1.0f).roll)
    }

    // ── Sensor health scorecard (#303) ────────────────────────────────────

    /** Pack an "h" bitfield.  Shifts mirror RocketComputerTypes.h SH_*_SHIFT
     *  (baro 0, imu 2, ekf 4, mag 6, gnss 8, batt 10, pyro1..4 at 12/14/16/18,
     *  storage 20). */
    private fun pack(
        baro: SH = SH.NA, imu: SH = SH.NA, ekf: SH = SH.NA, mag: SH = SH.NA,
        gnss: SH = SH.NA, batt: SH = SH.NA, storage: SH = SH.NA,
        p1: SH = SH.NA, p2: SH = SH.NA, p3: SH = SH.NA, p4: SH = SH.NA,
    ): Int =
        baro.raw or (imu.raw shl 2) or (ekf.raw shl 4) or (mag.raw shl 6) or
            (gnss.raw shl 8) or (batt.raw shl 10) or (storage.raw shl 20) or
            (p1.raw shl 12) or (p2.raw shl 14) or (p3.raw shl 16) or (p4.raw shl 18)

    private fun decodeHealth(health: Int): TelemetryData = decodeOk("""{"h":$health}""")

    @Test
    fun `sensor health raw bit positions`() {
        // Pinned as raw ints, independent of pack(), so a systematic shift
        // error can't hide behind a matching bug in the test helper.
        assertEquals(SH.OK, decodeHealth(1 shl 0).baroHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 2).imuHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 4).ekfHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 6).magHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 8).gnssHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 10).battHealth)
        assertEquals(SH.OK, decodeHealth(1 shl 18).pyroHealth(4))
        assertEquals(SH.OK, decodeHealth(1 shl 20).storageHealth)   // #281/#278
        // A single field set leaves everything else N/A (no bleed).
        val onlyGnss = decodeHealth(1 shl 8)
        assertEquals(SH.NA, onlyGnss.baroHealth)
        assertEquals(SH.NA, onlyGnss.pyroHealth(1))
        // BAD encodes as 0b11 in-place (verifies the 2-bit mask).
        assertEquals(SH.BAD, decodeHealth(3 shl 4).ekfHealth)
        // #557: GNSS-absent degraded-flight flag at shift 22 (BAD = active),
        // distinct from the gnss fix-health item at shift 8.
        assertTrue(decodeHealth(3 shl 22).gnssAbsentMode)
        assertFalse(decodeHealth(1 shl 8).gnssAbsentMode)   // fix health ≠ absent mode
        assertFalse(decodeHealth(0).gnssAbsentMode)
    }

    // ── Why the navigation filter started without GNSS (fs bits 11-12) ────

    /** GNSS-absent mode as the firmware sends it: BAD at shift 22. */
    private val absentHealth = 3 shl 22

    private fun decodeWhy(fs: Int, health: Int): TelemetryData = decodeOk("""{"fs":$fs,"h":$health}""")

    /**
     * The raw "fs" numbers of TR_BLE_To_APP.cpp (code << 11), pinned here apart
     * from the shift in the code.  The same numbers are in the iOS test and in
     * tests/unit/test_no_gnss_why_wiring.py.
     */
    @Test
    fun `each no-GNSS reason code decodes`() {
        assertEquals(TelemetryData.NoGnssReason.NO_ANSWER, decodeWhy(2048, absentHealth).noGnssReason)
        assertEquals(TelemetryData.NoGnssReason.NO_FIX, decodeWhy(4096, absentHealth).noGnssReason)
        assertEquals(TelemetryData.NoGnssReason.LEFT_OUT, decodeWhy(6144, absentHealth).noGnssReason)
        // Beside every flag the firmware sends (bits 0-9), and the apps' own bit 10.
        assertEquals(TelemetryData.NoGnssReason.NO_FIX, decodeWhy(4096 or 0x3FF, absentHealth).noGnssReason)
        assertEquals(TelemetryData.NoGnssReason.NO_FIX, decodeWhy(4096 or 0x7FF, absentHealth).noGnssReason)
        assertNull(decodeWhy(0x7FF, absentHealth).noGnssReason)
    }

    /**
     * Older firmware sends the mode and no reason, and the mode itself reads the
     * same with every reason: an app that shows its banner on it goes on doing so.
     */
    @Test
    fun `the no-GNSS reason is null without a code and the mode stays`() {
        val older = decodeHealth(absentHealth)      // no "fs" at all
        assertTrue(older.gnssAbsentMode)
        assertNull(older.noGnssReason)
        for (fs in listOf(0, 16, 2048, 4096, 6144)) assertTrue(decodeWhy(fs, absentHealth).gnssAbsentMode, "fs $fs")
    }

    /** The code means nothing outside the mode (a filter that started on a fix). */
    @Test
    fun `the no-GNSS reason is null outside the mode`() {
        for (fs in listOf(2048, 4096, 6144)) {
            assertNull(decodeWhy(fs, 0).noGnssReason, "fs $fs")
            assertNull(decodeWhy(fs, 2 shl 22).noGnssReason, "fs $fs")
        }
    }

    /** Bit 10 is the app's own past-apogee latch, and the flags keep their meaning beside a code. */
    @Test
    fun `the no-GNSS reason touches no other flag`() {
        for (fs in listOf(2048, 4096, 6144)) {
            val t = decodeWhy(fs, absentHealth)
            assertFalse(t.pastApogee, "fs $fs")
            assertFalse(
                t.launchFlag || t.velApo || t.altApo || t.landedFlag || t.pwrPinOn || t.cameraRecording ||
                    t.loggingActive || t.bsLoggingActive || t.simActive || t.burnoutFlag,
                "fs $fs",
            )
        }
    }

    @Test
    fun `missing h key means no scorecard and unknown readiness`() {
        val t = decodeOk("{}")
        assertEquals(0, t.sensorHealth)
        assertFalse(t.hasSensorHealth)
        assertEquals(TelemetryData.FlightReadiness.UNKNOWN, t.flightReadiness)
    }

    /**
     * #1766: readiness is judged on the sensors only on the pad (READY,
     * PRELAUNCH, or no state received yet). LANDED says how to re-arm (a
     * sim's: its Stop; a real flight's: a restart), INFLIGHT is "In
     * flight", and anything else -- a state the firmware could not name
     * included -- is "Do not fly", whatever the sensors say.
     */
    @Test
    fun `readiness off the pad is do not fly`() {
        val allOk = pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK)
        fun at(st: String, h: Int = allOk, fs: Int = 0) = decodeOk("""{"h":$h,"st":"$st","fs":$fs}""")
        assertEquals(TelemetryData.FlightReadiness.READY, at("READY").flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.READY, at("PRELAUNCH").flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.READY, decodeHealth(allOk).flightReadiness)   // no state received
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, at("UNKNOWN").flightReadiness)     // received: not named
        val landed = at("LANDED").flightReadiness
        assertEquals(TelemetryData.FlightReadiness.LANDED, landed)
        assertTrue(landed.label.startsWith("Do not fly") && landed.label.contains("restart"))
        val sim = at("LANDED", fs = 0x100).flightReadiness                                     // NSF_SIM_ACTIVE
        assertEquals(TelemetryData.FlightReadiness.LANDED_SIM, sim)
        assertTrue(sim.label.startsWith("Do not fly") && sim.label.contains("Stop"))
        assertEquals(TelemetryData.FlightReadiness.IN_FLIGHT, at("INFLIGHT").flightReadiness)
        for (st in listOf("INITIALIZATION", "INIT", "MAG_CAL", "SOMETHING_NEW")) {
            assertEquals(TelemetryData.FlightReadiness.NOT_READY, at(st).flightReadiness, st)
        }
        // the state is read before the sensors: LANDED with a hard fault is LANDED
        val bad = pack(baro = SH.BAD, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK)
        assertEquals(TelemetryData.FlightReadiness.LANDED, at("LANDED", h = bad).flightReadiness)
        // a hard fault on the pad is still red, and no scorecard still waits
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, at("READY", h = bad).flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.UNKNOWN, decodeOk("""{"st":"LANDED"}""").flightReadiness)
    }

    @Test
    fun `readiness all OK is ready`() {
        val t = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK))
        assertTrue(t.hasSensorHealth)
        assertEquals(TelemetryData.FlightReadiness.READY, t.flightReadiness)
        assertEquals(7, t.sensorHealthRows.size)               // 6 core + Pyro, none enabled
    }

    @Test
    fun `readiness hard faults are notReady`() {
        val baro = decodeHealth(pack(baro = SH.BAD, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK))
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, baro.flightReadiness)
        val batt = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.BAD))
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, batt.flightReadiness)
        // A configured pyro with no continuity is a hard fault.
        val pyro = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK, p1 = SH.BAD))
        assertEquals(SH.BAD, pyro.pyroHealth(1))
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, pyro.flightReadiness)
    }

    @Test
    fun `readiness ekf or gnss not OK is caution`() {
        // EKF not converged or GNSS without a fix gate green down to amber,
        // but aren't hard faults (you wait them out).
        val ekf = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.DEGRADED, gnss = SH.OK, batt = SH.OK))
        assertEquals(TelemetryData.FlightReadiness.CAUTION, ekf.flightReadiness)
        val gnss = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.BAD, batt = SH.OK))
        assertEquals(TelemetryData.FlightReadiness.CAUTION, gnss.flightReadiness)   // no fix → amber, not red
        // A configured-but-untested pyro is amber too.
        val pyro = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK, p1 = SH.DEGRADED))
        assertEquals(TelemetryData.FlightReadiness.CAUTION, pyro.flightReadiness)
    }

    @Test
    fun `readiness storage gates and NA is ignored`() {
        // #281/#278: BAD (full/failing NAND) is a hard fault; DEGRADED (low
        // space) gates green down to amber; N/A (older firmware) is ignored.
        val full = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.BAD))
        assertEquals(SH.BAD, full.storageHealth)
        assertEquals(TelemetryData.FlightReadiness.NOT_READY, full.flightReadiness)
        val low = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.DEGRADED))
        assertEquals(TelemetryData.FlightReadiness.CAUTION, low.flightReadiness)
        val ok = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK))
        assertEquals(TelemetryData.FlightReadiness.READY, ok.flightReadiness)
        assertEquals(8, ok.sensorHealthRows.size)              // 6 core + Pyro + Storage
        assertTrue(ok.sensorHealthRows.any { it.name == "Storage" })
        // N/A storage (older firmware / BS frame) is ignored: no row, still green.
        val naStor = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK))
        assertEquals(SH.NA, naStor.storageHealth)
        assertEquals(TelemetryData.FlightReadiness.READY, naStor.flightReadiness)
        assertFalse(naStor.sensorHealthRows.any { it.name == "Storage" })
    }

    @Test
    fun `readiness mag is advisory and does not gate`() {
        val t = decodeHealth(pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.BAD, gnss = SH.OK, batt = SH.OK))
        assertEquals(SH.BAD, t.magHealth)
        assertEquals(TelemetryData.FlightReadiness.READY, t.flightReadiness)
    }

    // ── GNSS board IMU ("gi") ─────────────────────────────────────────────

    /** "h" plus an optional "gi"; null leaves the key out, as older firmware and a v5 rocket or BS do. */
    private fun decodeHealth(health: Int, gi: String?): TelemetryData =
        decodeOk(if (gi == null) """{"h":$health}""" else """{"h":$health,"gi":$gi}""")

    /**
     * "h" plus optional "gi" and "gw"; null leaves a key out, as older
     * firmware does, and a base station always leaves out "gw".
     */
    private fun decodeWhy(gi: String?, gw: String?, health: Int = 1): TelemetryData {
        val giPart = if (gi == null) "" else ""","gi":$gi"""
        val gwPart = if (gw == null) "" else ""","gw":$gw"""
        return decodeOk("""{"h":$health$giPart$gwPart}""")
    }

    // The GNSS IMU dot's lines, word for word; iOS pins the same strings.
    private val gnssImuGreenLine = "The GNSS board's IMU is fully aiding its tracking loops."
    private val gnssImuAmberLine = "The GNSS board's IMU isn't fully aiding yet."
    private val gnssImuRedLine = "The GNSS board's IMU isn't aiding."
    /** By FCS_GNSS_IMU_WHY_* code (RocketComputerTypes.h). */
    private val gnssImuWhyLines = mapOf(
        1 to "Waiting for the GNSS board to report on its IMU.",
        2 to "The GNSS board's IMU is starting.",
        3 to "The GNSS board's IMU starts aiding once the board has a fix.",
        4 to "The GNSS board's IMU is getting ready to aid. Keep the rocket still.",
        5 to "The GNSS board doesn't know how it's mounted, so its IMU can't fully aid. Run Accelerometer Calibration in Settings.",
        6 to "The GNSS board's IMU aids the vertical only until the flight computer's attitude and heading are ready. Check the Nav and Mag dots.",
        7 to "The GNSS board's IMU aids the vertical only while it checks the flight computer's attitude.",
        8 to "The GNSS board's mounting doesn't match the flight computer's attitude, so its IMU aids the vertical only. If the board moved, rerun Accelerometer Calibration.",
        9 to "The GNSS board's IMU is off or didn't start, so it won't aid. Restart the flight computer; if the dot stays red, check the GNSS board's settings.",
        10 to "The GNSS board's IMU runs but won't aid: its settings keep it out, or it failed its at-rest check. Keep the rocket still and restart the flight computer; if the dot stays red, check the GNSS board's settings.",
        11 to "The GNSS board's IMU failed its at-rest check, so it won't aid. Keep the rocket still and restart the flight computer; if the dot stays red, rerun Accelerometer Calibration before flying.",
        12 to "The GNSS board stopped using its IMU when its data dropped out. If the dot stays red on the pad, restart the flight computer.",
    )

    @Test
    fun `gnss imu key decodes and absent or unknown is NA`() {
        // A plain integer with the SensorHealth values, not a bitfield.
        val absent = decodeHealth(1, null)
        assertNull(absent.gnssImuState)
        assertEquals(SH.NA, absent.gnssImuHealth)
        assertEquals(SH.NA, decodeHealth(1, "0").gnssImuHealth)
        assertEquals(SH.OK, decodeHealth(1, "1").gnssImuHealth)
        assertEquals(SH.DEGRADED, decodeHealth(1, "2").gnssImuHealth)
        assertEquals(SH.BAD, decodeHealth(1, "3").gnssImuHealth)
        assertEquals(3, decodeHealth(1, "3").gnssImuState)
        // Out of range reads as NA (hidden), not as a state it isn't.
        assertEquals(SH.NA, decodeHealth(1, "4").gnssImuHealth)
        assertEquals(SH.NA, decodeHealth(1, "-1").gnssImuHealth)
        // #571 tolerance: a float or string on the wire still decodes, and
        // never costs the rest of the frame.
        assertEquals(SH.DEGRADED, decodeHealth(1, "2.0").gnssImuHealth)
        val str = decodeHealth(1, "\"1\"")
        assertEquals(SH.OK, str.gnssImuHealth)
        assertEquals(SH.OK, str.baroHealth)
        // "gi" lives outside "h": it must not leak into any bitfield item.
        val giOnly = decodeHealth(0, "3")
        assertEquals(0, giOnly.sensorHealth)
        assertEquals(SH.NA, giOnly.magHealth)
        assertFalse(giOnly.hasSensorHealth)
    }

    @Test
    fun `gnss imu row appears only when present and not 0`() {
        val h = pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK)
        for (gi in listOf(null, "0")) {
            val t = decodeHealth(h, gi)
            assertFalse(t.sensorHealthRows.any { it.name == "GNSS IMU" }, "gi ${gi ?: "absent"}")
            assertEquals(8, t.sensorHealthRows.size)              // 6 core + Pyro + Storage
        }
        // Without "gw" (older firmware, a base-station link), amber and red
        // say only the colour's own line.
        val expected = listOf(
            Triple("1", SH.OK, gnssImuGreenLine),
            Triple("2", SH.DEGRADED, gnssImuAmberLine),
            Triple("3", SH.BAD, gnssImuRedLine),
        )
        for ((gi, state, detail) in expected) {
            val t = decodeHealth(h, gi)
            assertEquals(
                listOf("Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "GNSS IMU", "IMU", "Baro"),
                t.sensorHealthRows.map { it.name },
            )
            val row = t.sensorHealthRows.single { it.name == "GNSS IMU" }
            assertEquals(state, row.state)
            assertEquals(detail, row.detail)
        }
        // The other rows carry no line of their own.
        assertTrue(decodeHealth(h, "1").sensorHealthRows.filter { it.name != "GNSS IMU" }.all { it.detail == null })
        assertNull(gnssImuHealthDetail(SH.NA))
    }

    @Test
    fun `gnss imu reason key decodes and absent or unknown gives the colour line`() {
        // Absent: older firmware, or a base-station link (LoRa carries the
        // colour only). The colour's own line shows.
        val absent = decodeWhy(gi = "2", gw = null)
        assertNull(absent.gnssImuWhy)
        assertEquals(gnssImuAmberLine, absent.gnssImuReasonLine)
        assertEquals(gnssImuRedLine, decodeWhy(gi = "3", gw = null).gnssImuReasonLine)
        val relayed = decodeOk("""{"h":1,"gi":3,"rid":2,"run":"Dart","rssi":-90.0}""")
        assertNull(relayed.gnssImuWhy)
        assertEquals(gnssImuRedLine, relayed.gnssImuReasonLine)
        // Codes 1-12 each have their line, under amber and red alike: the line
        // follows the code (WATCH_ONLY is amber for 10 s, then red).
        assertEquals((1..12).toSet(), gnssImuWhyLines.keys)
        for ((code, line) in gnssImuWhyLines) {
            for (gi in listOf("2", "3")) {
                val t = decodeWhy(gi = gi, gw = "$code")
                assertEquals(code, t.gnssImuWhy)
                assertEquals(line, t.gnssImuReasonLine, "gi $gi, gw $code")
            }
        }
        // 0 (none) and a code this build does not know (13+, from a newer
        // flight computer) show the colour's own line.
        for (gw in listOf("0", "13", "255", "-1")) {
            assertEquals(gnssImuAmberLine, decodeWhy(gi = "2", gw = gw).gnssImuReasonLine, "gw $gw")
            assertEquals(gnssImuRedLine, decodeWhy(gi = "3", gw = gw).gnssImuReasonLine, "gw $gw")
        }
        // #571 tolerance: a float or string on the wire still decodes, and
        // garbage costs that one field, never the frame.
        assertEquals(9, decodeWhy(gi = "3", gw = "9.0").gnssImuWhy)
        assertEquals(9, decodeWhy(gi = "3", gw = "\"9\"").gnssImuWhy)
        val garbage = decodeWhy(gi = "3", gw = "true")
        assertNull(garbage.gnssImuWhy)
        assertEquals(SH.BAD, garbage.gnssImuHealth)
        assertEquals(gnssImuRedLine, garbage.gnssImuReasonLine)
        // "gw" lives outside "h" and apart from "gi": it colours nothing.
        val gwOnly = decodeWhy(gi = null, gw = "9", health = 0)
        assertEquals(9, gwOnly.gnssImuWhy)
        assertEquals(0, gwOnly.sensorHealth)
        assertEquals(SH.NA, gwOnly.gnssImuHealth)
        assertFalse(gwOnly.hasSensorHealth)
        assertEquals(SH.DEGRADED, decodeWhy(gi = "2", gw = "11").gnssImuHealth)
        assertEquals(SH.NA, decodeWhy(gi = "2", gw = "11").mountHealth)
    }

    @Test
    fun `gnss imu reason line only while amber or red`() {
        val h = pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK)
        fun dotLine(t: TelemetryData) = t.sensorHealthRows.single { it.name == "GNSS IMU" }.detail
        // Green: no line under the dots, and the dot keeps its one sentence
        // whatever "gw" says (the out computer sends none with green).
        val green = decodeWhy(gi = "1", gw = "9", health = h)
        assertNull(green.gnssImuReasonLine)
        assertEquals(gnssImuGreenLine, dotLine(green))
        // No dot (no "gi", 0, or a value it does not know): no line either.
        for (gi in listOf(null, "0", "4")) {
            val t = decodeWhy(gi = gi, gw = "9", health = h)
            assertNull(t.gnssImuReasonLine, "gi ${gi ?: "absent"}")
            assertFalse(t.sensorHealthRows.any { it.name == "GNSS IMU" }, "gi ${gi ?: "absent"}")
        }
        // Red, IMU_OFF: the line, and the dot's TalkBack state is the same
        // sentence.
        val red = decodeWhy(gi = "3", gw = "9", health = h)
        assertEquals(gnssImuWhyLines.getValue(9), red.gnssImuReasonLine)
        assertEquals(red.gnssImuReasonLine, dotLine(red))
        // Amber, NO_ATT: the heading gate holding the flight computer's attitude.
        val amber = decodeWhy(gi = "2", gw = "6", health = h)
        assertEquals(gnssImuWhyLines.getValue(6), amber.gnssImuReasonLine)
        assertEquals(amber.gnssImuReasonLine, dotLine(amber))
        // Still the only row with a line of its own, in the same place.
        assertTrue(red.sensorHealthRows.filter { it.name != "GNSS IMU" }.all { it.detail == null })
        assertEquals(
            listOf("Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "GNSS IMU", "IMU", "Baro"),
            red.sensorHealthRows.map { it.name },
        )
        // The function itself, by colour, with and without a reason.
        assertEquals(gnssImuGreenLine, gnssImuHealthDetail(SH.OK, 9))
        assertEquals(gnssImuAmberLine, gnssImuHealthDetail(SH.DEGRADED))
        assertEquals(gnssImuWhyLines.getValue(10), gnssImuHealthDetail(SH.DEGRADED, 10))
        assertEquals(gnssImuWhyLines.getValue(10), gnssImuHealthDetail(SH.BAD, 10))
        assertEquals(gnssImuRedLine, gnssImuHealthDetail(SH.BAD, null))
        assertNull(gnssImuHealthDetail(SH.NA, 9))
    }

    @Test
    fun `gnss imu never changes the go no-go verdict`() {
        // Advisory only, like Mag: no "gi" value, with or without a "gw"
        // reason, moves any of the four outcomes.
        val cases = listOf(
            pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK) to
                TelemetryData.FlightReadiness.READY,
            pack(baro = SH.OK, imu = SH.OK, ekf = SH.DEGRADED, mag = SH.OK, gnss = SH.OK, batt = SH.OK) to
                TelemetryData.FlightReadiness.CAUTION,
            pack(baro = SH.OK, imu = SH.BAD, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK) to
                TelemetryData.FlightReadiness.NOT_READY,
            0 to TelemetryData.FlightReadiness.UNKNOWN,
        )
        for ((h, verdict) in cases) {
            for (gi in listOf(null, "0", "1", "2", "3", "4")) {
                assertEquals(verdict, decodeHealth(h, gi).flightReadiness, "h $h, gi ${gi ?: "absent"}")
                for (gw in listOf("0", "6", "9", "11", "12", "13")) {
                    assertEquals(
                        verdict, decodeWhy(gi, gw, health = h).flightReadiness,
                        "h $h, gi ${gi ?: "absent"}, gw $gw",
                    )
                }
            }
        }
    }

    // ── AUTO mounting confirmed on the pad ("mo", #1755) ─────────────────

    /**
     * "h" plus optional "gi" and "mo"; null leaves a key out, as older firmware,
     * a manual code, a rocket off the pad and an older base station do.
     */
    private fun decodeMount(health: Int, mo: String?, gi: String? = null): TelemetryData {
        val giPart = if (gi == null) "" else ""","gi":$gi"""
        val moPart = if (mo == null) "" else ""","mo":$mo"""
        return decodeOk("""{"h":$health$giPart$moPart}""")
    }

    private val mountOkDetail =
        "The board found which way its nose points from a still moment on the pad in the last 30 s."
    private val mountDegradedDetail =
        "The AUTO mounting has not been confirmed by a still moment on the pad in the last 30 s:" +
            " let the rocket sit still on the rail, or set a manual mounting code."

    @Test
    fun `mount key decodes and absent or unknown is NA`() {
        // A plain integer with the SensorHealth values, not a bitfield.
        val absent = decodeMount(1, null)
        assertNull(absent.mountState)
        assertEquals(SH.NA, absent.mountHealth)
        assertEquals(SH.NA, decodeMount(1, "0").mountHealth)
        assertEquals(SH.OK, decodeMount(1, "1").mountHealth)
        assertEquals(SH.DEGRADED, decodeMount(1, "2").mountHealth)
        assertEquals(2, decodeMount(1, "2").mountState)
        // Out of range reads as NA (hidden), not as a state it isn't.
        assertEquals(SH.NA, decodeMount(1, "4").mountHealth)
        assertEquals(SH.NA, decodeMount(1, "-1").mountHealth)
        // #571 tolerance: a float or string on the wire still decodes, and
        // never costs the rest of the frame.
        assertEquals(SH.DEGRADED, decodeMount(1, "2.0").mountHealth)
        val str = decodeMount(1, "\"1\"")
        assertEquals(SH.OK, str.mountHealth)
        assertEquals(SH.OK, str.baroHealth)
        // "mo" lives outside "h" and apart from "gi": neither leaks into the other.
        val both = decodeMount(0, "1", gi = "3")
        assertEquals(0, both.sensorHealth)
        assertEquals(SH.BAD, both.gnssImuHealth)
        assertEquals(SH.OK, both.mountHealth)
        assertFalse(both.hasSensorHealth)
        assertEquals(SH.NA, decodeMount(1, null, gi = "2").mountHealth)
        assertEquals(SH.NA, decodeMount(1, "2").gnssImuHealth)
    }

    @Test
    fun `mount row appears only when present and not 0`() {
        val h = pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK)
        for (mo in listOf(null, "0")) {
            val t = decodeMount(h, mo)
            assertFalse(t.sensorHealthRows.any { it.name == "Mounting" }, "mo ${mo ?: "absent"}")
            assertEquals(8, t.sensorHealthRows.size)              // 6 core + Pyro + Storage
        }
        for ((mo, state, detail) in listOf(
            Triple("1", SH.OK, mountOkDetail),
            Triple("2", SH.DEGRADED, mountDegradedDetail),
        )) {
            val t = decodeMount(h, mo)
            assertEquals(
                listOf("Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "Mounting", "IMU", "Baro"),
                t.sensorHealthRows.map { it.name },
            )
            val row = t.sensorHealthRows.single { it.name == "Mounting" }
            assertEquals(state, row.state)
            assertEquals(detail, row.detail)
            assertEquals(
                listOf("Pyro", "Battery", "Storage", "GNSS", "Mag", "Nav", "Mounting", "GNSS IMU", "IMU", "Baro"),
                decodeMount(h, mo, gi = "1").sensorHealthRows.map { it.name },
            )
        }
        assertEquals(mountOkDetail, mountHealthDetail(SH.OK))
        assertEquals(mountDegradedDetail, mountHealthDetail(SH.DEGRADED))
        assertNull(mountHealthDetail(SH.NA))
    }

    @Test
    fun `mount degraded gates green to amber and never red`() {
        val allOk = pack(baro = SH.OK, imu = SH.OK, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK, storage = SH.OK)
        assertEquals(TelemetryData.FlightReadiness.READY, decodeMount(allOk, null).flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.READY, decodeMount(allOk, "0").flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.READY, decodeMount(allOk, "1").flightReadiness)
        assertEquals(TelemetryData.FlightReadiness.CAUTION, decodeMount(allOk, "2").flightReadiness)
        // An unknown value reads NA: ignored, not amber.
        assertEquals(TelemetryData.FlightReadiness.READY, decodeMount(allOk, "4").flightReadiness)
        // Never red: even 3, a state the flight computer does not send, stays amber.
        assertEquals(TelemetryData.FlightReadiness.CAUTION, decodeMount(allOk, "3").flightReadiness)
        // It does not lift a verdict either: red stays red, amber stays amber,
        // and no scorecard stays unknown.
        val red = pack(baro = SH.OK, imu = SH.BAD, ekf = SH.OK, mag = SH.OK, gnss = SH.OK, batt = SH.OK)
        val amber = pack(baro = SH.OK, imu = SH.OK, ekf = SH.DEGRADED, mag = SH.OK, gnss = SH.OK, batt = SH.OK)
        for (mo in listOf(null, "0", "1", "2", "3")) {
            val tag = "mo ${mo ?: "absent"}"
            assertEquals(TelemetryData.FlightReadiness.NOT_READY, decodeMount(red, mo).flightReadiness, tag)
            assertEquals(TelemetryData.FlightReadiness.CAUTION, decodeMount(amber, mo).flightReadiness, tag)
            assertEquals(TelemetryData.FlightReadiness.UNKNOWN, decodeMount(0, mo).flightReadiness, tag)
        }
        // The GNSS board's IMU stays advisory beside it.
        assertEquals(TelemetryData.FlightReadiness.READY, decodeMount(allOk, "1", gi = "3").flightReadiness)
    }

    @Test
    fun `health rows include only configured pyros`() {
        val none = decodeHealth(pack(baro = SH.OK, imu = SH.OK))
        // One grey dot for the four of them, first (user, 2026-12-28).
        assertEquals("Pyro" to SH.NA, none.sensorHealthRows.first().let { it.name to it.state })
        assertEquals(1 + 6, none.sensorHealthRows.size)
        val two = decodeHealth(pack(baro = SH.OK, imu = SH.OK, p1 = SH.OK, p3 = SH.BAD))
        assertEquals(6 + 2, two.sensorHealthRows.size)
        assertTrue(two.sensorHealthRows.any { it.name == "Pyro 1" })
        assertTrue(two.sensorHealthRows.any { it.name == "Pyro 3" })
        assertFalse(two.sensorHealthRows.any { it.name == "Pyro 2" || it.name == "Pyro" })
    }

    // ── MTU trim flag (#282) ──────────────────────────────────────────────

    @Test
    fun `trim flag decodes and defaults false`() {
        val plain = decodeOk("""{"st":"INFLIGHT"}""")
        assertFalse(plain.fieldsTrimmed)

        val trimmed = decodeOk("""{"st":"INFLIGHT","fs":7,"tr":1}""")
        assertTrue(trimmed.fieldsTrimmed)
        assertEquals("INFLIGHT", trimmed.state)
        assertTrue(trimmed.launchFlag)   // tail trim must not corrupt earlier fields
    }

    /**
     * "tr":1 says a Tier 1 field was left out (and is all older firmware
     * sends); "tr":2 says Tier 1 arrived whole and only the tail went. Both are
     * trimmed frames; only 1 is a Tier 1 trim. A value this app predates reads
     * as the vital case, not the quiet one. iOS twin:
     * `testTrimFlag_TwoMeansTier1Whole`.
     */
    @Test
    fun `trim flag 2 means tier 1 arrived whole`() {
        assertFalse(decodeOk("""{"st":"READY"}""").tier1Trimmed)

        val vital = decodeOk("""{"st":"READY","tr":1}""")
        assertTrue(vital.fieldsTrimmed)
        assertTrue(vital.tier1Trimmed)

        val tail = decodeOk("""{"st":"READY","nsat":15,"tr":2}""")
        assertTrue(tail.fieldsTrimmed)
        assertFalse(tail.tier1Trimmed)
        assertEquals(15, tail.numSats)

        val future = decodeOk("""{"st":"READY","tr":3}""")
        assertTrue(future.fieldsTrimmed)
        assertTrue(future.tier1Trimmed)
    }

    /**
     * On a frame cut short a clear flag or a count of 0 is the rocket's word
     * only when its key came, so the decoder says which keys did. A key that
     * came with the value 0 came. iOS twin: `flags_received`,
     * `num_sats_received`.
     */
    @Test
    fun `flags and satellite count say whether their keys came`() {
        val both = decodeOk("""{"st":"READY","fs":64,"nsat":9,"tr":1}""")
        assertTrue(both.flagsReceived)
        assertTrue(both.numSatsReceived)

        // Zero is a value: not logging, no satellites, said by the rocket.
        val zeros = decodeOk("""{"st":"READY","fs":0,"nsat":0,"tr":1}""")
        assertTrue(zeros.flagsReceived)
        assertTrue(zeros.numSatsReceived)
        assertEquals(0, zeros.flightStatusBits)
        assertEquals(0, zeros.numSats)

        // Neither key fit: the same zeros, and nobody said them.
        val neither = decodeOk("""{"st":"READY","tr":1}""")
        assertFalse(neither.flagsReceived)
        assertFalse(neither.numSatsReceived)
        assertEquals(0, neither.flightStatusBits)
        assertEquals(0, neither.numSats)

        // Each key stands for itself.
        val flagsOnly = decodeOk("""{"st":"READY","fs":64,"tr":1}""")
        assertTrue(flagsOnly.flagsReceived)
        assertFalse(flagsOnly.numSatsReceived)
        val countOnly = decodeOk("""{"st":"READY","nsat":9,"tr":1}""")
        assertFalse(countOnly.flagsReceived)
        assertTrue(countOnly.numSatsReceived)
    }

    // ── Logging indicator (#137) ──────────────────────────────────────────

    @Test
    fun `rocket logging active suppressed only in LANDED`() {
        // fs bit 6 = log.
        val landed = decodeOk("""{"st":"LANDED","fs":64}""")
        assertTrue(landed.loggingActive)
        assertFalse(landed.rocketLoggingActive, "post-flight drain window must be suppressed")
        // Trust the flag in every other state — bench logging from READY is real.
        val ready = decodeOk("""{"st":"READY","fs":64}""")
        assertTrue(ready.rocketLoggingActive)
        val off = decodeOk("""{"st":"READY","fs":0}""")
        assertFalse(off.rocketLoggingActive)
    }

    // ── Relayed IMU orientation (#390: "imo" = (mode << 5) | code) ────────

    private fun decodeIMO(imo: Int?): TelemetryData {
        val body = imo?.let { """"imo": $it,""" } ?: ""
        return decodeOk("""{ $body "st": "PRELAUNCH" }""")
    }

    @Test
    fun `relayed orientation auto snap code`() {
        // mode 3 (auto), code 21 = -Z r90: (3 << 5) | 21 = 117
        val t = decodeIMO(117)
        assertEquals(IMUOrientationMode.AUTO_SNAP, t.relayedOrientationMode)
        assertEquals("-Z r90", t.relayedOrientationName)
    }

    @Test
    fun `relayed orientation manual and default`() {
        val manual = decodeIMO((2 shl 5) or 0)     // manual, +X
        assertEquals(IMUOrientationMode.MANUAL, manual.relayedOrientationMode)
        assertEquals("+X", manual.relayedOrientationName)

        val def = decodeIMO((1 shl 5) or 0)        // default mounting
        assertEquals(IMUOrientationMode.DEFAULT_MOUNTING, def.relayedOrientationMode)
        assertEquals("+X", def.relayedOrientationName)
    }

    @Test
    fun `relayed orientation auto exact sentinel`() {
        // Code 31 = auto-exact, no discrete code — must still produce a
        // non-empty name (the IMU card's line gates on it), not "?" or "".
        val t = decodeIMO((3 shl 5) or 31)
        assertEquals(IMUOrientationMode.AUTO_EXACT, t.relayedOrientationMode)
        assertEquals("custom", t.relayedOrientationName)
    }

    @Test
    fun `relayed orientation absent or legacy is unknown`() {
        // Missing key (pre-#390 firmware / trimmed tail) → unknown, empty
        // name → the BS view renders no orientation line at all.
        val absent = decodeIMO(null)
        assertEquals(IMUOrientationMode.UNKNOWN, absent.relayedOrientationMode)
        assertEquals("", absent.relayedOrientationName)

        // Wire mode 0 should never be emitted, but a zero must not render as
        // a confident "+X default".
        val zero = decodeIMO(0)
        assertEquals(IMUOrientationMode.UNKNOWN, zero.relayedOrientationMode)
        assertEquals("", zero.relayedOrientationName)
    }

    @Test
    fun `soc display never shows a negative percent`() {
        // A rocket on USB sits below the 2S curve, so the OC clamps SOC to 0
        // before packing.  The i16 spans -25..125% for headroom, so an exact
        // 0% comes back as -0.00077 and printed as "-0.0%" on the dashboard.
        // The one that actually shipped: the OC prints SOC to one decimal,
        // so an exact 0% arrives as the literal -0.0, which is == 0.0 and so
        // survives any clamp untouched.
        assertEquals("0.0%", TelemetryData(soc = -0.0f).socDisplay)
        assertEquals("0.0%", TelemetryData(soc = -0.00077f).socDisplay)
        assertEquals("0.0%", TelemetryData(soc = -25f).socDisplay)
        assertEquals("100.0%", TelemetryData(soc = 125f).socDisplay)
        // In-range values are untouched, and absent stays absent.
        assertEquals("42.5%", TelemetryData(soc = 42.5f).socDisplay)
        assertEquals("\u2014", TelemetryData(soc = null).socDisplay)
    }

    // ── FC boot progress ("bs"/"bt"/"bd") ─────────────────────────────────
    // Twin of iOS FcBootProgressTests — same inputs, same rendered strings.

    @Test
    fun `boot keys decode together`() {
        val t = decodeOk("""{"st":"INITIALIZATION","bs":2,"bt":4200,"bd":2}""")
        assertTrue(t.fcBooting)
        assertEquals(2, t.fcBootStepRaw)
        assertEquals(FcBootStep.SENSORS, t.fcBootStep)
        assertEquals(4200, t.fcBootElapsedMs)
        assertEquals(FCB_DEG_GNSS, t.fcBootDegraded)
        assertEquals(listOf("GNSS"), t.fcBootDegradedSubsystems)
    }

    @Test
    fun `absent bd is the normal boot`() {
        val t = decodeOk("""{"st":"INITIALIZATION","bs":4,"bt":9000}""")
        assertEquals(0, t.fcBootDegraded)
        assertEquals(emptyList(), t.fcBootDegradedSubsystems)
        assertEquals("Starting servos", t.fcBootStatusLine())
    }

    @Test
    fun `all boot keys absent is the running FC`() {
        // Every frame from a running FC.  No progress to show, no error.
        val t = decodeOk("""{"st":"PRELAUNCH","nsat":9}""")
        assertFalse(t.fcBooting)
        assertNull(t.fcBootStepRaw)
        assertNull(t.fcBootElapsedMs)
        assertEquals(0, t.fcBootDegraded)
        assertNull(t.fcBootStepLabel)
        assertNull(t.fcBootStatusLine(), "no \"bs\" = the FC is past boot (or silent)")
        assertEquals("PRELAUNCH", t.state, "frame must decode as a whole")
    }

    @Test
    fun `boot integer keys tolerate float and string`() {
        // Same lenient-optional convention as hch/nidd (#571): one off-type
        // key must degrade that key, never throw away the whole frame.
        val t = decodeOk("""{"st":"INITIALIZATION","bs":"3","bt":7000.0,"bd":"4"}""")
        assertEquals(FcBootStep.GNSS, t.fcBootStep)
        assertEquals(7000, t.fcBootElapsedMs)
        assertEquals(FCB_DEG_SERVOS, t.fcBootDegraded)
        assertEquals("INITIALIZATION", t.state)
    }

    @Test
    fun `every step has its label`() {
        val expected = mapOf(
            FcBootStep.LINKS to "Linking to flight computer",
            FcBootStep.NVS to "Loading saved settings",
            FcBootStep.SENSORS to "Starting sensors",
            FcBootStep.GNSS to "Starting GNSS",
            FcBootStep.SERVOS to "Starting servos",
            FcBootStep.COMPLETE to "Flight computer ready",
            FcBootStep.RESCUE to "Rescue mode — ready for a firmware update",
            FcBootStep.NO_FLIGHT_LOOP to "Flight computer not running — no flight loop",
        )
        for ((step, label) in expected) {
            assertEquals(label, step.label)
            assertEquals(label, decodeOk("""{"bs":${step.raw}}""").fcBootStatusLine())
        }
        assertEquals(expected.size, FcBootStep.entries.size)
        // FCB_STEP_COUNT counts the progress steps; RESCUE and NO_FLIGHT_LOOP
        // are states outside that range (64 and 65 in RocketComputerTypes.h).
        assertEquals(expected.size - 2, FcBootStep.STEP_COUNT, "FCB_STEP_COUNT")
        assertEquals(64, FcBootStep.RESCUE.raw, "FCB_RESCUE")
        assertEquals(65, FcBootStep.NO_FLIGHT_LOOP.raw, "FCB_NO_FLIGHT_LOOP")
    }

    @Test
    fun `rescue mode is named and never stalls`() {
        // It stays put by design: "no progress for 300s" would read as "keep
        // waiting", the opposite of what the operator should do.
        val t = decodeOk("""{"st":"INITIALIZATION","bs":64,"bt":412}""")
        assertEquals(FcBootStep.RESCUE, t.fcBootStep)
        assertTrue(t.fcRescue)
        assertFalse(t.fcBootStalled(3600))
        assertEquals("Rescue mode — ready for a firmware update", t.fcBootStatusLine(3600))
        assertFalse(decodeOk("""{"st":"INITIALIZATION","bs":2,"bt":199}""").fcRescue)
    }

    @Test
    fun `no flight loop is named and never stalls`() {
        // Setup finished but the flight task was never created. It used to stay
        // at COMPLETE and read "Flight computer ready"; nothing will change
        // until another image is flashed, so it never reads as "no progress".
        val t = decodeOk("""{"st":"INITIALIZATION","bs":65,"bt":24800}""")
        assertEquals(FcBootStep.NO_FLIGHT_LOOP, t.fcBootStep)
        assertTrue(t.fcNoFlightLoop)
        assertFalse(t.fcRescue)
        assertFalse(t.fcBootStalled(3600))
        assertEquals("Flight computer not running — no flight loop", t.fcBootStatusLine(3600))
        assertFalse(decodeOk("""{"st":"INITIALIZATION","bs":5,"bt":199}""").fcNoFlightLoop)
    }

    @Test
    fun `unknown step renders generically`() {
        // FcBootStep is append-only: a newer FC will report steps this build
        // has never heard of, and the line must still say something useful.
        val t = decodeOk("""{"st":"INITIALIZATION","bs":99,"bt":1200}""")
        assertTrue(t.fcBooting)
        assertNull(t.fcBootStep)
        assertEquals(99, t.fcBootStepRaw, "the raw wire value is kept")
        assertEquals(FC_BOOT_UNKNOWN_LABEL, t.fcBootStatusLine())
        assertEquals("Starting up\u2026", t.fcBootStatusLine())
    }

    @Test
    fun `degraded bits name their subsystem`() {
        fun names(bits: Int): List<String> =
            decodeOk("""{"bs":5,"bd":$bits}""").fcBootDegradedSubsystems
        assertEquals(listOf("sensors"), names(0x01))
        assertEquals(listOf("GNSS"), names(0x02))
        assertEquals(listOf("servos"), names(0x04))
        assertEquals(listOf("saved settings"), names(0x08))
        assertEquals(listOf("sensors", "GNSS", "servos", "saved settings"), names(0x0F))
    }

    @Test
    fun `degraded is surfaced on the line`() {
        // Boot CONTINUES past a degraded step, so the line is the only place
        // the operator learns the receiver never came up.
        val t = decodeOk("""{"bs":5,"bt":9000,"bd":2}""")
        assertEquals("Flight computer ready — degraded: GNSS", t.fcBootStatusLine())
    }

    @Test
    fun `a fresh step is not stalled`() {
        val t = decodeOk("""{"bs":2,"bt":2000}""")
        assertFalse(t.fcBootStalled(dwellS = 3))
        assertEquals("Starting sensors", t.fcBootStatusLine(dwellS = 3))
    }

    @Test
    fun `a stalled sensor step blames GNSS`() {
        // sensor_collector.begin() blocks to its ~35 s deadline when the
        // module is dead, so a boot parked on SENSORS IS the dead-GNSS stall.
        val t = decodeOk("""{"bs":2,"bt":2000}""")
        assertTrue(t.fcBootStalled(dwellS = 50))
        assertEquals(
            "Starting sensors — no progress for 50s, GNSS may be dead",
            t.fcBootStatusLine(dwellS = 50),
        )
    }

    @Test
    fun `a stall on another step says so without blame`() {
        assertEquals(
            "Starting servos — no progress for 20s",
            decodeOk("""{"bs":4,"bt":5000}""").fcBootStatusLine(dwellS = 20),
        )
        // Stall and degraded ride the same line, stall first.
        assertEquals(
            "Starting servos — no progress for 20s — degraded: GNSS",
            decodeOk("""{"bs":4,"bt":5000,"bd":2}""").fcBootStatusLine(dwellS = 20),
        )
    }

    /**
     * Regression, measured on the bench 2026-08-19: a HEALTHY board sits on
     * SENSORS for ~21 s, because GNSS bootstrap runs inside
     * sensor_collector.begin() (it walks 460800 -> swapped RX/TX -> 9600 ->
     * 38400 before settling, then reads OTP).  This shipped with a single 12 s
     * threshold and so cried "GNSS may be dead" on every normal boot -- the
     * fastest way to teach an operator to ignore the warning.  Pin the real
     * measured duration as explicitly NOT a stall.
     */
    @Test
    fun `the measured healthy sensor duration is not a stall`() {
        val t = decodeOk("""{"bs":2,"bt":199}""")
        assertFalse(t.fcBootStalled(dwellS = 21))
        assertEquals("Starting sensors", t.fcBootStatusLine(dwellS = 21))
        // The servo step's own measured 4.2 s must not trip its budget either.
        val servos = decodeOk("""{"bs":4,"bt":21156}""")
        assertFalse(servos.fcBootStalled(dwellS = 5))
    }

    @Test
    fun `the complete step never stalls`() {
        // FCB_COMPLETE means setup_fc() finished; the app is only waiting for
        // the first real NonSensorData, which is not the FC's fault.
        val t = decodeOk("""{"bs":5,"bt":10000}""")
        assertFalse(t.fcBootStalled(dwellS = 60))
        assertEquals("Flight computer ready", t.fcBootStatusLine(dwellS = 60))
    }

    @Test
    fun `no boot keys while INITIALIZATION reads as waiting`() {
        // The whole point of the line: a zeroed rocket_state must not pass for
        // a live flight computer that is "initializing".
        assertEquals(
            "Waiting for flight computer\u2026",
            decodeOk("""{"st":"INITIALIZATION"}""").fcBootStatusLine(),
        )
        assertEquals(
            FC_BOOT_SILENT_LABEL,
            decodeOk("""{"st":"INITIALIZATION"}""").fcBootStatusLine(dwellS = 30),
        )
    }

    @Test
    fun `running states get no secondary line`() {
        for (st in listOf("READY", "PRELAUNCH", "INFLIGHT", "COMPLETE", "LANDED")) {
            assertNull(
                decodeOk("""{"st":"$st"}""").fcBootStatusLine(),
                "$st is a live state — nothing to qualify",
            )
        }
        assertNull(decodeOk("{}").fcBootStatusLine())
    }

    @Test
    fun `base station soc display follows the same rules as the rocket's`() {
        // The BS pack empties the same way and would print the same "-0.0%".
        assertEquals("0.0%", TelemetryData(bsSoc = -0.0f).bsSocDisplay)
        assertEquals("100.0%", TelemetryData(bsSoc = 125f).bsSocDisplay)
        assertEquals("98.2%", TelemetryData(bsSoc = 98.2f).bsSocDisplay)
        // Absent on a direct rocket link, where the row is not rendered at all.
        assertEquals("\u2014", TelemetryData(bsSoc = null).bsSocDisplay)
    }

    // ---- #850: rail currents (camera / servo high-side switches) ----

    /**
     * An absent key means the board has NO monitor fitted (V7/V8, mini, or
     * pre-#850 firmware). That is a different fact from "measured 0.0 A", and
     * the distinction is the point: a camera that is off and a camera with no
     * monitor both sit at zero, but only one of them is a reading.
     */
    @Test
    fun railCurrents_absentKeysDecodeAsNullNotZero() {
        val t = decodeOk("""{"soc":85.0,"vol":7.4,"cur":-450.0}""")
        assertNull(t.camCurrent)
        assertNull(t.servoCurrent)
        assertEquals("\u2014", railAmpsDisplay(t.camCurrent))
        assertEquals("\u2014", railAmpsDisplay(t.servoCurrent))
    }

    @Test
    fun railCurrents_presentKeysDecode() {
        val t = decodeOk("""{"soc":85.0,"ccur":1.48,"scur":0.34}""")
        assertEquals(1.48f, t.camCurrent!!, 0.001f)
        assertEquals(0.34f, t.servoCurrent!!, 0.001f)
    }

    /** A genuine measured zero must render as a number, not an em dash. */
    @Test
    fun railCurrents_measuredZeroIsNotAbsent() {
        val t = decodeOk("""{"ccur":0.0}""")
        assertNotNull(t.camCurrent)
        assertEquals("0 mA", railAmpsDisplay(t.camCurrent))
        assertNull(t.servoCurrent)
        assertEquals("\u2014", railAmpsDisplay(t.servoCurrent))
    }

    /** Amps at and above 1 A, milliamps below — matching the iOS twin. */
    @Test
    fun railCurrents_displayCrossesOverAtOneAmp() {
        assertEquals("1.48 A", railAmpsDisplay(1.48f))
        assertEquals("1.00 A", railAmpsDisplay(1.0f))
        assertEquals("999 mA", railAmpsDisplay(0.999f))
        assertEquals("340 mA", railAmpsDisplay(0.34f))
        assertEquals("\u2014", railAmpsDisplay(null))
    }

    // --- Hold-up supercap (#1166) ---

    @Test
    fun holdup_presentKeysDecode() {
        val t = decodeOk("""{"soc":85.0,"scap":2.47,"hu":2}""")
        assertEquals(2.47f, t.scapVoltage!!, 0.001f)
        assertEquals(HoldupState.CHARGED, HoldupState.fromCode(t.holdupState))
        assertNull(t.holdupAdvisoryText)
    }

    /** V7/V8/V9 and every relayed frame: no sense line, no key, no line. */
    @Test
    fun holdup_absentKeysStayNull() {
        val t = decodeOk("""{"soc":85.0}""")
        assertNull(t.scapVoltage)
        assertNull(t.holdupState)
        assertNull(t.holdupAdvisoryText)
    }

    @Test
    fun holdup_advisoryOnlyWhenNotCharging() {
        assertNull(decodeOk("""{"scap":0.8,"hu":1}""").holdupAdvisoryText)
        assertEquals(
            "Hold-up capacitor not detected",
            decodeOk("""{"scap":0.31,"hu":3}""").holdupAdvisoryText,
        )
        // "hu" as a float: the flexInt tolerance every integer key has.
        assertEquals("Hold-up capacitor not detected", decodeOk("""{"hu":3.0}""").holdupAdvisoryText)
        // A sense that exists but does not answer is not silence.
        assertEquals("Hold-up capacitor not detected", decodeOk("""{"hu":4}""").holdupAdvisoryText)
        // #1485: a sense line that jumps faster than a capacitor can move.
        assertEquals(HoldupState.NOT_FITTED, HoldupState.fromCode(5))
        assertEquals("Hold-up capacitor not detected", decodeOk("""{"hu":5}""").holdupAdvisoryText)
        // An unknown future code is no verdict at all.
        assertNull(HoldupState.fromCode(9))
        assertNull(decodeOk("""{"hu":9}""").holdupAdvisoryText)
    }

    // --- Pack too high for the board ---
    // iOS twin: TelemetryDataTests, testBatteryHigh_*.

    private fun batteryHigh(health: Int, volts: String?, state: String = "READY"): String? {
        val vol = if (volts == null) "" else ""","vol":$volts"""
        return decodeOk("""{"st":"$state","h":${health shl 10}$vol}""").batteryHighAdvisoryText
    }

    @Test
    fun batteryHigh_saysWhyTheBatteryIsRed() {
        val text = "Battery voltage too high. Use a 2S pack."
        // A 3S on the direct link, and one a base station relays (the voltage stops at 10 V).
        assertEquals(text, batteryHigh(3, "12.3"))
        assertEquals(text, batteryHigh(3, "10.0", "PRELAUNCH"))
        // Sagged under 9 V with the refusal still on: it lifts at 8.8 V.
        assertEquals(text, batteryHigh(3, "8.8"))
        // The rail-off frame, before any state.
        assertEquals(text, decodeOk("""{"h":${3 shl 10},"vol":12.3}""").batteryHighAdvisoryText)
    }

    @Test
    fun batteryHigh_quietForEverythingElse() {
        assertNull(batteryHigh(3, "6.4"), "a flat pack is red too, and not for this")
        assertNull(batteryHigh(1, "8.4"))
        assertNull(batteryHigh(1, "8.7"), "a full high-voltage 2S")
        assertNull(batteryHigh(2, "7.1"))
        assertNull(batteryHigh(1, "9.5"), "the rocket decides, not the app")
        assertNull(batteryHigh(0, "12.0"), "no health: a base station's own frame, older firmware")
        assertNull(batteryHigh(3, null))
        assertNull(batteryHigh(3, "12.3", "INFLIGHT"), "shown bad in flight without a refusal")
        assertNull(batteryHighAdvisoryText(TelemetryData.SensorHealth.BAD, Float.NaN, "READY"))
    }

    // --- Pyro fault-current trip (#1553) ---
    // iOS twin: TelemetryDataTests, testPyroFault_*.

    /** No trip, no overlap, or a board without the consent stage. */
    @Test
    fun pyroFault_absentKeysStayNull() {
        val t = decodeOk("""{"soc":85.0}""")
        assertNull(t.pyroFaultTrips)
        assertNull(t.pyroFaultPeakA)
        assertNull(t.pyroOverlap)
        assertNull(t.pyroFaultAdvisoryText)
        assertNull(t.pyroOverlapAdvisoryText)
    }

    @Test
    fun pyroFault_tripAdvisory() {
        val one = decodeOk("""{"pft":1,"pfa":34.2}""")
        assertEquals(1, one.pyroFaultTrips)
        assertEquals(34.2f, one.pyroFaultPeakA!!, 0.001f)
        assertEquals(
            "Pyro fault-current trip — pack 34.2 A." +
                " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.",
            one.pyroFaultAdvisoryText,
        )
        // 40.9 is the INA230's ceiling: say clipped, not a measurement.
        assertEquals(
            "Pyro fault-current trip ×3 — pack ≥ 40.9 A (clipped)." +
                " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.",
            decodeOk("""{"pft":3,"pfa":40.9}""").pyroFaultAdvisoryText,
        )
        // "pft" as a float, no "pfa": the flexInt tolerance, and no amps clause.
        assertEquals(
            "Pyro fault-current trip ×2." +
                " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.",
            decodeOk("""{"pft":2.0}""").pyroFaultAdvisoryText,
        )
        // A zero count is no trip.
        assertNull(decodeOk("""{"pft":0}""").pyroFaultAdvisoryText)
    }

    /** What a base station last heard of the charges ("pr", #2157). */
    @Test
    fun radioPyroReport() {
        // Nothing heard is not "nothing fired", and 0 is a report.
        assertNull(decodeOk("""{"soc":85.0}""").radioPyro)
        val silent = decodeOk("""{"pr":0}""").radioPyro!!
        assertFalse(silent.isCurrent || silent.faultTrip || silent.isFinal)
        // Fired bits without the flight computer's word mean nothing; the trip holds.
        val old = decodeOk("""{"pr":303}""").radioPyro!!
        assertFalse(old.isCurrent || old.isFinal || (1..4).any(old::fired))
        assertTrue(old.faultTrip)
        // As a float: the flexInt tolerance.
        val landed = decodeOk("""{"pr":281.0}""").radioPyro!!
        assertEquals(listOf(false, true, false, false, true, false), (0..5).map(landed::fired))
        assertTrue(landed.isFinal && !landed.faultTrip)
        assertFalse(decodeOk("""{"pr":25}""").radioPyro!!.isFinal)
        assertEquals(
            "Pyro fault-current trip." +
                " A shorted e-match or harness likely kept that channel from firing. Inspect before flying.",
            decodeOk("""{"pr":48}""").pyroFaultAdvisoryText,
        )
        assertNull(decodeOk("""{"pr":16}""").pyroFaultAdvisoryText)
    }

    @Test
    fun pyroFault_overlapAdvisoryOnlyAboveTwo() {
        assertEquals(
            "3 pyro channels fire at once (~34 A), over the 30 A fault trip," +
                " so some may not fire. Stagger deployment triggers." +
                " Never stagger an air start: light no more than two igniters at once.",
            decodeOk("""{"pfo":3}""").pyroOverlapAdvisoryText,
        )
        assertEquals(
            "4 pyro channels fire at once (~43 A), over the 30 A fault trip," +
                " so some may not fire. Stagger deployment triggers." +
                " Never stagger an air start: light no more than two igniters at once.",
            decodeOk("""{"pfo":4}""").pyroOverlapAdvisoryText,
        )
        // Two is inside the trip's cover: nothing to say even if it arrives.
        assertNull(decodeOk("""{"pfo":2}""").pyroOverlapAdvisoryText)
        // The two advisories are independent.
        val both = decodeOk("""{"pft":1,"pfa":31.0,"pfo":3}""")
        assertNotNull(both.pyroFaultAdvisoryText)
        assertNotNull(both.pyroOverlapAdvisoryText)
    }

    // ── #412: the LoRa daughterboard's identity and the OC's verdict ──────
    // Both were console-only, so from the phone a radio-dead rocket looked
    // exactly like a quiet one. iOS twin: TelemetryDataModemTests.

    @Test
    fun `modem keys decode`() {
        val t = decodeOk("""{"mst":1,"mfw":"8f73e281-v8+20260909-1835"}""")
        assertEquals(1, t.modemState)
        assertEquals("8f73e281-v8+20260909-1835", t.modemFirmware)
    }

    @Test
    fun `a board with no daughterboard says nothing at all`() {
        // The OC omits both keys rather than sending a zero, so null must mean
        // "not applicable" and must NOT produce an advisory line.
        val t = decodeOk("""{"soc":85.0}""")
        assertNull(t.modemState)
        assertNull(t.modemFirmware)
        assertNull(t.modemAdvisoryText)
    }

    @Test
    fun `a healthy modem is silent`() {
        assertNull(decodeOk("""{"mst":1}""").modemAdvisoryText)
    }

    @Test
    fun `the two faults are told apart`() {
        // They are separate because the fix differs: 3 is a reflash of the
        // daughterboard, 2 is a cable, a rail or a dead board.
        assertEquals(
            "Radio daughterboard not answering — no LoRa",
            decodeOk("""{"mst":2}""").modemAdvisoryText,
        )
        assertEquals(
            "Radio daughterboard firmware mismatch — no LoRa",
            decodeOk("""{"mst":3}""").modemAdvisoryText,
        )
    }

    @Test
    fun `mst as a float, the flexInt tolerance every integer key has`() {
        assertEquals(
            "Radio daughterboard firmware mismatch — no LoRa",
            decodeOk("""{"mst":3.0}""").modemAdvisoryText,
        )
    }

    @Test
    fun `an unknown state code stays silent rather than inventing a fault`() {
        assertNull(decodeOk("""{"mst":9}""").modemAdvisoryText)
    }

    @Test
    fun `a state with no firmware string still decodes`() {
        // The modem can be absent, in which case it never identified itself
        // and the OC omits mfw while still reporting mst.
        val t = decodeOk("""{"mst":2}""")
        assertEquals(2, t.modemState)
        assertNull(t.modemFirmware)
        assertEquals("Radio daughterboard not answering — no LoRa", t.modemAdvisoryText)
    }

    // ── #1071: no fix is not the null island ────────────────────────────

    @Test
    fun `coordinatesDisplay says N A when there is no fix`() {
        // Null is the NORMAL state here, not an error: the emitters skip
        // lat/lon entirely when the value is NaN, and every source sets NaN
        // with no fix. The dashboard used to format this with `?: 0.0`, which
        // printed 0.000000, 0.000000 — a point in the Gulf of Guinea — in the
        // same six-decimal monospace a real position uses.
        val t = assertNotNull(TelemetryData.decode("""{"st":"READY"}"""))
        assertEquals("N/A", t.coordinatesDisplay)
    }

    @Test
    fun `coordinatesDisplay needs BOTH halves before it prints a position`() {
        val latOnly = assertNotNull(TelemetryData.decode("""{"st":"READY","lat":37.5}"""))
        assertEquals("N/A", latOnly.coordinatesDisplay)
        val lonOnly = assertNotNull(TelemetryData.decode("""{"st":"READY","lon":-122.3}"""))
        assertEquals("N/A", lonOnly.coordinatesDisplay)
    }

    @Test
    fun `a real fix prints six decimals, matching iOS`() {
        val t = assertNotNull(
            TelemetryData.decode("""{"st":"READY","lat":37.421998,"lon":-122.084}"""),
        )
        assertEquals("37.421998, -122.084000", t.coordinatesDisplay)
    }

    @Test
    fun `a genuine zero coordinate is still rendered, not swallowed`() {
        // The fix is about ABSENCE, not about the value zero. A rocket
        // genuinely at 0,0 must still read as a position — otherwise this
        // trades one wrong answer for another.
        val t = assertNotNull(TelemetryData.decode("""{"st":"READY","lat":0.0,"lon":0.0}"""))
        assertEquals("0.000000, 0.000000", t.coordinatesDisplay)
    }

    /** #714: the flight-pack keys, and the one line the dashboards draw from them. */
    @Test
    fun flightPack_decodesAndRendersOneLine() {
        val t = assertNotNull(TelemetryData.decode("""{"bvol":4.02,"pvol":8.31,"pc1":4.17,"pc2":4.14}"""))
        assertEquals(8.31f, t.packVoltage)
        assertEquals(4.17f, t.packCell1)
        assertEquals("Flight pack 8.31 V · cells 4.17 / 4.14 V", t.packDisplay)
        // Cells more than 0.10 V apart earn a note; the row is never recoloured.
        val off = assertNotNull(TelemetryData.decode("""{"pvol":7.90,"pc1":4.15,"pc2":3.75}"""))
        assertEquals("Flight pack 7.90 V · cells 4.15 / 3.75 V · differ by 0.40 V", off.packDisplay)
        // A pack whose mid tap could not be read as a cell: the pack alone.
        assertEquals("Flight pack 8.31 V", assertNotNull(TelemetryData.decode("""{"pvol":8.31}""")).packDisplay)
        // No pack on the jack (the firmware omits the keys): nothing to draw.
        assertNull(assertNotNull(TelemetryData.decode("""{"bvol":4.02}""")).packDisplay)
    }

    /**
     * #552: GNSS horizontal accuracy, the field that says when to distrust a
     * velocity derived by differencing successive fixes.
     */
    @Test
    fun gnssHorizontalAccuracy_decodesAndDistinguishesAbsentFromGood() {
        assertEquals(29, assertNotNull(TelemetryData.decode("""{"nsat":4,"hacc":29}""")).gnssHAccM)
        assertEquals(0, assertNotNull(TelemetryData.decode("""{"nsat":19,"hacc":0}""")).gnssHAccM)
        // Absent is NOT zero. The firmware omits the key when the receiver has
        // no equivalent, and a consumer reading that as 0 m would treat the
        // least trustworthy fixes as the most trustworthy ones.
        assertNull(assertNotNull(TelemetryData.decode("""{"nsat":19}""")).gnssHAccM)
    }

    // ---- What the receiver tracks before its first fix ("gt") ----

    /**
     * "nsat" is the satellites IN THE FIX: 0 until the first one. "gt" is what
     * the receiver tracks meanwhile, packed: the satellites in the low byte,
     * the strongest signal (dB-Hz) in the high byte. The frame is the
     * 2026-12-12 one: a PX100 on a new antenna, seven satellites tracked, the
     * strongest at 42 dB-Hz, none in a fix, and "0 sats" on the dashboard.
     * iOS twin: testTrackedSatellitesDecodeFromThePackedWord.
     */
    @Test
    fun trackedSatellites_decodeFromThePackedWord() {
        val t = decodeOk("""{"nsat":0,"gt":10759}""")
        assertEquals(10759, t.gnssTrack)
        assertEquals(TelemetryData.GnssTracking(sats = 7, strongestDbHz = 42), t.gnssTracking)
        assertEquals("0 in the fix, 7 tracked, strongest 42 dB-Hz", t.gnssTrackingLine)
        assertEquals("0 in the fix, 7 tracked, strongest 42 dB-Hz", t.satsNoFixText)
        assertEquals(0, t.numSats, "the count of satellites in the fix is still the fix's")
    }

    /**
     * Without "gt" (a fix, older firmware, a base-station link, a receiver
     * whose driver gives no count) nothing changes: the count alone.
     */
    @Test
    fun trackedSatellites_withoutTheKeyTheCountShowsAlone() {
        val noFix = decodeOk("""{"nsat":0}""")
        assertNull(noFix.gnssTrack)
        assertNull(noFix.gnssTracking)
        assertNull(noFix.gnssTrackingLine)
        assertEquals("0 sats", noFix.satsNoFixText)
        val fix = decodeOk("""{"nsat":14,"lat":34.1,"lon":-117.1}""")
        assertNull(fix.gnssTrackingLine)
        assertEquals("14 sats", fix.satsNoFixText)
        assertNull(TelemetryData().gnssTrackingLine)
    }

    /**
     * A receiver that hears nothing says so: a count of 0 is an answer, and
     * there is no strongest signal to name.
     */
    @Test
    fun trackedSatellites_trackingNothingIsACountNotAnAbsence() {
        val t = decodeOk("""{"nsat":0,"gt":0}""")
        assertEquals(TelemetryData.GnssTracking(sats = 0, strongestDbHz = 0), t.gnssTracking)
        assertEquals("0 in the fix, 0 tracked", t.gnssTrackingLine)
        assertEquals("0 in the fix, 0 tracked", t.satsNoFixText)
    }

    /** The count beside it is the frame's own "nsat"; the words do not change with the numbers. */
    @Test
    fun trackedSatellites_theLineCarriesTheFramesOwnCount() {
        assertEquals(
            "3 in the fix, 9 tracked, strongest 40 dB-Hz",
            decodeOk("""{"nsat":3,"gt":10249}""").gnssTrackingLine,
        )
        assertEquals(
            "0 in the fix, 1 tracked, strongest 30 dB-Hz",
            decodeOk("""{"nsat":0,"gt":7681}""").gnssTrackingLine,
        )
        // both bytes at their limits (254 satellites, 255 dB-Hz)
        assertEquals(
            "0 in the fix, 254 tracked, strongest 255 dB-Hz",
            decodeOk("""{"nsat":0,"gt":65534}""").gnssTrackingLine,
        )
    }

    /**
     * A low byte of 255 is the firmware's "no count", which it never sends; a
     * value outside 16 bits is not the word. Both read as absent, and the
     * frame still decodes.
     */
    @Test
    fun trackedSatellites_aWordThatIsNotACountReadsAsAbsent() {
        for (gt in listOf("65535", "10495", "255", "-1", "65536", "1000000", "\"x\"", "null")) {
            val t = decodeOk("""{"nsat":5,"gt":$gt}""")
            assertNull(t.gnssTracking, "gt $gt")
            assertNull(t.gnssTrackingLine, "gt $gt")
            assertEquals("5 sats", t.satsNoFixText, "gt $gt")
            assertEquals(5, t.numSats, "gt $gt: the rest of the frame is kept")
        }
    }

    /**
     * One field sent as a float or a string must not cost the frame (#293):
     * "gt" reads through the same tolerant path as every integer key.
     */
    @Test
    fun trackedSatellites_theWordToleratesAFloatOrAString() {
        for (gt in listOf("10759", "10759.0", "\"10759\"")) {
            val t = decodeOk("""{"nsat":0,"gt":$gt}""")
            assertEquals(TelemetryData.GnssTracking(sats = 7, strongestDbHz = 42), t.gnssTracking, "gt $gt")
        }
    }

    /**
     * #552: and it is NOT substitutable by satellite count, which is the whole
     * reason the field had to be added. These are the real 2026-08-29 flights:
     * Rolly Polly 54 mm was healthy at 5 satellites, Rolly Polly V was not at 4
     * with 29 m accuracy. No satellite threshold separates those two.
     */
    @Test
    fun satelliteCountAloneCannotSeparateTheHealthyFlightFromTheBadOne() {
        val healthy = assertNotNull(TelemetryData.decode("""{"nsat":5,"hacc":1}"""))
        val bad = assertNotNull(TelemetryData.decode("""{"nsat":4,"hacc":29}"""))
        assertEquals(1, healthy.numSats - bad.numSats, "the counts are one apart")
        assertTrue(
            bad.gnssHAccM!! > healthy.gnssHAccM!! * 10,
            "but the accuracies differ more than tenfold - that is the separation",
        )
    }
}

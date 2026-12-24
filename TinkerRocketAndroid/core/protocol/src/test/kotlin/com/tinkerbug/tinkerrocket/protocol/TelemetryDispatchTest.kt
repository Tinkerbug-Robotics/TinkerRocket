package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertIs
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * Telemetry-characteristic demux: the `"type"` ladder from iOS
 * BLEDevice.parseTelemetryData, the #253 config sentinel matrix, and the
 * config / config_pyro merge that keeps the two half-messages from
 * clobbering each other.
 */
class TelemetryDispatchTest {

    // ── ladder routing ────────────────────────────────────────────────────

    @Test
    fun `absent type decodes as plain telemetry`() {
        // Port of the PowerStateGate protocol surface: fs bit 0x10 is
        // pwr_pin_on and a first frame must decode (the session's
        // hasReceivedTelemetry gate hangs off exactly this succeeding).
        val msg = TelemetryDispatch.parse("""{"st":"READY","fs":16}""")
        val t = assertIs<TelemetryCharMessage.Telemetry>(msg)
        assertEquals("READY", t.data.state)
        assertTrue(t.data.pwrPinOn)
    }

    @Test
    fun `relayed frame decodes with source rocket id`() {
        val msg = TelemetryDispatch.parse("""{"rid":7,"run":"Atlas","st":"READY","fs":16}""")
        val t = assertIs<TelemetryCharMessage.Telemetry>(msg)
        assertEquals(7, t.data.sourceRocketId)
        assertEquals("Atlas", t.data.sourceUnitName)
    }

    @Test
    fun `unrecognized type falls through to telemetry decode - pinned iOS oddity`() {
        // iOS checks only the known type strings; anything else hits the
        // telemetry decoder, which ignores unknown keys — so this IS a
        // telemetry frame on iOS, not a dropped one.
        val msg = TelemetryDispatch.parse("""{"type":"bogus","st":"READY"}""")
        val t = assertIs<TelemetryCharMessage.Telemetry>(msg)
        assertEquals("READY", t.data.state)
    }

    @Test
    fun `non-string type falls through to telemetry decode`() {
        val msg = TelemetryDispatch.parse("""{"type":7,"st":"READY"}""")
        assertIs<TelemetryCharMessage.Telemetry>(msg)
    }

    @Test
    fun `garbage and non-object frames are Unknown`() {
        assertEquals(
            TelemetryCharMessage.Unknown(type = null),
            TelemetryDispatch.parse("not json"),
        )
        assertEquals(
            TelemetryCharMessage.Unknown(type = null),
            TelemetryDispatch.parse("[1,2,3]"),
        )
        // Strict-field mismatch fails the whole telemetry frame (see
        // TelemetryData) — the unrecognized type string is surfaced.
        assertEquals(
            TelemetryCharMessage.Unknown(type = "bogus"),
            TelemetryDispatch.parse("""{"type":"bogus","vol":"garbage"}"""),
        )
    }

    @Test
    fun `each readback type routes to its variant`() {
        assertIs<TelemetryCharMessage.Config>(TelemetryDispatch.parse("""{"type":"config"}"""))
        assertIs<TelemetryCharMessage.ConfigPyro>(
            TelemetryDispatch.parse("""{"type":"config_pyro"}"""),
        )
        assertIs<TelemetryCharMessage.ConfigPyroLim>(
            TelemetryDispatch.parse("""{"type":"config_pyro_lim"}"""),
        )
        assertIs<TelemetryCharMessage.ConfigIdentity>(
            TelemetryDispatch.parse("""{"type":"config_identity"}"""),
        )
        assertIs<TelemetryCharMessage.FcIdentity>(
            TelemetryDispatch.parse("""{"type":"fc_identity"}"""),
        )
        assertIs<TelemetryCharMessage.ImuOrient>(
            TelemetryDispatch.parse("""{"type":"imu_orient"}"""),
        )
        assertIs<TelemetryCharMessage.GuidTarget>(
            TelemetryDispatch.parse("""{"type":"guid_target","seq":1}"""),
        )
    }

    @Test
    fun `bytes entry point matches string entry point`() {
        val text = """{"type":"config_identity","uid":"a1b2c3d4"}"""
        assertEquals(TelemetryDispatch.parse(text), TelemetryDispatch.parse(text.encodeToByteArray()))
    }

    // ── config readback ───────────────────────────────────────────────────

    private fun config(json: String, previous: RocketConfig? = null): RocketConfig {
        val msg = assertIs<TelemetryCharMessage.Config>(TelemetryDispatch.parse(json))
        return msg.msg.applyTo(previous)
    }

    @Test
    fun `config full short-key set decodes field-for-field`() {
        val cfg = config(
            """
            {"type":"config","sb1":12,"shz":300,"smn":1100,"smx":1900,
             "kp":0.1,"ki":0.01,"kd":0.002,"pmn":-8.0,"pmx":8.0,
             "sen":false,"gs":false,"ac":true,"rdly":250,"rmspd":28.0,
             "rcap":45.0,"kpang":1.5,"iwind":30.0,"ge":true,"camt":1,
             "irate":1920,"lf":915.5,"lsf":8,"lbw":250.0,"lcr":5,"lpw":-3,
             "lhd":true,"lhdw":400,"ltxd":true}
            """.trimIndent(),
        )
        assertEquals(12, cfg.servoBias1)
        assertEquals(300, cfg.servoHz)
        assertEquals(1100, cfg.servoMinUs)
        assertEquals(1900, cfg.servoMaxUs)
        assertEquals(0.1f, cfg.pidKp)
        assertEquals(0.01f, cfg.pidKi)
        assertEquals(0.002f, cfg.pidKd)
        assertEquals(-8.0f, cfg.pidMinCmd)
        assertEquals(8.0f, cfg.pidMaxCmd)
        assertFalse(cfg.servoEnabled)
        assertFalse(cfg.gainScheduleEnabled)
        assertTrue(cfg.useAngleControl)
        assertEquals(250, cfg.rollDelayMs)
        assertEquals(28.0f, cfg.rollMinSpeedMps)
        assertEquals(45.0f, cfg.rateCapDps)
        assertEquals(1.5f, cfg.kpAngle)
        assertEquals(30.0f, cfg.integralSepThreshold)
        assertTrue(cfg.flightStabilizationEnabled)
        assertEquals(1, cfg.cameraType)
        assertEquals(1920, cfg.imuRateHz)
        assertEquals(915.5f, cfg.loraFreqMHz)
        assertEquals(8, cfg.loraSF)
        assertEquals(250.0f, cfg.loraBwKHz)
        assertEquals(5, cfg.loraCR)
        assertEquals(-3, cfg.loraTxPower)
        assertEquals(true, cfg.loraHopDisabled)
        assertEquals(400, cfg.loraHopDwell)
        assertEquals(true, cfg.loraTxDisabled)
    }

    @Test
    fun `config ltxd absent stays null, never false`() {
        // The three states are distinct and the app leans on it: true =
        // muted, false = on the air, null = firmware predates "LoRa off".
        // Collapsing null to false would make the dashboard advisory and the
        // settings switch claim a radio state the rocket never reported.
        assertNull(config("""{"type":"config","sb1":1}""").loraTxDisabled)
        assertEquals(false, config("""{"type":"config","ltxd":false}""").loraTxDisabled)
        assertEquals(true, config("""{"type":"config","ltxd":true}""").loraTxDisabled)
    }

    @Test
    fun `config lts decodes, and absent stays null`() {
        // #1676 item 7: null = the base station's firmware predates transmit
        // slots, and the app must never send it cmd 82. Only a reported
        // true/false enables the switch.
        assertNull(config("""{"type":"config","lhd":false,"lhdw":400}""").loraTxSlots)
        assertEquals(true, config("""{"type":"config","lhd":false,"lhdw":400,"lts":true}""").loraTxSlots)
        assertEquals(false, config("""{"type":"config","lhd":false,"lhdw":400,"lts":false}""").loraTxSlots)
    }

    @Test
    fun `config absent keys fall back to defaults not previous values`() {
        // iOS rebuilds from RocketConfig() — a previous non-pyro edit does
        // NOT survive a readback that omits the key.
        val previous = RocketConfig(servoHz = 100, rateCapDps = 99f)
        val cfg = config("""{"type":"config","sb1":5}""", previous)
        assertEquals(5, cfg.servoBias1)
        assertEquals(333, cfg.servoHz)      // default, not 100
        assertEquals(60f, cfg.rateCapDps)   // default, not 99
    }

    @Test
    fun `config sentinel matrix - rcap and kpang gate on greater than zero`() {
        // #253: <= 0 means "firmware default, keep local value".
        assertEquals(60f, config("""{"type":"config","rcap":0}""").rateCapDps)
        assertEquals(60f, config("""{"type":"config","rcap":-1.0}""").rateCapDps)
        assertEquals(0.5f, config("""{"type":"config","rcap":0.5}""").rateCapDps)
        assertEquals(45f, config("""{"type":"config","rcap":45.0}""").rateCapDps)
        assertEquals(2.0f, config("""{"type":"config","kpang":0}""").kpAngle)
        assertEquals(2.0f, config("""{"type":"config","kpang":-3.5}""").kpAngle)
        assertEquals(0.25f, config("""{"type":"config","kpang":0.25}""").kpAngle)
    }

    @Test
    fun `config sentinel matrix - iwind gates on greater or equal zero`() {
        // 0 is a VALID value for iwind (disables integral separation) —
        // only negatives are the sentinel.
        assertEquals(200f, config("""{"type":"config","iwind":-1}""").integralSepThreshold)
        assertEquals(0f, config("""{"type":"config","iwind":0}""").integralSepThreshold)
        assertEquals(25f, config("""{"type":"config","iwind":25.0}""").integralSepThreshold)
    }

    @Test
    fun `config irate lands only when it fits u16`() {
        assertEquals(3840, config("""{"type":"config","irate":3840}""").imuRateHz)
        assertNull(config("""{"type":"config","irate":70000}""").imuRateHz)
        assertNull(config("""{"type":"config","irate":-1}""").imuRateHz)
        assertNull(config("""{"type":"config"}""").imuRateHz)
    }

    @Test
    fun `config irmax lands only when it fits u16`() {
        // #1485: the fastest IMU rate the rocket flies. Absent on firmware
        // from before the 8k rates, which the settings screen reads as 3840.
        assertEquals(7680, config("""{"type":"config","irmax":7680}""").imuRateMaxHz)
        assertEquals(3840, config("""{"type":"config","irmax":3840}""").imuRateMaxHz)
        assertNull(config("""{"type":"config","irmax":70000}""").imuRateMaxHz)
        assertNull(config("""{"type":"config"}""").imuRateMaxHz)
        // "8k Dynamic" reads back as its sentinel.
        assertEquals(1, config("""{"type":"config","irate":1}""").imuRateHz)
    }

    @Test
    fun `config glog lands only for the two settings`() {
        // The GNSS log setting (cmd 79): 0 detailed, 1 reduced. Absent on
        // firmware that has no such setting, which the settings screen reads
        // as "this rocket can't change it".
        assertEquals(0, config("""{"type":"config","glog":0}""").gnssLogSetting)
        assertEquals(1, config("""{"type":"config","glog":1}""").gnssLogSetting)
        assertNull(config("""{"type":"config","glog":2}""").gnssLogSetting)
        assertNull(config("""{"type":"config","glog":-1}""").gnssLogSetting)
        assertNull(config("""{"type":"config"}""").gnssLogSetting)
    }

    @Test
    fun `config antenna offset lands only whole and in range`() {
        // The GNSS antenna offset (cmd 81): "antk" 0/1 and "antx"/"anty"/
        // "antz" in mm, each within -2000..2000. All four absent on firmware
        // that has no such setting, which the settings screen reads as "this
        // rocket can't change it"; anything partial or refused reads the same.
        assertEquals(
            AntennaOffset(true, 312, -25, 4),
            config("""{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4}""").antennaOffset,
        )
        assertEquals(
            AntennaOffset.UNKNOWN,
            config("""{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}""").antennaOffset,
        )
        assertEquals(
            AntennaOffset(true, -2000, 2000, 0),
            config("""{"type":"config","antk":1,"antx":-2000,"anty":2000,"antz":0}""").antennaOffset,
        )
        // Lenient numbers (flexInt/nsInt): an integral double still lands.
        assertEquals(
            AntennaOffset(true, 10, 0, 0),
            config("""{"type":"config","antk":1,"antx":10.0,"anty":0,"antz":0}""").antennaOffset,
        )
        // Unknown carries zeros whatever came with it.
        assertEquals(
            AntennaOffset.UNKNOWN,
            config("""{"type":"config","antk":0,"antx":5,"anty":6,"antz":7}""").antennaOffset,
        )
        assertNull(config("""{"type":"config"}""").antennaOffset)
        assertNull(config("""{"type":"config","glog":0}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":1,"antx":312,"anty":-25}""").antennaOffset)
        assertNull(config("""{"type":"config","antx":312,"anty":-25,"antz":4}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":2,"antx":0,"anty":0,"antz":0}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":-1,"antx":0,"anty":0,"antz":0}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":1,"antx":2001,"anty":0,"antz":0}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":1,"antx":0,"anty":0,"antz":-2001}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":1,"antx":"12","anty":0,"antz":0}""").antennaOffset)
        assertNull(config("""{"type":"config","antk":1,"antx":1.5,"anty":0,"antz":0}""").antennaOffset)
    }

    @Test
    fun `config roll control and gain schedule say whose they are`() {
        // #1708: "sensrc" / "gssrc": "fc" when "sen" / "gs" are the flight
        // computer's own, "oc" for the out computer's copy of the last cmd 14
        // / cmd 22 it relayed. Only "fc" counts; absent is an out computer
        // that predates the keys.
        val both = config("""{"type":"config","sen":false,"sensrc":"fc","gs":true,"gssrc":"oc"}""")
        assertFalse(both.servoEnabled)
        assertTrue(both.servoEnabledFromFlightComputer)
        assertTrue(both.gainScheduleEnabled)
        assertFalse(both.gainScheduleFromFlightComputer)

        val absent = config("""{"type":"config","sen":false,"gs":false}""")
        assertFalse(absent.servoEnabledFromFlightComputer)
        assertFalse(absent.gainScheduleFromFlightComputer)

        assertFalse(config("""{"type":"config","sen":true,"sensrc":"FC"}""").servoEnabledFromFlightComputer)
        assertFalse(config("""{"type":"config","gs":true,"gssrc":1}""").gainScheduleFromFlightComputer)
        // A fresh readback says it again: the source never carries over.
        assertFalse(config("""{"type":"config","sen":true}""", previous = both).servoEnabledFromFlightComputer)
    }

    @Test
    fun `config antenna offset says whose report it is`() {
        // "antsrc": "fc" when the four keys are the flight computer's own
        // report, "oc" when they are the out computer's copy of the last
        // cmd 81 it relayed (the rail off, or a flight computer too old to
        // report it). Only "fc" counts; absent is an out computer that
        // predates the key, which can only hold its copy.
        val fc = config("""{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4,"antsrc":"fc"}""")
        assertEquals(AntennaOffset(true, 312, -25, 4), fc.antennaOffset)
        assertTrue(fc.antennaOffsetFromFlightComputer)

        val oc = config("""{"type":"config","antk":1,"antx":312,"anty":-25,"antz":4,"antsrc":"oc"}""")
        assertEquals(AntennaOffset(true, 312, -25, 4), oc.antennaOffset)
        assertFalse(oc.antennaOffsetFromFlightComputer)

        val absent = config("""{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}""")
        assertEquals(AntennaOffset.UNKNOWN, absent.antennaOffset)
        assertFalse(absent.antennaOffsetFromFlightComputer)

        assertFalse(config("""{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":"FC"}""")
            .antennaOffsetFromFlightComputer)
        assertFalse(config("""{"type":"config","antk":0,"antx":0,"anty":0,"antz":0,"antsrc":1}""")
            .antennaOffsetFromFlightComputer)
        // No offset, nothing to vouch for.
        val none = config("""{"type":"config","antsrc":"fc"}""")
        assertNull(none.antennaOffset)
        assertFalse(none.antennaOffsetFromFlightComputer)
        // A fresh readback says it again: the source never carries over.
        assertFalse(config("""{"type":"config","antk":0,"antx":0,"anty":0,"antz":0}""", previous = fc)
            .antennaOffsetFromFlightComputer)
    }

    @Test
    fun `antenna offset typed millimeters`() {
        assertEquals(312, AntennaOffset.parseMm("312"))
        assertEquals(-25, AntennaOffset.parseMm("-25"))
        assertEquals(4, AntennaOffset.parseMm(" 4 "))
        assertEquals(2000, AntennaOffset.parseMm("2000"))
        assertEquals(-2000, AntennaOffset.parseMm("-2000"))
        assertNull(AntennaOffset.parseMm("2001"))
        assertNull(AntennaOffset.parseMm("-2001"))
        assertNull(AntennaOffset.parseMm("12.5"))
        assertNull(AntennaOffset.parseMm(""))
        assertNull(AntennaOffset.parseMm("abc"))
        assertNull(AntennaOffset.parseMm("99999999999999999999"))
        assertEquals("X 312, Y -25, Z 4 mm", AntennaOffset(true, 312, -25, 4).label)
        assertEquals("Unknown", AntennaOffset.UNKNOWN.label)
        assertEquals(AntennaOffset.UNKNOWN, AntennaOffset.of(false, 1, 2, 3))
    }

    @Test
    fun `config absent lora keys read as null`() {
        val cfg = config("""{"type":"config","sb1":1}""")
        assertNull(cfg.loraFreqMHz)
        assertNull(cfg.loraSF)
        assertNull(cfg.loraHopDisabled)   // #106: device doesn't report it
        assertNull(cfg.loraHopDwell)      // #150: pre-#150 firmware
    }

    @Test
    fun `config resets imuOrientSetting - it only arrives on imu_orient`() {
        val previous = RocketConfig(imuOrientSetting = 0xFF)
        assertNull(config("""{"type":"config"}""", previous).imuOrientSetting)
    }

    @Test
    fun `config preserves pyro fields from previous config`() {
        val previous = RocketConfig(
            pyro2Enabled = true,
            pyro2TriggerMode = 3,
            pyro2TriggerValue = 42.5f,
            pyro4Enabled = true,
        )
        val cfg = config("""{"type":"config","sb1":9}""", previous)
        assertEquals(9, cfg.servoBias1)
        assertTrue(cfg.pyro2Enabled)
        assertEquals(3, cfg.pyro2TriggerMode)
        assertEquals(42.5f, cfg.pyro2TriggerValue)
        assertTrue(cfg.pyro4Enabled)
        assertFalse(cfg.pyro1Enabled)
        assertEquals(1.0f, cfg.pyro1TriggerValue)   // channel-1 default
    }

    @Test
    fun `config int fields tolerate integral floats and reject fractional`() {
        // JSONSerialization `as? Int` bridging: 300.0 casts, 300.5 doesn't
        // (falls back to the default).
        assertEquals(300, config("""{"type":"config","shz":300.0}""").servoHz)
        assertEquals(333, config("""{"type":"config","shz":300.5}""").servoHz)
        // Strings never bridge to Int.
        assertEquals(333, config("""{"type":"config","shz":"300"}""").servoHz)
    }

    @Test
    fun `config float fields accept int and numeric string like iOS parseFloat`() {
        assertEquals(45f, config("""{"type":"config","rcap":45}""").rateCapDps)
        assertEquals(45.5f, config("""{"type":"config","rcap":"45.5"}""").rateCapDps)
        // Garbage string → nil → default.
        assertEquals(60f, config("""{"type":"config","rcap":"x"}""").rateCapDps)
    }

    // ── config_pyro readback ──────────────────────────────────────────────

    private fun pyro(json: String, previous: RocketConfig?): RocketConfig {
        val msg = assertIs<TelemetryCharMessage.ConfigPyro>(TelemetryDispatch.parse(json))
        return msg.msg.applyTo(previous)
    }

    @Test
    fun `config_pyro merge preserves the non-pyro side`() {
        val previous = RocketConfig(
            servoHz = 250,
            rateCapDps = 45f,
            loraFreqMHz = 915.5f,
            imuOrientSetting = 4,
        )
        val cfg = pyro(
            """{"type":"config_pyro","p1e":true,"p1m":1,"p1v":150.0,"p3e":true,"p3m":2,"p3v":0.5}""",
            previous,
        )
        // Non-pyro fields untouched.
        assertEquals(250, cfg.servoHz)
        assertEquals(45f, cfg.rateCapDps)
        assertEquals(915.5f, cfg.loraFreqMHz)
        assertEquals(4, cfg.imuOrientSetting)
        // Present pyro keys applied.
        assertTrue(cfg.pyro1Enabled)
        assertEquals(1, cfg.pyro1TriggerMode)
        assertEquals(150.0f, cfg.pyro1TriggerValue)
        assertTrue(cfg.pyro3Enabled)
        assertEquals(2, cfg.pyro3TriggerMode)
        assertEquals(0.5f, cfg.pyro3TriggerValue)
        // Absent pyro keys keep previous values (here: defaults).
        assertFalse(cfg.pyro2Enabled)
        assertEquals(100.0f, cfg.pyro2TriggerValue)
    }

    @Test
    fun `config_pyro without previous config starts from defaults`() {
        val cfg = pyro("""{"type":"config_pyro","p2e":true}""", previous = null)
        assertTrue(cfg.pyro2Enabled)
        assertEquals(333, cfg.servoHz)
        assertEquals(1.0f, cfg.pyro1TriggerValue)
    }

    @Test
    fun `config_pyro carries its source and the FC stored flag`() {
        // #1231: FC-sourced, and the FC is reporting its never-configured
        // default — "fnv" only means something on that branch.
        var cfg = pyro(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":1.0,"src":"fc","fnv":false}""",
            previous = null,
        )
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroSource)
        assertEquals(false, cfg.pyroStoredOnFlightComputer)
        assertTrue(cfg.pyroIsFlightComputerSourced)

        // A `config` rebuild carries provenance over with the pyro fields.
        cfg = config("""{"type":"config","shz":333}""", cfg)
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroSource)
        assertEquals(false, cfg.pyroStoredOnFlightComputer)

        // The OC's own cache: fnv is ignored there.
        cfg = pyro("""{"type":"config_pyro","p1e":true,"src":"oc","fnv":true}""", cfg)
        assertEquals(PyroConfigSource.OUT_COMPUTER_CACHE, cfg.pyroSource)
        assertNull(cfg.pyroStoredOnFlightComputer)

        // An out computer that predates the key.
        cfg = pyro("""{"type":"config_pyro","p1e":true}""", cfg)
        assertEquals(PyroConfigSource.UNKNOWN, cfg.pyroSource)
        assertNull(cfg.pyroStoredOnFlightComputer)
        assertEquals(PyroConfigSource.UNKNOWN, PyroConfigSource.fromWire("bogus"))
    }

    // ── #1472 camera-type provenance ──────────────────────────────────────

    @Test
    fun `the config frame's camt carries no provenance`() {
        val cfg = config("""{"type":"config","camt":2}""", previous = null)
        assertEquals(2, cfg.cameraType)
        assertEquals(CameraTypeSource.CONFIG_FRAME, cfg.cameraSource)
        assertFalse(cfg.cameraIsFlightComputerSourced)
        assertTrue("Camera" in cfg.unreportedGroups)
    }

    @Test
    fun `config_pyro sets the camera type with its own source`() {
        var cfg = config("""{"type":"config","camt":2}""", previous = null)
        cfg = pyro(
            """{"type":"config_pyro","p1e":true,"src":"fc","fnv":true,"camt":1,"camsrc":"fc","camfnv":true}""",
            cfg,
        )
        assertEquals(1, cfg.cameraType)
        assertEquals(CameraTypeSource.FLIGHT_COMPUTER, cfg.cameraSource)
        assertTrue(cfg.cameraIsFlightComputerSourced)
        assertFalse("Camera" in cfg.unreportedGroups)

        cfg = pyro("""{"type":"config_pyro","p1e":true,"camt":2,"camsrc":"oc"}""", cfg)
        assertEquals(2, cfg.cameraType)
        assertEquals(CameraTypeSource.OUT_COMPUTER_CACHE, cfg.cameraSource)
        assertTrue("Camera" in cfg.unreportedGroups)
    }

    @Test
    fun `a config rebuild keeps the camera type config_pyro vouched for`() {
        var cfg = config("""{"type":"config","camt":1}""", previous = null)
        cfg = pyro("""{"type":"config_pyro","camt":1,"camsrc":"fc"}""", cfg)
        // A re-sent `config` frame (cmd 20) whose camt disagrees must not
        // overwrite the sourced value, nor its source.
        cfg = config("""{"type":"config","camt":2}""", cfg)
        assertEquals(1, cfg.cameraType)
        assertEquals(CameraTypeSource.FLIGHT_COMPUTER, cfg.cameraSource)
    }

    @Test
    fun `an out computer that predates camsrc leaves the camera unverified`() {
        var cfg = config("""{"type":"config","camt":2}""", previous = null)
        cfg = pyro("""{"type":"config_pyro","p1e":true,"src":"fc","fnv":true}""", cfg)
        assertEquals(2, cfg.cameraType)
        assertEquals(CameraTypeSource.CONFIG_FRAME, cfg.cameraSource)
        // A camt without a recognised source is ignored, not trusted.
        cfg = pyro("""{"type":"config_pyro","camt":1,"camsrc":"xx"}""", cfg)
        assertEquals(2, cfg.cameraType)
        assertEquals(CameraTypeSource.CONFIG_FRAME, cfg.cameraSource)
        assertNull(CameraTypeSource.fromWire(null))
    }

    @Test
    fun `a rocket with no camera claims nothing`() {
        // The mini has no camera: its config frame carries no camt.
        val cfg = config("""{"type":"config","shz":333}""", previous = null)
        assertNull(cfg.cameraSource)
        assertFalse("Camera" in cfg.unreportedGroups)
    }

    @Test
    fun `an unverified camera does not hold back the report groups`() {
        // configReportGroupsMissing is what the #915 re-adopt waits on.
        val cfg = RocketConfig(
            cameraSource = CameraTypeSource.CONFIG_FRAME,
            servoExtras = RocketServoExtras(0, 0, 0, -60f, 60f, listOf(0f, 90f, 180f, 270f), 0, 0),
            flightStabilizationExtras = RocketFlightStabilizationExtras(3f, 30f, 0.5f, 15f, 30f, 0, 0, 0f, 0f, 0f, 0f, 0f, 0),
            rollWaypoints = emptyList(),
        )
        assertFalse(cfg.configReportGroupsMissing)
        assertEquals(listOf("Camera"), cfg.unreportedGroups)
    }

    // ── flight stabilization tilt limits (config_tilt) ────────────────────────────────

    @Test
    fun `config_tilt carries both tilt limits`() {
        val msg = assertIs<TelemetryCharMessage.ConfigTilt>(
            TelemetryDispatch.parse("""{"type":"config_tilt","gtlb":15.0,"gtlc":20.0}"""),
        )
        assertEquals(FlightStabilizationTilt(boostDeg = 15f, coastDeg = 20f), msg.tilt)
    }

    @Test
    fun `config_tilt missing either key is malformed`() {
        for (frame in listOf(
            """{"type":"config_tilt","gtlb":15.0}""",
            """{"type":"config_tilt","gtlc":20.0}""",
        )) {
            assertNull(assertIs<TelemetryCharMessage.ConfigTilt>(TelemetryDispatch.parse(frame)).tilt, frame)
        }
    }

    @Test
    fun `config_guid parses with no tilt frame, and the tilt stays unreported`() {
        val msg = assertIs<TelemetryCharMessage.ConfigGuid>(
            TelemetryDispatch.parse(
                """{"type":"config_guid","gng":3.00,"gma":30.0,"gaf":0.50,"gmf":15.0,"gms":30.0,""" +
                    """"gcd":0,"gtm":0,"gte":0.0,"gtn":0.0,"gta":0.0,"gkp":0.00,"gkd":0.00,"glw":0}""",
            ),
        )
        assertEquals(3f, msg.extras?.navGain)
        // A rocket that sent only config_guid has no tilt to report, and the
        // tilt limits are not a group the #915 re-adopt waits on.
        val cfg = RocketConfig(
            servoExtras = RocketServoExtras(0, 0, 0, -60f, 60f, listOf(0f, 90f, 180f, 270f), 0, 0),
            flightStabilizationExtras = msg.extras,
            rollWaypoints = emptyList(),
        )
        assertNull(cfg.flightStabilizationTilt)
        assertFalse(cfg.configReportGroupsMissing)
    }

    @Test
    fun `a config rebuild keeps the reported tilt`() {
        val before = RocketConfig(flightStabilizationTilt = FlightStabilizationTilt(25f, 32.5f))
        val after = config("""{"type":"config","shz":333}""", previous = before)
        assertEquals(FlightStabilizationTilt(25f, 32.5f), after.flightStabilizationTilt)
    }

    // ── ascent channels' tilt lockouts (config_pyro "p<n>t") ─────────────

    @Test
    fun `config_pyro carries an ascent channel's tilt lockout`() {
        // The OC's frame for the golden config: p<n>t only for the ascent
        // channels (modes 2 and 3), whose delay then has 2 decimals.
        val cfg = pyro(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":2.5,"p2e":true,"p2m":1,"p2v":150.0,""" +
                """"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}""",
            previous = null,
        )
        assertEquals(3, cfg.pyro3TriggerMode)
        assertEquals(1.25f, cfg.pyro3TriggerValue)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(2, cfg.pyro4TriggerMode)
        assertEquals(0.75f, cfg.pyro4TriggerValue)
        assertEquals(15, cfg.pyro4MaxTiltDeg)
        // A recovery channel has none to report.
        assertNull(cfg.pyro1MaxTiltDeg)
        assertNull(cfg.pyro2MaxTiltDeg)
    }

    @Test
    fun `config_pyro without p_t keeps the tilt held, never 0`() {
        var cfg = pyro("""{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25}""", previous = null)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        // The channel switched to a recovery mode (no key), or an out
        // computer that predates the ascent modes: the value held stays.
        cfg = pyro("""{"type":"config_pyro","p3e":true,"p3m":0,"p3v":1.0}""", cfg)
        assertEquals(0, cfg.pyro3TriggerMode)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        // A reported 0 (a v5 flight computer's) is what the rocket holds.
        cfg = pyro("""{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":0}""", cfg)
        assertEquals(0, cfg.pyro3MaxTiltDeg)
        // A fractional or string value is not a tilt: the held one stays.
        cfg = pyro("""{"type":"config_pyro","p3t":30}""", cfg)
        cfg = pyro("""{"type":"config_pyro","p3t":30.5}""", cfg)
        cfg = pyro("""{"type":"config_pyro","p3t":"31"}""", cfg)
        assertEquals(30, cfg.pyro3MaxTiltDeg)
    }

    @Test
    fun `a config rebuild keeps the reported tilt lockouts`() {
        var cfg = pyro("""{"type":"config_pyro","p4e":true,"p4m":2,"p4v":0.75,"p4t":15}""", previous = null)
        cfg = config("""{"type":"config","shz":333}""", cfg)
        assertEquals(15, cfg.pyro4MaxTiltDeg)
        assertEquals(2, cfg.pyro4TriggerMode)
    }

    // ── ascent channels' other limits (config_pyro_lim) ──────────────────

    private fun pyroLim(json: String, previous: RocketConfig?): RocketConfig {
        val msg = assertIs<TelemetryCharMessage.ConfigPyroLim>(TelemetryDispatch.parse(json))
        return msg.msg.applyTo(previous)
    }

    @Test
    fun `config_pyro_lim is its own readback, never a telemetry frame`() {
        val frame = """{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"src":"fc"}"""
        val msg = assertIs<TelemetryCharMessage.ConfigPyroLim>(TelemetryDispatch.parse(frame))
        assertEquals(60L, msg.msg.p3te)
        assertEquals(15f, msg.msg.p3h)
        assertEquals(15f, msg.msg.p3c)
        assertEquals("fc", msg.msg.src)
        // The same bytes through the other entry point.
        assertEquals(msg, TelemetryDispatch.parse(frame.encodeToByteArray()))
    }

    @Test
    fun `config_pyro_lim carries the ascent channels' since-launch tilt and floors`() {
        // The golden config's two ascent channels: 3 staging, 4 air start.
        var cfg = pyro(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":2.5,"p2e":true,"p2m":1,"p2v":150.0,""" +
                """"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}""",
            previous = null,
        )
        // config_pyro alone: none reported yet.
        assertNull(cfg.pyroLimitsSource)
        assertEquals(listOf<Int?>(null, null, null, null),
            listOf(cfg.pyro1MaxTiltEverDeg, cfg.pyro2MaxTiltEverDeg, cfg.pyro3MaxTiltEverDeg, cfg.pyro4MaxTiltEverDeg))
        assertNull(cfg.pyro3MinHeightM)
        assertNull(cfg.pyro3MinClimbMps)

        cfg = pyroLim(
            """{"type":"config_pyro_lim","p3te":60,"p3h":152.4,"p3c":45.7,""" +
                """"p4te":45,"p4h":30.5,"p4c":20.0,"src":"fc"}""",
            cfg,
        )
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        assertEquals(60, cfg.pyro3MaxTiltEverDeg)
        assertEquals(152.4f, cfg.pyro3MinHeightM)
        assertEquals(45.7f, cfg.pyro3MinClimbMps)
        assertEquals(45, cfg.pyro4MaxTiltEverDeg)
        assertEquals(30.5f, cfg.pyro4MinHeightM)
        assertEquals(20f, cfg.pyro4MinClimbMps)
        // A recovery channel has none to report.
        assertNull(cfg.pyro1MaxTiltEverDeg)
        assertNull(cfg.pyro1MinHeightM)
        assertNull(cfg.pyro2MinClimbMps)
        // Nothing else moved: config_pyro's side stands.
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(15, cfg.pyro4MaxTiltDeg)
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroSource)
        assertEquals(1.25f, cfg.pyro3TriggerValue)
    }

    @Test
    fun `config_pyro does not clear the limits, and the next config_pyro_lim refreshes them`() {
        var cfg = pyroLim("""{"type":"config_pyro_lim","p3te":60,"p3h":15.0,"p3c":15.0,"src":"oc"}""", null)
        assertEquals(PyroConfigSource.OUT_COMPUTER_CACHE, cfg.pyroLimitsSource)
        // config_pyro (keys of its own only) leaves them; so does a config rebuild.
        cfg = pyro("""{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc"}""", cfg)
        cfg = config("""{"type":"config","shz":333}""", cfg)
        assertEquals(60, cfg.pyro3MaxTiltEverDeg)
        assertEquals(15f, cfg.pyro3MinHeightM)
        assertEquals(15f, cfg.pyro3MinClimbMps)
        assertEquals(PyroConfigSource.OUT_COMPUTER_CACHE, cfg.pyroLimitsSource)
        // The next frame refreshes what it carries; a key it lacks keeps the value held.
        cfg = pyroLim("""{"type":"config_pyro_lim","p3te":70,"p3h":20.5,"src":"fc"}""", cfg)
        assertEquals(70, cfg.pyro3MaxTiltEverDeg)
        assertEquals(20.5f, cfg.pyro3MinHeightM)
        assertEquals(15f, cfg.pyro3MinClimbMps)
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)
        // A fractional or string tilt is not a tilt: the held one stays.
        cfg = pyroLim("""{"type":"config_pyro_lim","p3te":70.5,"src":"fc"}""", cfg)
        assertEquals(70, cfg.pyro3MaxTiltEverDeg)
    }

    @Test
    fun `config_pyro_lim carries each ascent channel's delay until`() {
        var cfg = pyro(
            """{"type":"config_pyro","p1e":true,"p1m":0,"p1v":2.5,"p2e":true,"p2m":1,"p2v":150.0,""" +
                """"p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p4e":true,"p4m":2,"p4v":0.75,"p4t":15,""" +
                """"src":"fc","fnv":true}""",
            previous = null,
        )
        // config_pyro alone: none reported yet.
        assertEquals(
            listOf<Int?>(null, null, null, null),
            listOf(cfg.pyro1UntilTiltDeg, cfg.pyro2UntilTiltDeg, cfg.pyro3UntilTiltDeg, cfg.pyro4UntilTiltDeg),
        )
        assertNull(cfg.pyro3UntilMaxDelayS)

        // Channel 3 on (10 deg, up to 10 s), channel 4 off.
        val frame = """{"type":"config_pyro_lim","p3te":60,"p3h":152.4,"p3c":45.7,"p3ut":10,"p3um":10.00,""" +
            """"p4te":45,"p4h":30.5,"p4c":20.0,"p4ut":0,"p4um":0.00,"src":"fc"}"""
        val msg = assertIs<TelemetryCharMessage.ConfigPyroLim>(TelemetryDispatch.parse(frame))
        assertEquals(10L, msg.msg.p3ut)
        assertEquals(10f, msg.msg.p3um)
        assertEquals(0L, msg.msg.p4ut)
        assertNull(msg.msg.p1ut)
        cfg = pyroLim(frame, cfg)
        assertEquals(10, cfg.pyro3UntilTiltDeg)
        assertEquals(10f, cfg.pyro3UntilMaxDelayS)
        assertEquals(0, cfg.pyro4UntilTiltDeg)
        assertEquals(0f, cfg.pyro4UntilMaxDelayS)
        // A recovery channel has none to report.
        assertNull(cfg.pyro1UntilTiltDeg)
        assertNull(cfg.pyro2UntilMaxDelayS)
        // The other limits beside them, and config_pyro's side, as before.
        assertEquals(60, cfg.pyro3MaxTiltEverDeg)
        assertEquals(25, cfg.pyro3MaxTiltDeg)
        assertEquals(PyroConfigSource.FLIGHT_COMPUTER, cfg.pyroLimitsSource)

        // config_pyro and a config rebuild leave them.
        cfg = pyro("""{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"src":"fc"}""", cfg)
        cfg = config("""{"type":"config","shz":333}""", cfg)
        assertEquals(10, cfg.pyro3UntilTiltDeg)
        assertEquals(10f, cfg.pyro3UntilMaxDelayS)
        assertEquals(0, cfg.pyro4UntilTiltDeg)

        // The next frame refreshes what it carries; a key it lacks keeps the
        // value held.
        cfg = pyroLim("""{"type":"config_pyro_lim","p3ut":12,"src":"oc"}""", cfg)
        assertEquals(12, cfg.pyro3UntilTiltDeg)
        assertEquals(10f, cfg.pyro3UntilMaxDelayS)
        assertEquals(PyroConfigSource.OUT_COMPUTER_CACHE, cfg.pyroLimitsSource)
        cfg = pyroLim("""{"type":"config_pyro_lim","p3um":12.25,"src":"fc"}""", cfg)
        assertEquals(12, cfg.pyro3UntilTiltDeg)
        assertEquals(12.25f, cfg.pyro3UntilMaxDelayS)
        // A fractional or string tilt is not a tilt, and a max delay that is
        // not a finite number is not one: the held ones stay, never NaN.
        cfg = pyroLim("""{"type":"config_pyro_lim","p3ut":12.5,"p3um":"nan","src":"fc"}""", cfg)
        assertEquals(12, cfg.pyro3UntilTiltDeg)
        assertEquals(12.25f, cfg.pyro3UntilMaxDelayS)
        cfg = pyroLim("""{"type":"config_pyro_lim","p3ut":"8","p3um":"inf","src":"fc"}""", cfg)
        assertEquals(12, cfg.pyro3UntilTiltDeg)
        assertEquals(12.25f, cfg.pyro3UntilMaxDelayS)
        // Past the u8: clamped, as the other tilts are.
        cfg = pyroLim("""{"type":"config_pyro_lim","p3ut":300,"src":"fc"}""", cfg)
        assertEquals(255, cfg.pyro3UntilTiltDeg)
    }

    @Test
    fun `config_pyro's own keys never set the since-launch tilt or floors`() {
        // The keys ride config_pyro_lim only; in config_pyro they are ignored.
        val cfg = pyro(
            """{"type":"config_pyro","p3e":true,"p3m":3,"p3v":1.25,"p3t":25,"p3te":60,"p3h":15.0,"p3c":15.0,""" +
                """"p3ut":10,"p3um":10.0}""",
            previous = null,
        )
        assertNull(cfg.pyro3MaxTiltEverDeg)
        assertNull(cfg.pyro3MinHeightM)
        assertNull(cfg.pyro3MinClimbMps)
        assertNull(cfg.pyro3UntilTiltDeg)
        assertNull(cfg.pyro3UntilMaxDelayS)
        assertNull(cfg.pyroLimitsSource)
    }

    @Test
    fun `config then config_pyro then config keeps both sides`() {
        // The real connect-time sequence: OC pushes config, then config_pyro,
        // then a later refresh pushes config again — pyro must survive it.
        var cfg: RocketConfig? = null
        cfg = config("""{"type":"config","shz":300}""", cfg)
        cfg = pyro("""{"type":"config_pyro","p1e":true,"p1v":123.0}""", cfg)
        cfg = config("""{"type":"config","shz":301}""", cfg)
        assertEquals(301, cfg.servoHz)
        assertTrue(cfg.pyro1Enabled)
        assertEquals(123.0f, cfg.pyro1TriggerValue)
    }

    // ── identity / orientation messages ───────────────────────────────────

    @Test
    fun `config_identity decodes all keys`() {
        val msg = assertIs<TelemetryCharMessage.ConfigIdentity>(
            TelemetryDispatch.parse(
                """{"type":"config_identity","uid":"a1b2c3d4","un":"Atlas","nid":42,"rid":3,
                   "dt":"R","fw":"abc1234+20260722-0930"}""",
            ),
        )
        assertEquals("a1b2c3d4", msg.msg.unitId)
        assertEquals("Atlas", msg.msg.unitName)
        assertEquals(42, msg.msg.networkId)
        assertEquals(3, msg.msg.rocketId)
        assertEquals("R", msg.msg.deviceType)
        assertEquals("abc1234+20260722-0930", msg.msg.firmwareVersion)
    }

    @Test
    fun `config_identity absent keys are null - leave previous state alone`() {
        val msg = assertIs<TelemetryCharMessage.ConfigIdentity>(
            TelemetryDispatch.parse("""{"type":"config_identity","un":"Atlas"}"""),
        )
        assertNull(msg.msg.unitId)
        assertEquals("Atlas", msg.msg.unitName)
        assertNull(msg.msg.networkId)
        assertNull(msg.msg.deviceType)
        assertNull(msg.msg.firmwareVersion)
    }

    @Test
    fun `fc_identity carries the FC's own version`() {
        val msg = assertIs<TelemetryCharMessage.FcIdentity>(
            TelemetryDispatch.parse("""{"type":"fc_identity","fc_fw":"def5678+20260721-1800"}"""),
        )
        assertEquals("def5678+20260721-1800", msg.msg.fcFirmwareVersion)
        assertNull(
            assertIs<TelemetryCharMessage.FcIdentity>(
                TelemetryDispatch.parse("""{"type":"fc_identity"}"""),
            ).msg.fcFirmwareVersion,
        )
    }

    @Test
    fun `fc_identity says whether each image has confirmed itself`() {
        fun parse(json: String) = assertIs<TelemetryCharMessage.FcIdentity>(TelemetryDispatch.parse(json)).msg
        val both = parse("""{"type":"fc_identity","fc_fw":"abc","fc_gnss":"","oc_ok":1,"fc_ok":0}""")
        assertEquals(true, both.ocImageConfirmed)
        assertEquals(false, both.fcImageConfirmed)
        // An FC image that does not say, behind an out computer that does.
        val ocOnly = parse("""{"type":"fc_identity","fc_fw":"abc","fc_gnss":"","oc_ok":0}""")
        assertEquals(false, ocOnly.ocImageConfirmed)
        assertNull(ocOnly.fcImageConfirmed)
        // An out computer that predates both.
        val neither = parse("""{"type":"fc_identity","fc_fw":"abc","fc_gnss":""}""")
        assertNull(neither.ocImageConfirmed)
        assertNull(neither.fcImageConfirmed)
    }

    @Test
    fun `fc_identity names the GNSS receiver the FC found`() {
        val msg = assertIs<TelemetryCharMessage.FcIdentity>(
            TelemetryDispatch.parse(
                """{"type":"fc_identity","fc_fw":"abc","fc_board":"V9","oc_board":"V9","fc_gnss":"mosaic-G5"}""",
            ),
        )
        assertEquals("mosaic-G5", msg.msg.fcGnss)
        // "" is a real answer (none came up); absent is an OC that predates it.
        assertEquals(
            "",
            assertIs<TelemetryCharMessage.FcIdentity>(
                TelemetryDispatch.parse("""{"type":"fc_identity","fc_gnss":""}"""),
            ).msg.fcGnss,
        )
        assertNull(
            assertIs<TelemetryCharMessage.FcIdentity>(
                TelemetryDispatch.parse("""{"type":"fc_identity","fc_fw":"abc"}"""),
            ).msg.fcGnss,
        )
    }

    @Test
    fun `imu_orient decodes name mode and setting`() {
        val msg = assertIs<TelemetryCharMessage.ImuOrient>(
            TelemetryDispatch.parse("""{"type":"imu_orient","name":"-Z r90","mode":3,"set":255}"""),
        )
        assertEquals("-Z r90", msg.msg.name)
        assertEquals(IMUOrientationMode.AUTO_EXACT, msg.msg.mode)
        assertEquals(0xFF, msg.msg.setting)
    }

    @Test
    fun `imu_orient decodes the rotation q, four numbers or none`() {
        fun quat(json: String) = assertIs<TelemetryCharMessage.ImuOrient>(TelemetryDispatch.parse(json)).msg.quat
        assertEquals(
            listOf(0.9239, 0.0, 0.3827, 0.0),
            quat("""{"type":"imu_orient","code":0,"mode":3,"name":"+X","set":255,"q":[0.9239,0.0000,0.3827,0.0000]}""")
                ?.map { Math.round(it * 1e4) / 1e4 },
        )
        assertNull(quat("""{"type":"imu_orient","code":0,"mode":3,"name":"+X","set":255}"""), "an older out computer")
        assertNull(quat("""{"type":"imu_orient","q":[1.0,0.0,0.0]}"""), "three numbers")
        assertNull(quat("""{"type":"imu_orient","q":[1.0,0.0,"x",0.0]}"""), "not numbers")
    }

    @Test
    fun `imu_orient unknown mode raw maps to UNKNOWN and absent mode to null`() {
        val unknown = assertIs<TelemetryCharMessage.ImuOrient>(
            TelemetryDispatch.parse("""{"type":"imu_orient","mode":9}"""),
        )
        assertEquals(IMUOrientationMode.UNKNOWN, unknown.msg.mode)
        val absent = assertIs<TelemetryCharMessage.ImuOrient>(
            TelemetryDispatch.parse("""{"type":"imu_orient","name":"+X"}"""),
        )
        assertNull(absent.msg.mode)
        assertNull(absent.msg.setting)
    }
}

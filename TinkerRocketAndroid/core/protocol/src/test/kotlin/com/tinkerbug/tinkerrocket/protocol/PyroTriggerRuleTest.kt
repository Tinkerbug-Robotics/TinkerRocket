package com.tinkerbug.tinkerrocket.protocol

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNull
import kotlin.test.assertTrue

/**
 * #1775: the app's copy of the rocket's pyro trigger check (firmware
 * PyroConfigGate.h, iOS PyroTriggerRule). An enabled channel with a mode
 * other than 0 to 3, a NaN value, or an altitude of 0 m or less cannot fire
 * when it is needed, and the rocket now refuses such a config. The ascent
 * modes (2 time after launch, 3 time after burnout: staging, air start) take
 * 0 to 60 s, a max tilt when it fires of 1 to 45 deg, a max tilt since
 * launch from that up to 90 deg, a min height of 3 to 10000 m and a min climb
 * rate of 3 to 1000 m/s; and, with "Delay until predicted tilt" on, a
 * predicted tilt of 1 to the tilt when it fires and a max delay from the
 * delay to 60 s, in whole ms.
 */
class PyroTriggerRuleTest {

    /** An ascent channel's other settings, all good, around the one tested. */
    private fun ascent(
        mode: Int,
        value: Float = 1f,
        tilt: Int = 20,
        ever: Int = 60,
        height: Float = 15f,
        climb: Float = 15f,
    ): Boolean = PyroTriggerRule.accepts(mode, value, tilt, ever, height, climb)

    @Test
    fun delay_zeroTo120SecondsIsAccepted() {
        for (v in listOf(0f, -0f, 0.5f, 1.5f, 100f, 120f)) assertTrue(PyroTriggerRule.accepts(0, v), "$v")
        for (v in listOf(-0.001f, -1f, 120.001f, 121f, 1500f, Float.POSITIVE_INFINITY, Float.NaN)) {
            assertFalse(PyroTriggerRule.accepts(0, v), "$v")
        }
    }

    @Test
    fun altitude_30MetersOrMoreIsAccepted() {
        for (v in listOf(30f, 30.48f, 150f, 3000f)) assertTrue(PyroTriggerRule.accepts(1, v), "$v")
        for (v in listOf(29.99f, 29.87f, 0f, -0f, -5f, Float.NaN, Float.NEGATIVE_INFINITY)) {
            assertFalse(PyroTriggerRule.accepts(1, v), "$v")
        }
    }

    @Test
    fun otherModesAreRefused() {
        for (mode in listOf(4, 7, 255, -1)) {
            assertFalse(ascent(mode), "$mode")
        }
    }

    // ── the ascent modes (staging, air start) ────────────────────────────

    @Test
    fun ascentDelay_zeroTo60SecondsIsAccepted() {
        for (mode in listOf(2, 3)) {
            for (v in listOf(0f, -0f, 0.75f, 1.25f, 30f, 60f)) {
                assertTrue(ascent(mode, v), "$mode $v")
            }
            // 60.001 s: past apogee on any flight; 500: a millisecond value typed as seconds.
            for (v in listOf(-0.001f, -1f, 60.001f, 61f, 120f, 500f, Float.POSITIVE_INFINITY, Float.NaN)) {
                assertFalse(ascent(mode, v), "$mode $v")
            }
        }
    }

    @Test
    fun ascentTilt_1To45DegreesIsAccepted() {
        for (mode in listOf(2, 3)) {
            for (t in listOf(1, 15, 20, 45)) assertTrue(ascent(mode, tilt = t), "$mode $t")
            // 0 is "not set" (an older app's frame); past 45 a motor drives more sideways than up.
            for (t in listOf(0, -1, 46, 90, 255)) assertFalse(ascent(mode, tilt = t, ever = 90), "$mode $t")
            // The firmware's default (no ascent settings) refuses an ascent mode.
            assertFalse(PyroTriggerRule.accepts(mode, 1f))
            // A tilt when it fires with no since-launch tilt or floors: refused too.
            assertFalse(PyroTriggerRule.accepts(mode, 1f, 20))
            assertFalse(PyroTriggerRule.accepts(mode, 1f, 20, 60))
            assertFalse(PyroTriggerRule.accepts(mode, 1f, 20, 60, 15f))
        }
        assertEquals(60f, PyroTriggerRule.MAX_ASCENT_DELAY_S)   // PYRO_ASCENT_MAX_DELAY_S
        assertEquals(45, PyroTriggerRule.MAX_TILT_DEG)           // PYRO_ASCENT_MAX_TILT_DEG
        assertEquals(90, PyroTriggerRule.MAX_TILT_EVER_DEG)      // PYRO_ASCENT_MAX_TILT_EVER_DEG
        assertEquals(15f, PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M)   // PYRO_ASCENT_MIN_HEIGHT_M
        assertEquals(15f, PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS)  // PYRO_ASCENT_MIN_SPEED_UP_MPS
        assertEquals(20, PyroTriggerRule.DEFAULT_MAX_TILT_DEG)
        assertEquals(60, PyroTriggerRule.DEFAULT_MAX_TILT_EVER_DEG)
    }

    @Test
    fun ascentTiltEver_fromTheTiltWhenItFiresTo90IsAccepted() {
        // Equal to the tilt when it fires, and 90: accepted.
        assertTrue(PyroTriggerRule.acceptsTiltEver(20, 20))
        assertTrue(PyroTriggerRule.acceptsTiltEver(45, 45))
        assertTrue(PyroTriggerRule.acceptsTiltEver(90, 20))
        assertTrue(PyroTriggerRule.acceptsTiltEver(60, 20))
        assertTrue(PyroTriggerRule.acceptsTiltEver(1, 1))
        // Under the tilt when it fires: refused.
        assertFalse(PyroTriggerRule.acceptsTiltEver(19, 20))
        assertFalse(PyroTriggerRule.acceptsTiltEver(30, 45))
        // 0 (the rocket's "not given"; this app always sends a real value),
        // and past the nose level.
        assertFalse(PyroTriggerRule.acceptsTiltEver(0, 20))
        assertFalse(PyroTriggerRule.acceptsTiltEver(0, 0))
        assertFalse(PyroTriggerRule.acceptsTiltEver(-1, 0))
        assertFalse(PyroTriggerRule.acceptsTiltEver(91, 20))
        assertFalse(PyroTriggerRule.acceptsTiltEver(255, 20))

        for (mode in listOf(2, 3)) {
            assertTrue(ascent(mode, ever = 20), "$mode")
            assertTrue(ascent(mode, ever = 90), "$mode")
            assertFalse(ascent(mode, ever = 19), "$mode")
            assertFalse(ascent(mode, ever = 0), "$mode")
            assertFalse(ascent(mode, ever = 91), "$mode")
            // A good since-launch tilt does not save a bad tilt when it fires.
            assertFalse(ascent(mode, tilt = 46, ever = 60), "$mode")
        }
    }

    @Test
    fun ascentFloors_heightAndClimbRanges() {
        assertEquals(3f, PyroTriggerRule.MIN_ASCENT_HEIGHT_M)
        assertEquals(10000f, PyroTriggerRule.MAX_ASCENT_HEIGHT_M)
        assertEquals(3f, PyroTriggerRule.MIN_ASCENT_CLIMB_MPS)
        assertEquals(1000f, PyroTriggerRule.MAX_ASCENT_CLIMB_MPS)
        for (h in listOf(3f, 15f, 30.5f, 152.4f, 10000f)) assertTrue(PyroTriggerRule.acceptsMinHeight(h), "$h")
        // 0 is the rocket's "not given"; this app always sends a real value.
        for (h in listOf(0f, -0f, 2.99f, -15f, 10000.01f, 20000f, Float.NaN, Float.POSITIVE_INFINITY)) {
            assertFalse(PyroTriggerRule.acceptsMinHeight(h), "$h")
        }
        for (c in listOf(3f, 15f, 45.72f, 1000f)) assertTrue(PyroTriggerRule.acceptsMinClimb(c), "$c")
        for (c in listOf(0f, 2.99f, -15f, 1000.01f, Float.NaN, Float.NEGATIVE_INFINITY)) {
            assertFalse(PyroTriggerRule.acceptsMinClimb(c), "$c")
        }
        for (mode in listOf(2, 3)) {
            assertTrue(ascent(mode, height = 3f, climb = 1000f), "$mode")
            assertFalse(ascent(mode, height = 0f), "$mode")
            assertFalse(ascent(mode, climb = 0f), "$mode")
            assertFalse(ascent(mode, height = Float.NaN), "$mode")
            assertFalse(ascent(mode, climb = 1001f), "$mode")
        }
        // A recovery channel never reads them.
        assertTrue(PyroTriggerRule.accepts(0, 2.5f, 0, 0, Float.NaN, -1f))
        assertTrue(PyroTriggerRule.accepts(1, 150f, 0, 0, 0f, 0f))
        // A channel built without them carries the defaults, which pass.
        assertEquals(15f, PyroChannelConfig(true, 2, 1f).minHeightM)
        assertEquals(15f, PyroChannelConfig(true, 2, 1f).minClimbMps)
        assertTrue(PyroTriggerRule.accepts(PyroChannelConfig(true, 3, 1f)))
        assertEquals(
            2,
            PyroTriggerRule.firstRefused(
                listOf(
                    PyroChannelConfig(true, 0, 1f), PyroChannelConfig(true, 2, 1f, minClimbMps = 2f),
                    PyroChannelConfig(true, 3, 1f, minHeightM = 1f), PyroChannelConfig(false, 2, 1f, minHeightM = 0f),
                ),
            ),
        )
    }

    @Test
    fun ascentFloors_rangeTextShowsNumbersThatAreAccepted() {
        assertEquals("The rocket accepts 3 to 10000 m.", PyroTriggerRule.minHeightRangeText(imperial = false))
        assertEquals("The rocket accepts 10 to 32808 ft.", PyroTriggerRule.minHeightRangeText(imperial = true))
        assertEquals("The rocket accepts 3 to 1000 m/s.", PyroTriggerRule.minClimbRangeText(imperial = false))
        assertEquals("The rocket accepts 10 to 3280 ft/s.", PyroTriggerRule.minClimbRangeText(imperial = true))
        // Both ends shown in feet are themselves accepted.
        for (ft in listOf("10", "32808")) {
            assertTrue(PyroTriggerRule.acceptsMinHeight(PyroTriggerRule.floorEntry(ft, imperial = true)!!), ft)
        }
        assertFalse(PyroTriggerRule.acceptsMinHeight(PyroTriggerRule.floorEntry("9", imperial = true)!!))
        assertFalse(PyroTriggerRule.acceptsMinHeight(PyroTriggerRule.floorEntry("32809", imperial = true)!!))
        for (fps in listOf("10", "3280")) {
            assertTrue(PyroTriggerRule.acceptsMinClimb(PyroTriggerRule.floorEntry(fps, imperial = true)!!), fps)
        }
        assertFalse(PyroTriggerRule.acceptsMinClimb(PyroTriggerRule.floorEntry("3281", imperial = true)!!))
    }

    @Test
    fun ascentFloors_shownInWholeDisplayUnits_andParsedBackToCanonical() {
        // The defaults: 49 ft and 49 ft/s, 15 m and 15 m/s.
        assertEquals("49", PyroTriggerRule.minHeightText(15f, imperial = true))
        assertEquals("15", PyroTriggerRule.minHeightText(15f, imperial = false))
        assertEquals("49", PyroTriggerRule.minClimbText(15f, imperial = true))
        assertEquals("15", PyroTriggerRule.minClimbText(15f, imperial = false))
        assertEquals("500", PyroTriggerRule.minHeightText(152.4f, imperial = true))
        assertEquals("150", PyroTriggerRule.minClimbText(45.72f, imperial = true))
        // Entered in the display unit, stored in meters / m/s.
        assertEquals(152.4f, PyroTriggerRule.floorEntry("500", imperial = true)!!, 1e-3f)
        assertEquals(30.5f, PyroTriggerRule.floorEntry("30.5", imperial = false))
        assertEquals(30.5f, PyroTriggerRule.floorEntry("30,5", imperial = false))
        // Not a number: nothing stored.
        assertNull(PyroTriggerRule.floorEntry("", imperial = false))
        assertNull(PyroTriggerRule.floorEntry("NaN", imperial = true))
        assertNull(PyroTriggerRule.floorEntry("abc", imperial = true))
        // Out of range is stored as entered, and shown red.
        assertEquals(1f, PyroTriggerRule.floorEntry("1", imperial = false))
    }

    @Test
    fun aRecoveryChannelNeverReadsItsTilts() {
        for (t in listOf(0, 46, 255)) {
            for (e in listOf(0, 19, 91, 255)) {
                assertTrue(PyroTriggerRule.accepts(0, 2.5f, t, e, 0f, 0f), "$t $e")
                assertTrue(PyroTriggerRule.accepts(1, 150f, t, e, 0f, 0f), "$t $e")
            }
        }
        // The value checks are each mode's own: 100 s is a fine apogee delay
        // and too long for an ascent one.
        assertTrue(PyroTriggerRule.accepts(0, 100f))
        assertFalse(ascent(2, 100f))
    }

    @Test
    fun firstRefused_readsAnAscentChannelsTilts() {
        // The golden frame's four channels all pass.
        val golden = listOf(
            PyroChannelConfig(true, 0, 2.5f, 20, 60), PyroChannelConfig(true, 1, 150f, 20, 60),
            PyroChannelConfig(true, 3, 1.25f, 25, 60), PyroChannelConfig(true, 2, 0.75f, 15, 45),
        )
        assertNull(PyroTriggerRule.firstRefused(golden))
        // Channel 4's lockout unset: refused; channel 1's is ignored.
        assertEquals(
            4,
            PyroTriggerRule.firstRefused(
                golden.toMutableList().apply {
                    this[0] = this[0].copy(maxTiltDeg = 0)
                    this[3] = this[3].copy(maxTiltDeg = 0)
                },
            ),
        )
        assertEquals(3, PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[2] = this[2].copy(maxTiltDeg = 46) }))
        // Disabled: never checked.
        assertNull(PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[3] = PyroChannelConfig(false, 2, 99f, 0) }))
        // The since-launch tilt: under the tilt when it fires, 0 or past 90
        // refuses an ascent channel; a recovery channel's is ignored.
        assertEquals(3, PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[2] = this[2].copy(maxTiltEverDeg = 24) }))
        assertEquals(4, PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[3] = this[3].copy(maxTiltEverDeg = 0) }))
        assertEquals(4, PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[3] = this[3].copy(maxTiltEverDeg = 91) }))
        assertNull(PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[0] = this[0].copy(maxTiltEverDeg = 0) }))
        assertNull(PyroTriggerRule.firstRefused(golden.toMutableList().apply { this[2] = this[2].copy(maxTiltEverDeg = 25) }))
        // A channel built without its tilts carries the profile defaults.
        assertEquals(20, PyroChannelConfig(true, 2, 1f).maxTiltDeg)
        assertEquals(60, PyroChannelConfig(true, 2, 1f).maxTiltEverDeg)
        assertNull(PyroTriggerRule.firstRefused(List(4) { PyroChannelConfig(true, 2, 1f) }))
    }

    @Test
    fun tiltEntry_takesWholeDegreesOnly() {
        assertEquals(20, PyroTriggerRule.tiltEntry("20"))
        assertEquals(20, PyroTriggerRule.tiltEntry(" 20.0 "))
        assertEquals(45, PyroTriggerRule.tiltEntry("45"))
        // Stored, and shown red: the rocket refuses it.
        assertEquals(0, PyroTriggerRule.tiltEntry("0"))
        assertEquals(60, PyroTriggerRule.tiltEntry("60"))
        // Clamped to the u8 the frame carries (#1054), not wrapped.
        assertEquals(255, PyroTriggerRule.tiltEntry("300"))
        assertEquals(0, PyroTriggerRule.tiltEntry("-5"))
        // Not a whole degree, or not a number: nothing stored.
        assertNull(PyroTriggerRule.tiltEntry("20.5"))
        assertNull(PyroTriggerRule.tiltEntry("NaN"))
        assertNull(PyroTriggerRule.tiltEntry(""))
    }

    @Test
    fun ascentTexts() {
        assertEquals("The rocket accepts 0 to 60 s.", PyroTriggerRule.rangeText(2, imperial = false))
        assertEquals("The rocket accepts 0 to 60 s.", PyroTriggerRule.rangeText(3, imperial = true))
        assertEquals("The rocket accepts 1 to 45°.", PyroTriggerRule.tiltRangeText())
        // The since-launch range starts at the tilt when it fires as entered,
        // and at 1 when there is none.
        assertEquals("The rocket accepts 20 to 90°.", PyroTriggerRule.tiltEverRangeText(20))
        assertEquals("The rocket accepts 45 to 90°.", PyroTriggerRule.tiltEverRangeText(45))
        assertEquals("The rocket accepts 1 to 90°.", PyroTriggerRule.tiltEverRangeText(null))
        assertEquals("The rocket accepts 1 to 90°.", PyroTriggerRule.tiltEverRangeText(0))
        // No numbers: the rows above it state them, so it cannot disagree.
        assertEquals(
            "Fires only before apogee, and only if the rocket stays within every limit above.",
            PyroTriggerRule.ASCENT_EXPLANATION,
        )
        assertTrue(PyroTriggerRule.ASCENT_EXPLANATION.none { it.isDigit() })
    }

    @Test
    fun triggerText_namesEachMode() {
        val alt: (Float) -> String = { "${it.toInt()}m" }
        assertEquals("2.5s after apogee", PyroTriggerRule.triggerText(0, 2.5f, alt))
        assertEquals("0.25s after apogee", PyroTriggerRule.triggerText(0, 0.25f, alt))
        assertEquals("150m AGL on descent", PyroTriggerRule.triggerText(1, 150f, alt))
        assertEquals("0.75s after launch", PyroTriggerRule.triggerText(2, 0.75f, alt))
        assertEquals("1.25s after burnout", PyroTriggerRule.triggerText(3, 1.25f, alt))
        assertTrue(PyroTriggerRule.isAscent(2) && PyroTriggerRule.isAscent(3))
        assertFalse(PyroTriggerRule.isAscent(0) || PyroTriggerRule.isAscent(1))
        assertTrue(PyroTriggerRule.isTime(0) && PyroTriggerRule.isTime(2) && PyroTriggerRule.isTime(3))
        assertFalse(PyroTriggerRule.isTime(1))
    }

    /** The last one lies between two, and is rounded as on iPhone. */
    @Test
    fun delayText_hasASecondDecimal_onlyWhereTheValueHasOne() {
        val texts = mapOf(
            0f to "0.0", 1f to "1.0", 10f to "10.0", 0.5f to "0.5", 0.25f to "0.25", 1.75f to "1.75", 0.05f to "0.05",
            0.125f to "0.12",
        )
        assertEquals(texts.values.toList(), texts.keys.map(PyroTriggerRule::delayText))
    }

    @Test
    fun anyRefused_checksOnlyEnabledChannels() {
        assertFalse(
            PyroTriggerRule.anyRefused(
                listOf(
                    PyroChannelConfig(true, 0, 0f), PyroChannelConfig(true, 1, 150f),
                    PyroChannelConfig(false, 1, 0f), PyroChannelConfig(false, 7, Float.NaN),
                ),
            ),
        )
        assertTrue(
            PyroTriggerRule.anyRefused(
                listOf(
                    PyroChannelConfig(true, 0, 0f), PyroChannelConfig(true, 1, 0f),
                    PyroChannelConfig(false, 0, 0f), PyroChannelConfig(false, 0, 0f),
                ),
            ),
        )
    }

    @Test
    fun entry_rejectsWhatToFloatOrNullLetsThrough() {
        // toFloatOrNull() takes all of these; none is a number to send.
        assertNull(PyroTriggerRule.entry("NaN"))
        assertNull(PyroTriggerRule.entry("Infinity"))
        assertNull(PyroTriggerRule.entry("-Infinity"))
        assertNull(PyroTriggerRule.entry("1e40"))
        assertNull(PyroTriggerRule.entry(""))
        assertNull(PyroTriggerRule.entry("1,000.5"))
        assertEquals(150f, PyroTriggerRule.entry(" 150 "))
        assertEquals(1.5f, PyroTriggerRule.entry("1.5"))
        // A comma-decimal keyboard types "1,5".
        assertEquals(1.5f, PyroTriggerRule.entry("1,5"))
    }

    @Test
    fun firstRefused_namesTheFirstFailingEnabledChannel() {
        assertNull(
            PyroTriggerRule.firstRefused(
                listOf(
                    PyroChannelConfig(true, 0, 0f), PyroChannelConfig(true, 1, 150f),
                    PyroChannelConfig(false, 1, 0f), PyroChannelConfig(false, 0, 0f),
                ),
            ),
        )
        assertEquals(
            3,
            PyroTriggerRule.firstRefused(
                listOf(
                    PyroChannelConfig(true, 0, 0f), PyroChannelConfig(false, 1, 0f),
                    PyroChannelConfig(true, 1, 10f), PyroChannelConfig(true, 2, 1f),
                ),
            ),
        )
        assertEquals(
            "Pyro settings not sent: channel 3's trigger is outside what the rocket accepts. " +
                "Change it in the rocket's settings.",
            PyroTriggerRule.notSentText(3),
        )
    }

    @Test
    fun rangeText_theAltitudeShownIsItselfAccepted() {
        assertEquals("The rocket accepts 0 to 120 s.", PyroTriggerRule.rangeText(0, imperial = false))
        assertEquals("The rocket accepts 30 m or more.", PyroTriggerRule.rangeText(1, imperial = false))
        // 30 m is 98.4 ft: 98 ft is under the floor, so the text says 99.
        assertEquals("The rocket accepts 99 ft or more.", PyroTriggerRule.rangeText(1, imperial = true))
        assertTrue(PyroTriggerRule.accepts(1, (99 * 0.3048).toFloat()))
        assertFalse(PyroTriggerRule.accepts(1, (98 * 0.3048).toFloat()))
        assertEquals("Choose a trigger.", PyroTriggerRule.rangeText(4, imperial = false))
    }

    /** The flight summary's names are the flight report's (flight_settings.py PYRO_MODES). */
    @Test
    fun flightSummary_namesTheAscentModes() {
        fun name(mode: Int) = PyroChannelSettings.from(enabled = true, mode = mode, value = 1f).triggerMode
        assertEquals("time_after_apogee", name(0))
        assertEquals("altitude_on_descent", name(1))
        assertEquals("time_after_launch", name(2))
        assertEquals("time_after_burnout", name(3))
        assertEquals("time_after_apogee", name(9))   // undefined: as it always read
    }

    // ── delay until predicted tilt ───────────────────────────────────────

    /** An ascent channel, every setting good, with delay until as given. */
    private fun until(
        mode: Int = 3,
        delay: Float = 1.25f,
        tilt: Int = 25,
        on: Boolean = true,
        untilTilt: Int = 10,
        untilMax: Float = 10f,
    ): Boolean = PyroTriggerRule.accepts(mode, delay, tilt, 60, 15f, 15f, on, untilTilt, untilMax)

    @Test
    fun untilTilt_1ToTheTiltWhenItFiresIsAccepted() {
        for (mode in listOf(2, 3)) {
            for (t in listOf(1, 10, 24, 25)) assertTrue(until(mode, untilTilt = t), "$mode $t")
            // 0 is the wire's "off"; past the tilt when it fires the wait
            // could end with the nose already past it.
            for (t in listOf(0, -1, 26, 45, 255)) assertFalse(until(mode, untilTilt = t), "$mode $t")
            // The bound moves with the tilt when it fires.
            assertTrue(until(mode, tilt = 45, untilTilt = 45), "$mode")
            assertFalse(until(mode, tilt = 5, untilTilt = 6), "$mode")
            assertTrue(until(mode, tilt = 1, untilTilt = 1), "$mode")
        }
        assertTrue(PyroTriggerRule.acceptsUntilTilt(1, 1))
        assertTrue(PyroTriggerRule.acceptsUntilTilt(20, 20))
        assertFalse(PyroTriggerRule.acceptsUntilTilt(21, 20))
        assertFalse(PyroTriggerRule.acceptsUntilTilt(0, 20))
        // A good predicted tilt does not save a bad tilt when it fires.
        assertFalse(until(tilt = 46, untilTilt = 10))
    }

    @Test
    fun untilMaxDelay_fromTheDelayTo60SecondsIsAccepted() {
        for (mode in listOf(2, 3)) {
            // From the delay itself to 60 s.
            for (m in listOf(1.25f, 1.26f, 10f, 59.99f, 60f)) assertTrue(until(mode, untilMax = m), "$mode $m")
            for (m in listOf(1.24f, 0f, -1f, 60.01f, 61f, 120f, Float.NaN, Float.POSITIVE_INFINITY)) {
                assertFalse(until(mode, untilMax = m), "$mode $m")
            }
            // The bound moves with the delay.
            assertTrue(until(mode, delay = 0f, untilMax = 0f), "$mode")
            assertTrue(until(mode, delay = 30f, untilMax = 30f), "$mode")
            assertFalse(until(mode, delay = 30f, untilMax = 29.99f), "$mode")
            assertTrue(until(mode, delay = 60f, untilMax = 60f), "$mode")
        }
        // Compared in whole ms, as the rocket rounds both: 60.0004 s is
        // 60000 ms, and 1.2496 s is 1250 ms, the delay's own.
        assertTrue(PyroTriggerRule.acceptsUntilMaxDelay(60.0004f, 1f))
        assertFalse(PyroTriggerRule.acceptsUntilMaxDelay(60.0006f, 1f))
        assertTrue(PyroTriggerRule.acceptsUntilMaxDelay(1.2496f, 1.25f))
        assertFalse(PyroTriggerRule.acceptsUntilMaxDelay(1.2494f, 1.25f))
        assertEquals(1250L, PyroTriggerRule.delayMs(1.25f))
        assertEquals(10000L, PyroTriggerRule.delayMs(10f))
        assertNull(PyroTriggerRule.delayMs(Float.NaN))
        // A delay that is not finite has no max delay that passes.
        assertFalse(PyroTriggerRule.acceptsUntilMaxDelay(10f, Float.NaN))
    }

    @Test
    fun untilOff_neitherValueIsRead() {
        for (mode in listOf(2, 3)) {
            for (t in listOf(0, 26, 255)) {
                for (m in listOf(0f, 1f, 61f, Float.NaN)) {
                    assertTrue(until(mode, on = false, untilTilt = t, untilMax = m), "$mode $t $m")
                }
            }
        }
        // Nor for a recovery channel, on or off.
        assertTrue(PyroTriggerRule.accepts(0, 2.5f, 0, 0, 0f, 0f, true, 0, Float.NaN))
        assertTrue(PyroTriggerRule.accepts(1, 150f, 0, 0, 0f, 0f, true, 99, 500f))
        // The older call (no delay until) still reads as off.
        assertTrue(PyroTriggerRule.accepts(3, 1.25f, 25, 60, 15f, 15f))
    }

    @Test
    fun firstRefused_readsDelayUntilOnlyWhileItIsOn() {
        val channels = listOf(
            PyroChannelConfig(true, 0, 2.5f), PyroChannelConfig(true, 1, 150f),
            PyroChannelConfig(true, 3, 1.25f, 25, untilTiltOn = true, untilTiltDeg = 10, untilMaxDelayS = 10f),
            PyroChannelConfig(true, 2, 0.75f, 15, 45),
        )
        assertNull(PyroTriggerRule.firstRefused(channels))
        fun refusedWith(i: Int, f: (PyroChannelConfig) -> PyroChannelConfig) =
            PyroTriggerRule.firstRefused(channels.toMutableList().apply { this[i] = f(this[i]) })
        assertEquals(3, refusedWith(2) { it.copy(untilTiltDeg = 26) })
        assertEquals(3, refusedWith(2) { it.copy(untilTiltDeg = 0) })
        assertEquals(3, refusedWith(2) { it.copy(untilMaxDelayS = 1.2f) })
        assertEquals(3, refusedWith(2) { it.copy(untilMaxDelayS = 60.5f) })
        assertEquals(3, refusedWith(2) { it.copy(untilMaxDelayS = Float.NaN) })
        // Raising the delay past the max delay refuses it too.
        assertEquals(3, refusedWith(2) { it.copy(value = 12f) })
        // Off: not read.
        assertNull(refusedWith(2) { it.copy(untilTiltOn = false, untilTiltDeg = 0, untilMaxDelayS = Float.NaN) })
        assertEquals(4, refusedWith(3) { it.copy(untilTiltOn = true, untilTiltDeg = 16) })
        assertNull(refusedWith(3) { it.copy(untilTiltOn = true, untilTiltDeg = 15, untilMaxDelayS = 0.75f) })
        // Disabled: never checked.
        assertNull(refusedWith(3) { it.copy(enabled = false, untilTiltOn = true, untilTiltDeg = 99) })
        // A recovery channel never reads it.
        assertNull(refusedWith(0) { it.copy(untilTiltOn = true, untilTiltDeg = 0, untilMaxDelayS = -1f) })
    }

    @Test
    fun untilDefaults_andTheMaxDelayAsItIsSwitchedOn() {
        assertEquals(10, PyroTriggerRule.DEFAULT_UNTIL_TILT_DEG)
        assertEquals(1, PyroTriggerRule.MIN_UNTIL_TILT_DEG)
        assertEquals(10f, PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S)
        assertEquals(3f, PyroTriggerRule.FORECAST_S)   // PYRO_ASCENT_FORECAST_S
        // The defaults pass with the default tilt when it fires and any delay
        // up to 10 s.
        assertTrue(until(tilt = PyroTriggerRule.DEFAULT_MAX_TILT_DEG, delay = 10f))
        // Switched on: 10 s, or the delay when that is later.
        assertEquals(10f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 10f, 1.25f))
        assertEquals(10f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 10f, 10f))
        assertEquals(12.5f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 10f, 12.5f))
        // A max delay held from before stays, unless the delay is later.
        assertEquals(20f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 20f, 12.5f))
        assertEquals(30f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 20f, 30f))
        // Switched off: kept as it is.
        assertEquals(10f, PyroTriggerRule.untilMaxDelayOnSwitch(false, 10f, 30f))
        // A delay that is not finite moves nothing.
        assertEquals(10f, PyroTriggerRule.untilMaxDelayOnSwitch(true, 10f, Float.NaN))
        // Switched on with a delay later than 10 s, the channel passes as it is.
        val delay = 15f
        val max = PyroTriggerRule.untilMaxDelayOnSwitch(true, PyroTriggerRule.DEFAULT_UNTIL_MAX_DELAY_S, delay)
        assertTrue(until(delay = delay, untilMax = max))
    }

    @Test
    fun untilTexts() {
        // The predicted tilt's range runs to the tilt when it fires, as entered.
        assertEquals("The rocket accepts 1 to 20°.", PyroTriggerRule.untilTiltRangeText(20))
        assertEquals("The rocket accepts 1 to 45°.", PyroTriggerRule.untilTiltRangeText(45))
        assertEquals("The rocket accepts 1 to 1°.", PyroTriggerRule.untilTiltRangeText(0))
        assertEquals("The rocket accepts 1 to 1°.", PyroTriggerRule.untilTiltRangeText(null))
        // The max delay's runs from the delay, in the Delay field's style.
        assertEquals("The rocket accepts 1.25 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(1.25f))
        assertEquals("The rocket accepts 0 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(0f))
        assertEquals("The rocket accepts 10 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(10f))
        assertEquals("The rocket accepts 0.5 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(0.5f))
        assertEquals("The rocket accepts 60 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(60f))
        // A delay between hundredths is shown rounded up, so the number shown
        // is itself accepted.
        assertEquals("The rocket accepts 1.24 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(1.234f))
        assertTrue(PyroTriggerRule.acceptsUntilMaxDelay(1.24f, 1.234f))
        assertFalse(PyroTriggerRule.acceptsUntilMaxDelay(1.23f, 1.234f))
        // A delay the rocket refuses shows the nearest end.
        assertEquals("The rocket accepts 60 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(75f))
        assertEquals("The rocket accepts 0 to 60 s.", PyroTriggerRule.untilMaxDelayRangeText(Float.NaN))
        // The two captions: short, active, the forecast's 3 s from the rule.
        assertEquals("Fires once the tilt predicted 3 s ahead reaches this.", PyroTriggerRule.UNTIL_TILT_CAPTION)
        assertEquals("Fires at this time if the tilt never gets there.", PyroTriggerRule.UNTIL_MAX_DELAY_CAPTION)
        // The line under the ascent inputs is unchanged.
        assertEquals(
            "Fires only before apogee, and only if the rocket stays within every limit above.",
            PyroTriggerRule.ASCENT_EXPLANATION,
        )
    }

    @Test
    fun theProfileDefaultsPassEnabled() {
        // RocketProfile defaults: all time mode, at 1.0, 100.0, 0.0 and 0.0 s.
        assertFalse(
            PyroTriggerRule.anyRefused(
                listOf(
                    PyroChannelConfig(true, 0, 1f), PyroChannelConfig(true, 0, 100f),
                    PyroChannelConfig(true, 0, 0f), PyroChannelConfig(true, 0, 0f),
                ),
            ),
        )
    }

    /** Owner 2026-12-06: with delay until on, the delay is entered as a "Min
     *  time", and its line says the channel fires no sooner. Other triggers,
     *  and an ascent channel with it off, keep "Delay" / "Altitude". */
    @Test
    fun withDelayUntilOnTheDelayIsAMinTime() {
        val r = PyroTriggerRule
        assertEquals("Min time", r.valueLabel(r.MODE_TIME_AFTER_BURNOUT, untilOn = true))
        assertEquals("Min time", r.valueLabel(r.MODE_TIME_AFTER_LAUNCH, untilOn = true))
        assertEquals("Delay", r.valueLabel(r.MODE_TIME_AFTER_BURNOUT, untilOn = false))
        // A recovery channel never waits on the forecast, whatever its stored toggle says.
        assertEquals("Delay", r.valueLabel(r.MODE_TIME_AFTER_APOGEE, untilOn = true))
        assertEquals("Altitude AGL", r.valueLabel(r.MODE_ALTITUDE_ON_DESCENT, untilOn = true))

        assertEquals("Fires no sooner than this many seconds after the first burnout.",
            r.triggerHelp(r.MODE_TIME_AFTER_BURNOUT, untilOn = true))
        assertEquals("Fires no sooner than this many seconds after launch.",
            r.triggerHelp(r.MODE_TIME_AFTER_LAUNCH, untilOn = true))
        assertEquals("Fires this many seconds after launch.", r.triggerHelp(r.MODE_TIME_AFTER_LAUNCH, untilOn = false))
        assertEquals("Fires this many seconds after apogee.", r.triggerHelp(r.MODE_TIME_AFTER_APOGEE, untilOn = true))
        assertEquals("Fires when the rocket descends through this altitude (AGL).",
            r.triggerHelp(r.MODE_ALTITUDE_ON_DESCENT, untilOn = true))
    }
}

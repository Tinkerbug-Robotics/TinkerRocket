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
 * 0 to 60 s and a tilt lockout of 1 to 45 deg.
 */
class PyroTriggerRuleTest {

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
            assertFalse(PyroTriggerRule.accepts(mode, 1f, maxTiltDeg = 20), "$mode")
        }
    }

    // ── the ascent modes (staging, air start) ────────────────────────────

    @Test
    fun ascentDelay_zeroTo60SecondsIsAccepted() {
        for (mode in listOf(2, 3)) {
            for (v in listOf(0f, -0f, 0.75f, 1.25f, 30f, 60f)) {
                assertTrue(PyroTriggerRule.accepts(mode, v, maxTiltDeg = 20), "$mode $v")
            }
            // 60.001 s: past apogee on any flight; 500: a millisecond value typed as seconds.
            for (v in listOf(-0.001f, -1f, 60.001f, 61f, 120f, 500f, Float.POSITIVE_INFINITY, Float.NaN)) {
                assertFalse(PyroTriggerRule.accepts(mode, v, maxTiltDeg = 20), "$mode $v")
            }
        }
    }

    @Test
    fun ascentTilt_1To45DegreesIsAccepted() {
        for (mode in listOf(2, 3)) {
            for (t in listOf(1, 15, 20, 45)) assertTrue(PyroTriggerRule.accepts(mode, 1f, t), "$mode $t")
            // 0 is "not set" (an older app's frame); past 45 a motor drives more sideways than up.
            for (t in listOf(0, -1, 46, 90, 255)) assertFalse(PyroTriggerRule.accepts(mode, 1f, t), "$mode $t")
            // The firmware's default (no ascent settings) refuses an ascent mode.
            assertFalse(PyroTriggerRule.accepts(mode, 1f))
        }
        assertEquals(60f, PyroTriggerRule.MAX_ASCENT_DELAY_S)   // PYRO_ASCENT_MAX_DELAY_S
        assertEquals(45, PyroTriggerRule.MAX_TILT_DEG)           // PYRO_ASCENT_MAX_TILT_DEG
        assertEquals(15f, PyroTriggerRule.ASCENT_MIN_HEIGHT_M)   // PYRO_ASCENT_MIN_HEIGHT_M
        assertEquals(15f, PyroTriggerRule.ASCENT_MIN_CLIMB_MPS)  // PYRO_ASCENT_MIN_SPEED_UP_MPS
        assertEquals(20, PyroTriggerRule.DEFAULT_MAX_TILT_DEG)
    }

    @Test
    fun aRecoveryChannelNeverReadsItsTilt() {
        for (t in listOf(0, 46, 255)) {
            assertTrue(PyroTriggerRule.accepts(0, 2.5f, t), "$t")
            assertTrue(PyroTriggerRule.accepts(1, 150f, t), "$t")
        }
        // The value checks are each mode's own: 100 s is a fine apogee delay
        // and too long for an ascent one.
        assertTrue(PyroTriggerRule.accepts(0, 100f))
        assertFalse(PyroTriggerRule.accepts(2, 100f, 20))
    }

    @Test
    fun firstRefused_readsAnAscentChannelsTilt() {
        // The golden frame's four channels all pass.
        val golden = listOf(
            PyroChannelConfig(true, 0, 2.5f, 20), PyroChannelConfig(true, 1, 150f, 20),
            PyroChannelConfig(true, 3, 1.25f, 25), PyroChannelConfig(true, 2, 0.75f, 15),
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
        // A channel built without a tilt carries the profile default.
        assertEquals(20, PyroChannelConfig(true, 2, 1f).maxTiltDeg)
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
        assertEquals(
            "Staging / air start. Fires only before apogee, and only if the rocket is at least 15 m (49 ft) " +
                "above the pad and climbing at 15 m/s (49 ft/s) or more when the delay runs out. If the nose " +
                "tilts more than the max tilt from vertical at any time after launch, this channel will not " +
                "fire this flight.",
            PyroTriggerRule.ascentExplanation(imperial = false),
        )
        assertTrue(
            "at least 49 ft (15 m) above the pad and climbing at 49 ft/s (15 m/s) or more" in
                PyroTriggerRule.ascentExplanation(imperial = true),
        )
    }

    @Test
    fun triggerText_namesEachMode() {
        val alt: (Float) -> String = { "${it.toInt()}m" }
        assertEquals("2.5s after apogee", PyroTriggerRule.triggerText(0, 2.5f, alt))
        assertEquals("150m on descent", PyroTriggerRule.triggerText(1, 150f, alt))
        assertEquals("0.75s after launch", PyroTriggerRule.triggerText(2, 0.75f, alt))
        assertEquals("1.25s after burnout", PyroTriggerRule.triggerText(3, 1.25f, alt))
        assertTrue(PyroTriggerRule.isAscent(2) && PyroTriggerRule.isAscent(3))
        assertFalse(PyroTriggerRule.isAscent(0) || PyroTriggerRule.isAscent(1))
        assertTrue(PyroTriggerRule.isTime(0) && PyroTriggerRule.isTime(2) && PyroTriggerRule.isTime(3))
        assertFalse(PyroTriggerRule.isTime(1))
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
            "Pyro settings not sent: channel 3's trigger is outside what the rocket accepts, " +
                "so it kept its own. Everything else was sent.",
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
}

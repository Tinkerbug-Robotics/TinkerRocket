package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlin.math.abs
import kotlin.math.hypot

/**
 * What a rocket would refuse (docs/plans/rockets-and-devices.md).  Sent a value
 * outside its limits, the flight computer keeps the one it has and says so
 * nowhere the app can rely on.  So the app asks here first, and does not send
 * it.  iOS twin: SettingsLimits.swift.
 *
 * The limits are the firmware's.  They are written down once, in
 * tests_cpp/fixtures/app_behavior/settings_limits.json: both apps are tested
 * against it, and a firmware test puts the same values to the firmware's checks.
 */
public object SettingsLimits {

    /**
     * Why a rocket would refuse [settings]' values for [g], in the words of
     * the settings screen; null when it takes them.  A number that is not
     * finite is refused as one out of range is.  Null, too, for the switches
     * and choices from a list, and for the pyro channels, which have a rule of
     * their own ([PyroTriggerRule]): [refuses] covers those.
     */
    public fun refusal(g: ConfigGroup, settings: RocketProfile): String? = when (g) {
        ConfigGroup.SERVO -> servo(settings)
        ConfigGroup.PID -> pid(settings)
        ConfigGroup.ROLL_CONTROL -> rollControl(settings)
        ConfigGroup.ROLL_PROFILE -> rollProfile(settings.rollWaypoints)
        ConfigGroup.FLIGHT_STABILIZATION -> flightStabilization(settings)
        ConfigGroup.ANTENNA_OFFSET ->
            if (settings.antennaOffset.isSendable) null else "Board X, Y and Z must be within 2000 mm either way"
        ConfigGroup.SERVO_ENABLE, ConfigGroup.GAIN_SCHEDULE, ConfigGroup.FIN_LAYOUT, ConfigGroup.CAMERA,
        ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.BATTERY,
        ConfigGroup.PYRO,
        -> null
    }

    /** Whether a rocket would refuse [settings]' values for [g], the pyro channels included. */
    public fun refuses(g: ConfigGroup, settings: RocketProfile): Boolean =
        if (g == ConfigGroup.PYRO) PyroTriggerRule.anyRefused(settings.pyroChannels) else refusal(g, settings) != null

    /** What the app says of settings it does not send; null when the rocket takes them. */
    public fun notSentText(g: ConfigGroup, settings: RocketProfile): String? =
        if (g == ConfigGroup.PYRO) {
            PyroTriggerRule.firstRefused(settings.pyroChannels)?.let(PyroTriggerRule::notSentText)
        } else {
            refusal(g, settings)?.let { "${ConfigGroups.label(g)} not sent: $it. Change it in the rocket's settings." }
        }

    /** A group of a rocket's settings that the app does not send, and [why] ([notSentText]). */
    public data class NotSent(val group: ConfigGroup, val why: String)

    /**
     * Of [groups], those whose values in [settings] a rocket would refuse, in
     * the order the app says them: the pyro channels first, then as in the
     * table.  The texts about what a board is or will be sent take this list,
     * and no screen works a refusal out by itself.
     */
    public fun notSent(groups: Set<ConfigGroup>, settings: RocketProfile): List<NotSent> =
        (setOf(ConfigGroup.PYRO) + ConfigGroup.entries).filter { it in groups }
            .mapNotNull { g -> notSentText(g, settings)?.let { NotSent(g, it) } }

    /** The same in the settings themselves, under the values of [g]; the pyro channels have lines of their own. */
    public fun refusedText(g: ConfigGroup, settings: RocketProfile): String? =
        refusal(g, settings)?.let { "${it.replaceFirstChar(Char::uppercaseChar)}. Not sent until it is changed." }

    // ── The groups ───────────────────────────────────────────────────────
    // `!(…)` rather than the opposite comparison: a NaN is in no range.

    private fun servo(s: RocketProfile): String? = when {
        s.servoHz !in 40..400 -> "Frequency must be 40 to 400 Hz"
        s.servoMinUs < 500 || s.servoMaxUs > 2500 || s.servoMaxUs - s.servoMinUs < 200 ->
            "Min Pulse and Max Pulse must be 500 to 2500 µs, and at least 200 µs apart"
        !(s.finTravelDeg.isFinite() && s.finTravelDeg >= 2f) -> "Fin Travel must be at least 2°"
        else -> null
    }

    private fun pid(s: RocketProfile): String? = when {
        listOf(s.pidKp, s.pidKi, s.pidKd).any { !(it.isFinite() && it >= 0f) } -> "Kp, Ki and Kd can't be below 0"
        !(s.pidMinCmd >= -90f && s.pidMinCmd < 0f && s.pidMaxCmd > 0f && s.pidMaxCmd <= 90f) ->
            "Min Deflection must be below 0 and Max Deflection above 0, up to 90° each way"
        else -> null
    }

    private fun rollControl(s: RocketProfile): String? = when {
        !aboveZero(s.rateCapDps, upTo = 2000f) -> "Rate Cap must be above 0, up to 2000°/s"
        !aboveZero(s.kpAngle, upTo = 100f) -> "Angle Gain must be above 0, up to 100"
        s.integralSepThreshold !in 0f..2000f -> "Anti-Windup must be 0 to 2000°/s"
        s.rollMinSpeedMps !in 0f..300f -> "Activation Speed must be 0 to 300 m/s"
        else -> null
    }

    /** One waypoint after the other, as the flight computer checks them. */
    private fun rollProfile(waypoints: List<ProfileRollWaypoint>): String? {
        if (waypoints.size > 8) return "it can have 8 waypoints at most"
        var last = 0f
        for (w in waypoints) {
            if (w.timeSeconds !in last..600f) {
                return "each Time must be 0 to 600 s, and not before the one above it"
            }
            if (!(abs(w.angleDeg) <= 720f)) return "each Angle must be within 720° either way"
            last = w.timeSeconds
        }
        return null
    }

    private fun flightStabilization(s: RocketProfile): String? = when {
        !aboveZero(s.pnNavGain, upTo = 20f) -> "Nav Gain must be above 0, up to 20"
        !aboveZero(s.pnMaxAccel, upTo = 200f) -> "Max Accel must be above 0, up to 200 m/s²"
        !aboveZero(s.pnAccelToFin, upTo = 100f) -> "Accel→Fin must be above 0, up to 100"
        !aboveZero(s.pnMaxFinDeg, upTo = 60f) -> "Max Fin must be above 0, up to 60°"
        s.pnMinSpeed !in 0f..200f -> "Min Speed must be 0 to 200 m/s"
        !aboveZero(s.pnKpPos, upTo = 10f) -> "Pos Gain must be above 0, up to 10"
        !aboveZero(s.pnKdVel, upTo = 10f) -> "Vel Gain must be above 0, up to 10"
        !aboveZero(s.pnTargetAltM, upTo = Float.MAX_VALUE) -> "Target Altitude must be above 0"
        s.pnFlightStabilizationLaw !in 0..1 || s.pnTargetMode !in 0..1 ->
            "its flight stabilization law or target is not one the rocket knows"
        !aboveZero(s.pnTiltLimitBoostDeg, upTo = 60f) || !aboveZero(s.pnTiltLimitCoastDeg, upTo = 60f) ->
            "the tilt limits must be above 0, up to 60°"
        s.pnGainFallSpeed != 0f && s.pnGainFallSpeed !in 20f..400f ->
            "Gain Falls Above must be 0 (off), or 20 to 400 m/s"
        s.pnRateDamp !in 0f..200f -> "Rate Damping must be 0 to 200"
        s.pnBoostTilt !in 0f..200f -> "Boost Tilt Hold must be 0 to 200"
        s.pnFinPulseDeg !in 0f..15f -> "Fin Pulses must be 0 to 15°"
        // The aim point is read only by the point target.
        s.pnTargetMode == 1 && !(hypot(s.pnTargetE, s.pnTargetN) <= 100f) ->
            "the aim point must be within 100 m of the pad"
        else -> null
    }

    private fun aboveZero(v: Float, upTo: Float): Boolean = v > 0f && v <= upTo
}

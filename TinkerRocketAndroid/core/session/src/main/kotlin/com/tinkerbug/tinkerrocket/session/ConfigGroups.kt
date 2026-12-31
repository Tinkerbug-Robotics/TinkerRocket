package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RollWaypoint
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlinx.serialization.json.JsonArray
import kotlinx.serialization.json.JsonElement
import kotlinx.serialization.json.JsonPrimitive
import java.math.BigDecimal
import java.math.RoundingMode

/**
 * Per config group: which [RocketProfile] fields it carries, compared, copied
 * and sent as one (docs/plans/rockets-and-devices.md, "Config groups").  One
 * group per configuration command; the same raw names on iOS.  Calibrations
 * are not a group: they belong to the board, not to the rocket.
 *
 * Every field of the spec's table is in its group in [same], [sameOnWire],
 * [copy] and [frame]; the tests walk each one.  A field added to the settings
 * and left out here is one an edit never sends.
 */
public object ConfigGroups {

    /** The groups that apply to a board of [family] ([appliesTo]), in table order. */
    public fun applyingTo(family: BoardFamily?): Set<ConfigGroup> =
        ConfigGroup.entries.filter { it.appliesTo(family) }.toSet()

    /** What the screens call it: "Waiting to send: Pyro, PID gains". */
    public fun label(g: ConfigGroup): String = when (g) {
        ConfigGroup.SERVO -> "Servo"
        ConfigGroup.PID -> "PID gains"
        ConfigGroup.SERVO_ENABLE -> "Servo control"
        ConfigGroup.GAIN_SCHEDULE -> "Gain schedule"
        ConfigGroup.ROLL_CONTROL -> "Roll control"
        ConfigGroup.ROLL_PROFILE -> "Roll profile"
        ConfigGroup.FLIGHT_STABILIZATION -> "Flight stabilization"
        ConfigGroup.FIN_LAYOUT -> "Fin layout"
        ConfigGroup.CAMERA -> "Camera"
        ConfigGroup.IMU_ORIENT -> "IMU mounting"
        ConfigGroup.IMU_RATE -> "IMU rate"
        ConfigGroup.GNSS_LOG -> "GNSS log"
        ConfigGroup.ANTENNA_OFFSET -> "GNSS antenna offset"
        ConfigGroup.BATTERY -> "Battery type"
        ConfigGroup.PYRO -> "Pyro"
    }

    /** [groups]' [label]s in table order: "PID gains, Pyro". */
    public fun labels(groups: Collection<ConfigGroup>): String =
        ConfigGroup.entries.filter { it in groups }.joinToString { label(it) }

    /**
     * True when [a] and [b] hold exactly the same values for every field of
     * [g]: false is what an edit changed.
     */
    public fun same(a: RocketProfile, b: RocketProfile, g: ConfigGroup): Boolean = when (g) {
        ConfigGroup.SERVO ->
            a.servoBias1 == b.servoBias1 && a.servoBias2 == b.servoBias2 &&
                a.servoBias3 == b.servoBias3 && a.servoBias4 == b.servoBias4 &&
                a.servoHz == b.servoHz && a.servoMinUs == b.servoMinUs &&
                a.servoMaxUs == b.servoMaxUs && a.finTravelDeg == b.finTravelDeg
        ConfigGroup.PID ->
            a.pidKp == b.pidKp && a.pidKi == b.pidKi && a.pidKd == b.pidKd &&
                a.pidMinCmd == b.pidMinCmd && a.pidMaxCmd == b.pidMaxCmd
        ConfigGroup.SERVO_ENABLE -> a.servoControlEnabled == b.servoControlEnabled
        ConfigGroup.GAIN_SCHEDULE -> a.gainScheduleEnabled == b.gainScheduleEnabled
        ConfigGroup.ROLL_CONTROL ->
            a.useAngleControl == b.useAngleControl && a.rollDelayMs == b.rollDelayMs &&
                a.rateCapDps == b.rateCapDps && a.kpAngle == b.kpAngle &&
                a.integralSepThreshold == b.integralSepThreshold &&
                a.rollMinSpeedMps == b.rollMinSpeedMps
        // The waypoints' ids are bookkeeping, and their mode is never sent.
        ConfigGroup.ROLL_PROFILE ->
            a.rollWaypoints.map { it.timeSeconds to it.angleDeg } ==
                b.rollWaypoints.map { it.timeSeconds to it.angleDeg }
        ConfigGroup.FLIGHT_STABILIZATION ->
            a.flightStabilizationEnabled == b.flightStabilizationEnabled &&
                a.pnNavGain == b.pnNavGain && a.pnMaxAccel == b.pnMaxAccel &&
                a.pnAccelToFin == b.pnAccelToFin && a.pnMaxFinDeg == b.pnMaxFinDeg &&
                a.pnMinSpeed == b.pnMinSpeed && a.pnCoastDelayMs == b.pnCoastDelayMs &&
                a.pnTargetAltM == b.pnTargetAltM && a.pnTargetMode == b.pnTargetMode &&
                a.pnTargetE == b.pnTargetE && a.pnTargetN == b.pnTargetN &&
                a.pnKpPos == b.pnKpPos && a.pnKdVel == b.pnKdVel &&
                a.pnFlightStabilizationLaw == b.pnFlightStabilizationLaw &&
                a.pnTiltLimitBoostDeg == b.pnTiltLimitBoostDeg &&
                a.pnTiltLimitCoastDeg == b.pnTiltLimitCoastDeg &&
                a.pnGainFallSpeed == b.pnGainFallSpeed && a.pnRateDamp == b.pnRateDamp &&
                a.pnBoostTilt == b.pnBoostTilt && a.pnFinPulseDeg == b.pnFinPulseDeg
        ConfigGroup.FIN_LAYOUT ->
            a.finRingMode == b.finRingMode && a.finServoAtSlot == b.finServoAtSlot &&
                a.finReverse == b.finReverse && a.finRollReverse == b.finRollReverse
        ConfigGroup.CAMERA -> a.cameraType == b.cameraType
        ConfigGroup.IMU_ORIENT -> a.imuOrientSetting == b.imuOrientSetting
        ConfigGroup.IMU_RATE -> a.imuRateHz == b.imuRateHz
        ConfigGroup.GNSS_LOG -> a.gnssLogSetting == b.gnssLogSetting
        ConfigGroup.ANTENNA_OFFSET ->
            a.antennaOffsetKnown == b.antennaOffsetKnown && a.antennaXMm == b.antennaXMm &&
                a.antennaYMm == b.antennaYMm && a.antennaZMm == b.antennaZMm
        ConfigGroup.BATTERY -> a.batteryType == b.batteryType
        ConfigGroup.PYRO -> a.pyroChannels == b.pyroChannels
    }

    /**
     * True when a board reports [a]'s and [b]'s values for [g] alike: equal at
     * the precision they cross the wire at, so a Kp of 0.12 does not differ
     * from a board reporting 0.1200 at every connect.  False is what a report
     * changed.
     */
    public fun sameOnWire(a: RocketProfile, b: RocketProfile, g: ConfigGroup): Boolean = when (g) {
        ConfigGroup.SERVO ->
            a.servoBias1 == b.servoBias1 && a.servoBias2 == b.servoBias2 &&
                a.servoBias3 == b.servoBias3 && a.servoBias4 == b.servoBias4 &&
                a.servoHz == b.servoHz && a.servoMinUs == b.servoMinUs &&
                a.servoMaxUs == b.servoMaxUs && sameOnWire(a.finTravelDeg, b.finTravelDeg, 2)
        ConfigGroup.PID ->
            sameOnWire(a.pidKp, b.pidKp, 4) && sameOnWire(a.pidKi, b.pidKi, 4) &&
                sameOnWire(a.pidKd, b.pidKd, 4) &&
                sameOnWire(a.pidMinCmd, b.pidMinCmd, 1) && sameOnWire(a.pidMaxCmd, b.pidMaxCmd, 1)
        ConfigGroup.ROLL_CONTROL ->
            a.useAngleControl == b.useAngleControl && a.rollDelayMs == b.rollDelayMs &&
                sameOnWire(a.rollMinSpeedMps, b.rollMinSpeedMps, 1) &&
                sameOnWire(a.rateCapDps, b.rateCapDps, 1) && sameOnWire(a.kpAngle, b.kpAngle, 2) &&
                sameOnWire(a.integralSepThreshold, b.integralSepThreshold, 1)
        ConfigGroup.ROLL_PROFILE ->
            a.rollWaypoints.size == b.rollWaypoints.size &&
                a.rollWaypoints.zip(b.rollWaypoints).all { (x, y) ->
                    sameOnWire(x.timeSeconds, y.timeSeconds, 2) && sameOnWire(x.angleDeg, y.angleDeg, 1)
                }
        ConfigGroup.FLIGHT_STABILIZATION ->
            a.flightStabilizationEnabled == b.flightStabilizationEnabled &&
                sameOnWire(a.pnNavGain, b.pnNavGain, 2) && sameOnWire(a.pnMaxAccel, b.pnMaxAccel, 1) &&
                sameOnWire(a.pnAccelToFin, b.pnAccelToFin, 2) && sameOnWire(a.pnMaxFinDeg, b.pnMaxFinDeg, 1) &&
                sameOnWire(a.pnMinSpeed, b.pnMinSpeed, 1) && a.pnCoastDelayMs == b.pnCoastDelayMs &&
                sameOnWire(a.pnTargetAltM, b.pnTargetAltM, 1) && a.pnTargetMode == b.pnTargetMode &&
                sameOnWire(a.pnTargetE, b.pnTargetE, 1) && sameOnWire(a.pnTargetN, b.pnTargetN, 1) &&
                sameOnWire(a.pnKpPos, b.pnKpPos, 2) && sameOnWire(a.pnKdVel, b.pnKdVel, 2) &&
                a.pnFlightStabilizationLaw == b.pnFlightStabilizationLaw &&
                sameOnWire(a.pnTiltLimitBoostDeg, b.pnTiltLimitBoostDeg, 1) &&
                sameOnWire(a.pnTiltLimitCoastDeg, b.pnTiltLimitCoastDeg, 1) &&
                sameOnWire(a.pnGainFallSpeed, b.pnGainFallSpeed, 1) &&
                sameOnWire(a.pnRateDamp, b.pnRateDamp, 1) && sameOnWire(a.pnBoostTilt, b.pnBoostTilt, 1) &&
                sameOnWire(a.pnFinPulseDeg, b.pnFinPulseDeg, 1)
        ConfigGroup.PYRO -> a.pyroChannels.zip(b.pyroChannels).all { (x, y) -> sameOnWire(x, y) }
        ConfigGroup.SERVO_ENABLE, ConfigGroup.GAIN_SCHEDULE, ConfigGroup.FIN_LAYOUT, ConfigGroup.CAMERA,
        ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.ANTENNA_OFFSET,
        ConfigGroup.BATTERY,
        -> same(a, b, g)
    }

    /**
     * An ascent channel's delay has 2 decimals.  Its limits and floors come
     * back only for an ascent mode, delay until's two values only while it is
     * on: a rocket never reads the rest, so they are no difference.
     */
    private fun sameOnWire(a: PyroChannelConfig, b: PyroChannelConfig): Boolean {
        val ascent = PyroTriggerRule.isAscent(a.mode)
        if (a.enabled != b.enabled || a.mode != b.mode) return false
        if (!sameOnWire(a.value, b.value, if (ascent) 2 else 1)) return false
        return !ascent || sameLimits(asReported(a), asReported(b))
    }

    private fun sameLimits(a: PyroChannelConfig, b: PyroChannelConfig): Boolean =
        a.maxTiltDeg == b.maxTiltDeg && a.maxTiltEverDeg == b.maxTiltEverDeg &&
            sameOnWire(a.minHeightM, b.minHeightM, 1) && sameOnWire(a.minClimbMps, b.minClimbMps, 1) &&
            a.untilTiltOn == b.untilTiltOn &&
            (!a.untilTiltOn || a.untilTiltDeg == b.untilTiltDeg &&
                sameOnWire(reportedMaxDelay(a), reportedMaxDelay(b), 2))

    /**
     * An ascent channel with its limits as a rocket reports them.  A 0 in one
     * is "not given" to it, and it reports what it goes by instead
     * (PyroConfigGate.h); a predicted tilt of 0 is delay until switched off.
     * A height or climb rate below 0.05 is reported as 0, so it counts as one.
     * Only a channel that is off is sent a 0: with it on, the app refuses the
     * channel ([PyroTriggerRule]), and no report is the same.
     */
    private fun asReported(ch: PyroChannelConfig): PyroChannelConfig =
        if (ch.enabled) ch else ch.copy(
            maxTiltEverDeg = if (ch.maxTiltEverDeg != 0) ch.maxTiltEverDeg else ch.maxTiltDeg,
            minHeightM =
                if (sameOnWire(ch.minHeightM, 0f, 1)) PyroTriggerRule.DEFAULT_ASCENT_MIN_HEIGHT_M else ch.minHeightM,
            minClimbMps =
                if (sameOnWire(ch.minClimbMps, 0f, 1)) PyroTriggerRule.DEFAULT_ASCENT_MIN_CLIMB_MPS else ch.minClimbMps,
            untilTiltOn = ch.untilTiltOn && ch.untilTiltDeg != 0,
        )

    /**
     * An ascent channel's max delay as the board works it out for its report:
     * from the whole milliseconds it was sent.  Rounded from the seconds here,
     * a delay with three decimals can come out 0.01 s off.
     */
    private fun reportedMaxDelay(ch: PyroChannelConfig): Float = ch.wireUntilMaxMs * 0.001f

    /** Equal once both are rounded to the [decimals] the readback JSON has. */
    public fun sameOnWire(a: Float, b: Float, decimals: Int): Boolean =
        a == b || a.isFinite() && b.isFinite() && quantise(a, decimals) == quantise(b, decimals)

    /**
     * #1090: the firmware's own serialisation, exactly —
     * `snprintf("%.*f", decimals, (double)v)`, which rounds ties to even
     * on the value's exact binary expansion. `String.format("%.1f", …)`
     * rounds ties UP (-20.25f -> "-20.3" where C gives "-20.2"), so it
     * cannot be used here; BigDecimal over the widened Double sees the
     * same bits the firmware's printf does. Same helper shape
     * CsvGenerator.formatFixed already uses for the same reason.
     */
    private fun quantise(v: Float, decimals: Int): BigDecimal =
        BigDecimal(v.toDouble()).setScale(decimals, RoundingMode.HALF_EVEN)

    /** [to] with every field of [g] taken from [from]; nothing else changes. */
    public fun copy(g: ConfigGroup, from: RocketProfile, to: RocketProfile): RocketProfile = when (g) {
        ConfigGroup.SERVO -> to.copy(
            servoBias1 = from.servoBias1, servoBias2 = from.servoBias2,
            servoBias3 = from.servoBias3, servoBias4 = from.servoBias4,
            servoHz = from.servoHz, servoMinUs = from.servoMinUs, servoMaxUs = from.servoMaxUs,
            finTravelDeg = from.finTravelDeg,
        )
        ConfigGroup.PID -> to.copy(
            pidKp = from.pidKp, pidKi = from.pidKi, pidKd = from.pidKd,
            pidMinCmd = from.pidMinCmd, pidMaxCmd = from.pidMaxCmd,
        )
        ConfigGroup.SERVO_ENABLE -> to.copy(servoControlEnabled = from.servoControlEnabled)
        ConfigGroup.GAIN_SCHEDULE -> to.copy(gainScheduleEnabled = from.gainScheduleEnabled)
        ConfigGroup.ROLL_CONTROL -> to.copy(
            useAngleControl = from.useAngleControl, rollDelayMs = from.rollDelayMs,
            rateCapDps = from.rateCapDps, kpAngle = from.kpAngle,
            integralSepThreshold = from.integralSepThreshold,
            rollMinSpeedMps = from.rollMinSpeedMps,
        )
        ConfigGroup.ROLL_PROFILE -> to.copy(rollWaypoints = from.rollWaypoints)
        ConfigGroup.FLIGHT_STABILIZATION -> to.copy(
            flightStabilizationEnabled = from.flightStabilizationEnabled,
            pnNavGain = from.pnNavGain, pnMaxAccel = from.pnMaxAccel,
            pnAccelToFin = from.pnAccelToFin, pnMaxFinDeg = from.pnMaxFinDeg,
            pnMinSpeed = from.pnMinSpeed, pnCoastDelayMs = from.pnCoastDelayMs,
            pnTargetAltM = from.pnTargetAltM, pnTargetMode = from.pnTargetMode,
            pnTargetE = from.pnTargetE, pnTargetN = from.pnTargetN,
            pnKpPos = from.pnKpPos, pnKdVel = from.pnKdVel,
            pnFlightStabilizationLaw = from.pnFlightStabilizationLaw,
            pnTiltLimitBoostDeg = from.pnTiltLimitBoostDeg,
            pnTiltLimitCoastDeg = from.pnTiltLimitCoastDeg,
            pnGainFallSpeed = from.pnGainFallSpeed, pnRateDamp = from.pnRateDamp,
            pnBoostTilt = from.pnBoostTilt, pnFinPulseDeg = from.pnFinPulseDeg,
        )
        ConfigGroup.FIN_LAYOUT -> to.copy(
            finRingMode = from.finRingMode, finServoAtSlot = from.finServoAtSlot,
            finReverse = from.finReverse, finRollReverse = from.finRollReverse,
        )
        ConfigGroup.CAMERA -> to.copy(cameraType = from.cameraType)
        ConfigGroup.IMU_ORIENT -> to.copy(imuOrientSetting = from.imuOrientSetting)
        ConfigGroup.IMU_RATE -> to.copy(imuRateHz = from.imuRateHz)
        ConfigGroup.GNSS_LOG -> to.copy(gnssLogSetting = from.gnssLogSetting)
        ConfigGroup.ANTENNA_OFFSET -> to.copy(
            antennaOffsetKnown = from.antennaOffsetKnown, antennaXMm = from.antennaXMm,
            antennaYMm = from.antennaYMm, antennaZMm = from.antennaZMm,
        )
        ConfigGroup.BATTERY -> to.copy(batteryType = from.batteryType)
        ConfigGroup.PYRO -> to.withPyroChannels(from.pyroChannels)
    }

    /** The groups that are not the [same] in [a] and [b]: what an edit changed. */
    public fun changed(a: RocketProfile, b: RocketProfile): Set<ConfigGroup> =
        ConfigGroup.entries.filterNot { same(a, b, it) }.toSet()

    /**
     * The command that carries [p]'s values for [g]; null when the rocket
     * would refuse them ([SettingsLimits]) and keep what it holds.
     */
    public fun frame(g: ConfigGroup, p: RocketProfile): ByteArray? =
        if (SettingsLimits.refuses(g, p)) null else command(g, p)

    private fun command(g: ConfigGroup, p: RocketProfile): ByteArray? = when (g) {
        ConfigGroup.SERVO -> Commands.servoConfig(
            biasesUs = listOf(p.servoBias1, p.servoBias2, p.servoBias3, p.servoBias4),
            hz = p.servoHz, minUs = p.servoMinUs, maxUs = p.servoMaxUs,
            finMinDeg = p.finMinDeg, finMaxDeg = p.finMaxDeg,
        )
        ConfigGroup.PID -> Commands.pidConfig(
            kp = p.pidKp, ki = p.pidKi, kd = p.pidKd,
            minCmd = p.pidMinCmd, maxCmd = p.pidMaxCmd,
        )
        ConfigGroup.SERVO_ENABLE -> Commands.servoEnable(p.servoControlEnabled)
        ConfigGroup.GAIN_SCHEDULE -> Commands.gainScheduleEnable(p.gainScheduleEnabled)
        ConfigGroup.ROLL_CONTROL -> Commands.rollControlConfig(
            useAngleControl = p.useAngleControl,
            rollDelayMs = p.rollDelayMs,
            rateCapDps = p.rateCapDps,
            kpAngle = p.kpAngle,
            integralSepThreshold = p.integralSepThreshold,
            rollMinSpeedMps = p.rollMinSpeedMps,
        )
        // mode byte is legacy wire (pre-v4); always .angle = 0.
        ConfigGroup.ROLL_PROFILE -> Commands.rollProfile(
            p.rollWaypoints.map { RollWaypoint(timeS = it.timeSeconds, angleDeg = it.angleDeg, mode = 0) },
        )
        ConfigGroup.FLIGHT_STABILIZATION -> Commands.flightStabilizationConfig(
            enabled = p.flightStabilizationEnabled,
            navGain = p.pnNavGain, maxAccel = p.pnMaxAccel,
            accelToFin = p.pnAccelToFin, maxFinDeg = p.pnMaxFinDeg,
            minSpeed = p.pnMinSpeed,
            coastDelayMs = p.pnCoastDelayMs, targetMode = p.pnTargetMode,
            targetE = p.pnTargetE, targetN = p.pnTargetN,
            targetAlt = p.pnTargetAltM,
            kpPos = p.pnKpPos, kdVel = p.pnKdVel,
            flightStabilizationLaw = p.pnFlightStabilizationLaw,
            tiltLimitBoostDeg = p.pnTiltLimitBoostDeg,
            tiltLimitCoastDeg = p.pnTiltLimitCoastDeg,
            gainFallSpeed = p.pnGainFallSpeed, rateDamp = p.pnRateDamp,
            boostTilt = p.pnBoostTilt, finPulseDeg = p.pnFinPulseDeg,
        )
        ConfigGroup.FIN_LAYOUT -> Commands.finConfig(
            ringMode = p.finRingMode,
            servoAtSlot = p.finServoAtSlot,
            reverse = p.finReverse,
            rollReverse = p.finRollReverse,
        )
        ConfigGroup.CAMERA -> Commands.cameraConfig(p.cameraType)
        ConfigGroup.IMU_ORIENT -> Commands.imuOrient(p.imuOrientSetting)
        ConfigGroup.IMU_RATE -> Commands.imuRate(p.imuRateHz)
        // An out computer without cmd 79 ignores it, one without cmd 81 the
        // offset, and one without cmd 88 the battery type.
        ConfigGroup.GNSS_LOG -> Commands.gnssLog(p.gnssLogSetting)
        ConfigGroup.ANTENNA_OFFSET -> Commands.antennaOffset(p.antennaOffset)
        ConfigGroup.BATTERY -> Commands.batteryType(p.batteryType)
        // The ascent settings ride along whatever a channel's mode (cmd 34's
        // tail); the rule and the rocket read them only for an ascent mode,
        // and delay until only while it is on (off, the frame carries 0 and 0).
        ConfigGroup.PYRO -> Commands.pyroConfig(p.pyroChannels)
    }

    /** [groups] as the settings and board files hold them: stored names in table order. */
    internal fun toJson(groups: Set<ConfigGroup>): JsonArray =
        JsonArray(ConfigGroup.entries.filter { it in groups }.map { JsonPrimitive(it.storedName) })

    /** A name this build does not know is dropped: it holds no value for that group either. */
    internal fun fromJson(names: JsonElement?): Set<ConfigGroup> {
        val known = (names as? JsonArray)?.mapNotNull { (it as? JsonPrimitive)?.takeIf { p -> p.isString }?.content }
        return ConfigGroup.entries.filter { it.storedName in known.orEmpty() }.toSet()
    }
}

/**
 * Whether this group's settings mean anything on a board of [family], whatever
 * the app edition.  A Beetle has no servos, no camera port and a built-in
 * antenna; its firmware stores and reports those values all the same, and they
 * must not become a rocket's.  Every group applies to a board whose family is
 * not known.
 */
public fun ConfigGroup.appliesTo(family: BoardFamily?): Boolean = when (this) {
    ConfigGroup.IMU_ORIENT, ConfigGroup.IMU_RATE, ConfigGroup.GNSS_LOG, ConfigGroup.BATTERY, ConfigGroup.PYRO -> true
    ConfigGroup.SERVO, ConfigGroup.PID, ConfigGroup.SERVO_ENABLE, ConfigGroup.GAIN_SCHEDULE,
    ConfigGroup.ROLL_CONTROL, ConfigGroup.ROLL_PROFILE, ConfigGroup.FLIGHT_STABILIZATION, ConfigGroup.FIN_LAYOUT,
    ConfigGroup.CAMERA, ConfigGroup.ANTENNA_OFFSET,
    -> family != BoardFamily.BEETLE
}

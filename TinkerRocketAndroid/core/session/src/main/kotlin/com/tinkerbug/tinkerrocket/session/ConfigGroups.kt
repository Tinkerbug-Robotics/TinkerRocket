package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup

/**
 * Per config group: which [RocketProfile] fields it carries, compared and
 * copied as one (docs/plans/rockets-and-devices.md, "Config groups").  One
 * group per configuration command; the same raw names on iOS.  Calibrations
 * are not a group: they keep their own board-tagged rule.
 *
 * Every field of the spec's table is listed here exactly once; the tests walk
 * each one.  A field added to the profile and sent by a command must be added
 * to its group, or an offline edit of it is never queued.
 */
public object ConfigGroups {

    /** Words for "Sent changes made offline: Pyro, PID". */
    public fun label(g: ConfigGroup): String = when (g) {
        ConfigGroup.SERVO -> "Servo"
        ConfigGroup.PID -> "PID"
        ConfigGroup.SERVO_ENABLE -> "Servo control"
        ConfigGroup.GAIN_SCHEDULE -> "Gain schedule"
        ConfigGroup.ROLL_CONTROL -> "Roll control"
        ConfigGroup.ROLL_PROFILE -> "Roll profile"
        ConfigGroup.FLIGHT_STABILIZATION -> "Flight stabilization"
        ConfigGroup.FIN_LAYOUT -> "Fin layout"
        ConfigGroup.CAMERA -> "Camera"
        ConfigGroup.IMU_ORIENT -> "IMU orientation"
        ConfigGroup.IMU_RATE -> "IMU rate"
        ConfigGroup.GNSS_LOG -> "GNSS log"
        ConfigGroup.ANTENNA_OFFSET -> "GNSS antenna offset"
        ConfigGroup.PYRO -> "Pyro"
    }

    /** True when [a] and [b] hold the same values for every field of [g]. */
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
        // The waypoints' ids are bookkeeping, not settings.
        ConfigGroup.ROLL_PROFILE ->
            a.rollWaypoints.map { Triple(it.timeSeconds, it.angleDeg, it.mode) } ==
                b.rollWaypoints.map { Triple(it.timeSeconds, it.angleDeg, it.mode) }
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
                a.pnTiltLimitCoastDeg == b.pnTiltLimitCoastDeg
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
        ConfigGroup.PYRO ->
            a.pyro1Enabled == b.pyro1Enabled && a.pyro1TriggerMode == b.pyro1TriggerMode &&
                a.pyro1TriggerValue == b.pyro1TriggerValue &&
                a.pyro2Enabled == b.pyro2Enabled && a.pyro2TriggerMode == b.pyro2TriggerMode &&
                a.pyro2TriggerValue == b.pyro2TriggerValue &&
                a.pyro3Enabled == b.pyro3Enabled && a.pyro3TriggerMode == b.pyro3TriggerMode &&
                a.pyro3TriggerValue == b.pyro3TriggerValue &&
                a.pyro4Enabled == b.pyro4Enabled && a.pyro4TriggerMode == b.pyro4TriggerMode &&
                a.pyro4TriggerValue == b.pyro4TriggerValue &&
                a.pyro1MaxTiltDeg == b.pyro1MaxTiltDeg && a.pyro2MaxTiltDeg == b.pyro2MaxTiltDeg &&
                a.pyro3MaxTiltDeg == b.pyro3MaxTiltDeg && a.pyro4MaxTiltDeg == b.pyro4MaxTiltDeg &&
                a.pyro1MaxTiltEverDeg == b.pyro1MaxTiltEverDeg && a.pyro2MaxTiltEverDeg == b.pyro2MaxTiltEverDeg &&
                a.pyro3MaxTiltEverDeg == b.pyro3MaxTiltEverDeg && a.pyro4MaxTiltEverDeg == b.pyro4MaxTiltEverDeg &&
                a.pyro1MinHeightM == b.pyro1MinHeightM && a.pyro2MinHeightM == b.pyro2MinHeightM &&
                a.pyro3MinHeightM == b.pyro3MinHeightM && a.pyro4MinHeightM == b.pyro4MinHeightM &&
                a.pyro1MinClimbMps == b.pyro1MinClimbMps && a.pyro2MinClimbMps == b.pyro2MinClimbMps &&
                a.pyro3MinClimbMps == b.pyro3MinClimbMps && a.pyro4MinClimbMps == b.pyro4MinClimbMps &&
                a.pyro1UntilTiltOn == b.pyro1UntilTiltOn && a.pyro2UntilTiltOn == b.pyro2UntilTiltOn &&
                a.pyro3UntilTiltOn == b.pyro3UntilTiltOn && a.pyro4UntilTiltOn == b.pyro4UntilTiltOn &&
                a.pyro1UntilTiltDeg == b.pyro1UntilTiltDeg && a.pyro2UntilTiltDeg == b.pyro2UntilTiltDeg &&
                a.pyro3UntilTiltDeg == b.pyro3UntilTiltDeg && a.pyro4UntilTiltDeg == b.pyro4UntilTiltDeg &&
                a.pyro1UntilMaxDelayS == b.pyro1UntilMaxDelayS && a.pyro2UntilMaxDelayS == b.pyro2UntilMaxDelayS &&
                a.pyro3UntilMaxDelayS == b.pyro3UntilMaxDelayS && a.pyro4UntilMaxDelayS == b.pyro4UntilMaxDelayS
    }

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
        ConfigGroup.PYRO -> to.copy(
            pyro1Enabled = from.pyro1Enabled, pyro1TriggerMode = from.pyro1TriggerMode,
            pyro1TriggerValue = from.pyro1TriggerValue,
            pyro2Enabled = from.pyro2Enabled, pyro2TriggerMode = from.pyro2TriggerMode,
            pyro2TriggerValue = from.pyro2TriggerValue,
            pyro3Enabled = from.pyro3Enabled, pyro3TriggerMode = from.pyro3TriggerMode,
            pyro3TriggerValue = from.pyro3TriggerValue,
            pyro4Enabled = from.pyro4Enabled, pyro4TriggerMode = from.pyro4TriggerMode,
            pyro4TriggerValue = from.pyro4TriggerValue,
            pyro1MaxTiltDeg = from.pyro1MaxTiltDeg, pyro2MaxTiltDeg = from.pyro2MaxTiltDeg,
            pyro3MaxTiltDeg = from.pyro3MaxTiltDeg, pyro4MaxTiltDeg = from.pyro4MaxTiltDeg,
            pyro1MaxTiltEverDeg = from.pyro1MaxTiltEverDeg, pyro2MaxTiltEverDeg = from.pyro2MaxTiltEverDeg,
            pyro3MaxTiltEverDeg = from.pyro3MaxTiltEverDeg, pyro4MaxTiltEverDeg = from.pyro4MaxTiltEverDeg,
            pyro1MinHeightM = from.pyro1MinHeightM, pyro2MinHeightM = from.pyro2MinHeightM,
            pyro3MinHeightM = from.pyro3MinHeightM, pyro4MinHeightM = from.pyro4MinHeightM,
            pyro1MinClimbMps = from.pyro1MinClimbMps, pyro2MinClimbMps = from.pyro2MinClimbMps,
            pyro3MinClimbMps = from.pyro3MinClimbMps, pyro4MinClimbMps = from.pyro4MinClimbMps,
            pyro1UntilTiltOn = from.pyro1UntilTiltOn, pyro2UntilTiltOn = from.pyro2UntilTiltOn,
            pyro3UntilTiltOn = from.pyro3UntilTiltOn, pyro4UntilTiltOn = from.pyro4UntilTiltOn,
            pyro1UntilTiltDeg = from.pyro1UntilTiltDeg, pyro2UntilTiltDeg = from.pyro2UntilTiltDeg,
            pyro3UntilTiltDeg = from.pyro3UntilTiltDeg, pyro4UntilTiltDeg = from.pyro4UntilTiltDeg,
            pyro1UntilMaxDelayS = from.pyro1UntilMaxDelayS, pyro2UntilMaxDelayS = from.pyro2UntilMaxDelayS,
            pyro3UntilMaxDelayS = from.pyro3UntilMaxDelayS, pyro4UntilMaxDelayS = from.pyro4UntilMaxDelayS,
        )
    }

    /** The groups whose fields differ between [a] and [b], in wire order. */
    public fun changed(a: RocketProfile, b: RocketProfile): List<ConfigGroup> =
        ConfigGroup.entries.filter { !same(a, b, it) }

    /** Raw names, in wire order, of [current] plus [more]. */
    public fun union(current: List<String>, more: Collection<ConfigGroup>): List<String> {
        val known = ConfigGroup.entries.filter { it.storedName in current || it in more }.map { it.storedName }
        // A name this build does not know is kept, after the known ones.
        return known + current.filter { name -> ConfigGroup.entries.none { it.storedName == name } }
    }

    /**
     * The [ConfigGroup] an adoption label ([ActiveRocketSyncer.GROUP_SERVO_TRIM]
     * and the rest, "Pyro N") belongs to; null for one it does not know.
     */
    public fun ofAdoptionLabel(label: String): ConfigGroup? = when (label) {
        ActiveRocketSyncer.GROUP_SERVO_TRIM,
        ActiveRocketSyncer.GROUP_SERVO_TIMING,
        ActiveRocketSyncer.GROUP_SERVO_TRIM_24,
        ActiveRocketSyncer.GROUP_FIN_TRAVEL -> ConfigGroup.SERVO
        ActiveRocketSyncer.GROUP_PID_GAINS -> ConfigGroup.PID
        ActiveRocketSyncer.GROUP_SERVO_CONTROL -> ConfigGroup.SERVO_ENABLE
        ActiveRocketSyncer.GROUP_GAIN_SCHEDULE -> ConfigGroup.GAIN_SCHEDULE
        ActiveRocketSyncer.GROUP_ROLL_CONTROL -> ConfigGroup.ROLL_CONTROL
        ActiveRocketSyncer.GROUP_ROLL_PROFILE -> ConfigGroup.ROLL_PROFILE
        ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_ENABLE,
        ActiveRocketSyncer.GROUP_FLIGHT_STABILIZATION_PARAMS -> ConfigGroup.FLIGHT_STABILIZATION
        ActiveRocketSyncer.GROUP_FIN_LAYOUT -> ConfigGroup.FIN_LAYOUT
        ActiveRocketSyncer.GROUP_CAMERA -> ConfigGroup.CAMERA
        ActiveRocketSyncer.GROUP_IMU_ORIENTATION -> ConfigGroup.IMU_ORIENT
        ActiveRocketSyncer.GROUP_IMU_RATE -> ConfigGroup.IMU_RATE
        ActiveRocketSyncer.GROUP_GNSS_LOG -> ConfigGroup.GNSS_LOG
        ActiveRocketSyncer.GROUP_ANTENNA_OFFSET -> ConfigGroup.ANTENNA_OFFSET
        else -> if (label.startsWith("Pyro ")) ConfigGroup.PYRO else null
    }
}

package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.PyroChannelConfig
import com.tinkerbug.tinkerrocket.protocol.PyroConfigSource
import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule
import com.tinkerbug.tinkerrocket.protocol.RocketConfig
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer.ConfigGroup
import kotlin.math.abs
import kotlin.math.floor

/*
 * What a board's readback says of a config group: the values it reports, and
 * whether it vouches for them (docs/plans/rockets-and-devices.md).  Pure; the
 * syncer decides what to do with it.  The same on iOS.
 */

/**
 * [settings] with what the board reported of [group] on this connection in
 * them.  The parts it does not report stay as they are: resetting them to a
 * default nobody chose would be a silent change.  Null when it says nothing of
 * the group.
 */
public fun SettingsLink.reported(group: ConfigGroup, over: RocketProfile): RocketProfile? =
    partsOf(group).filterNotNull().takeIf { it.isNotEmpty() }?.fold(over) { p, part -> part(p) }

/**
 * Whether the board vouches for what it reports of [group]: only then does it
 * become the rocket's own, or replace a value the rocket owns.  Asked once the
 * flight computer has answered ([SettingsLink.answered]), never before.
 */
public fun SettingsLink.vouches(group: ConfigGroup): Boolean {
    val cfg = report ?: return false
    if (null in partsOf(group)) return false
    if (group != ConfigGroup.PYRO) return true
    // Never the out computer's copy, and never "nothing stored": four channels
    // off is then only the default.  An ascent channel's limits come in a frame
    // of their own, so it waits for those too, as long as they may come.
    // Firmware that names no source vouches for it with a channel on.
    return when (cfg.pyroSource) {
        PyroConfigSource.FLIGHT_COMPUTER ->
            cfg.pyroStoredOnFlightComputer == true && (!limitsMissing || limitsWaitUsedUp)
        PyroConfigSource.OUT_COMPUTER_CACHE -> false
        PyroConfigSource.UNKNOWN -> cfg.pyro1Enabled || cfg.pyro2Enabled || cfg.pyro3Enabled || cfg.pyro4Enabled
    }
}

/**
 * Whether the board's firmware has all of [group] of [settings], going by its
 * report.  One from before a setting came acknowledges it like any other, and
 * does nothing with it.  Every setting that comes later belongs here
 * (docs/protocol-change-checklist.md).
 */
internal fun SettingsLink.hasAllOf(group: ConfigGroup, settings: RocketProfile): Boolean = when (group) {
    ConfigGroup.ROLL_CONTROL -> report?.rollMinSpeedMps != null
    // Firmware from before the rate and tilt terms flies without them, which is
    // all a rocket that has them off asks for.
    ConfigGroup.FLIGHT_STABILIZATION -> report?.flightStabilizationTilt != null &&
        (report.flightStabilizationTilt?.rateTilt != null ||
            listOf(settings.pnGainFallSpeed, settings.pnRateDamp, settings.pnBoostTilt, settings.pnFinPulseDeg)
                .all { it == 0f })
    ConfigGroup.GNSS_LOG -> report?.gnssLogSetting != null
    ConfigGroup.ANTENNA_OFFSET -> report?.antennaOffset != null
    ConfigGroup.BATTERY -> report?.batteryType != null
    ConfigGroup.PYRO ->
        pyroLimitsReportedAt != null || settings.pyroChannels.none { PyroTriggerRule.isAscent(it.mode) }
    else -> true
}

/** Whether a part of [group] came back at the factory default where [settings] have another value. */
internal fun SettingsLink.backAtDefault(group: ConfigGroup, settings: RocketProfile): Boolean {
    val factory = RocketProfile.makeDefault("", 0L)
    return partsOf(group).filterNotNull().any { part ->
        ConfigGroups.sameOnWire(part(factory), factory, group) && !ConfigGroups.sameOnWire(part(settings), settings, group)
    }
}

/**
 * The settings of a board of [family] that this one does not report back, by
 * name: the app shows the rocket's values for them and cannot check them
 * against the board.  Empty once the config report has landed; the pre-#915
 * list on firmware that can't send one.  "Camera" whenever the camera type
 * reported is not the flight computer's own (#1472): rail off, a pre-v3 flight
 * computer, or an out computer that predates the provenance key.
 */
public fun RocketConfig.unreportedGroups(family: BoardFamily?): List<String> = buildList {
    if (servoExtras == null) {
        add(ConfigGroup.SERVO to "Servo trim 2-4")
        add(ConfigGroup.SERVO to "Fin travel")
        add(ConfigGroup.FIN_LAYOUT to "Fin layout")
    }
    if (flightStabilizationExtras == null) add(ConfigGroup.FLIGHT_STABILIZATION to "Flight stabilization parameters")
    if (rollWaypoints == null) add(ConfigGroup.ROLL_PROFILE to "Roll profile")
    if (cameraSource != null && !cameraIsFlightComputerSourced) add(ConfigGroup.CAMERA to "Camera")
}.filter { (group, _) -> group.appliesTo(family) }.map { (_, name) -> name }

/** One part of a group as reported: lays its values over a rocket's settings. */
private typealias ReportedPart = (RocketProfile) -> RocketProfile

/** This report as a part of a group, null when there is none. */
private fun <T : Any> T?.part(lay: RocketProfile.(T) -> RocketProfile): ReportedPart? =
    this?.let { reported -> { settings -> settings.lay(reported) } }

/**
 * [group]'s parts as the board reported them, null for one it did not: two for
 * the groups that come back in two reports or half unreported (SERVO,
 * ROLL_CONTROL, FLIGHT_STABILIZATION), one for the others.
 *
 * What only the main `config` frame carries counts from when it has arrived on
 * this connection.  On/off switches, the camera type and the antenna offset
 * count only as the flight computer's own (#1472, #1708): the out computer's
 * copy is the last command it relayed, which the flight computer may not hold.
 */
private fun SettingsLink.partsOf(group: ConfigGroup): List<ReportedPart?> {
    val cfg = report ?: return listOf(null)
    val main = cfg.takeIf { mainReported }
    return when (group) {
        ConfigGroup.SERVO -> listOf(
            main.part {
                copy(
                    servoBias1 = it.servoBias1, servoHz = it.servoHz,
                    servoMinUs = it.servoMinUs, servoMaxUs = it.servoMaxUs,
                )
            },
            // #449: the settings hold ONE travel number, from which the end
            // points are derived symmetrically, so an asymmetric board-side
            // calibration collapses to its span.
            cfg.servoExtras.part {
                copy(
                    servoBias2 = it.bias2, servoBias3 = it.bias3, servoBias4 = it.bias4,
                    finTravelDeg = it.finMaxDeg - it.finMinDeg,
                )
            },
        )
        ConfigGroup.PID -> listOf(
            main.part {
                copy(
                    pidKp = it.pidKp, pidKi = it.pidKi, pidKd = it.pidKd,
                    pidMinCmd = it.pidMinCmd, pidMaxCmd = it.pidMaxCmd,
                )
            },
        )
        ConfigGroup.SERVO_ENABLE -> listOf(
            cfg.servoEnabled.takeIf { cfg.servoEnabledFromFlightComputer }.part { copy(servoControlEnabled = it) },
        )
        ConfigGroup.GAIN_SCHEDULE -> listOf(
            cfg.gainScheduleEnabled.takeIf { cfg.gainScheduleFromFlightComputer }
                .part { copy(gainScheduleEnabled = it) },
        )
        ConfigGroup.ROLL_CONTROL -> listOf(
            main.part {
                copy(
                    useAngleControl = it.useAngleControl, rollDelayMs = it.rollDelayMs,
                    rollMinSpeedMps = it.rollMinSpeedMps ?: rollMinSpeedMps,
                )
            },
            // #253: "firmware default" comes back as sentinels, and the
            // readback then holds the app's defaults, not the board's values.
            main?.takeIf { it.rollGainsReported }.part {
                copy(
                    rateCapDps = it.rateCapDps, kpAngle = it.kpAngle,
                    integralSepThreshold = it.integralSepThreshold,
                )
            },
        )
        ConfigGroup.ROLL_PROFILE -> listOf(
            cfg.rollWaypoints.part { reported ->
                copy(
                    rollWaypoints = reported.map { ProfileRollWaypoint(timeSeconds = it.timeS, angleDeg = it.angleDeg) },
                )
            },
        )
        ConfigGroup.FLIGHT_STABILIZATION -> listOf(
            // Only the flight computer's own on/off: the `config` frame's "ge"
            // is the out computer's copy.
            cfg.flightStabilizationEnabledOnFlightComputer.part { copy(flightStabilizationEnabled = it) },
            cfg.flightStabilizationExtras.part {
                copy(
                    pnNavGain = it.navGain, pnMaxAccel = it.maxAccel, pnAccelToFin = it.accelToFin,
                    pnMaxFinDeg = it.maxFinDeg, pnMinSpeed = it.minSpeed, pnCoastDelayMs = it.coastDelayMs,
                    pnTargetMode = it.targetMode, pnTargetE = it.targetE, pnTargetN = it.targetN,
                    pnTargetAltM = it.targetAltM, pnKpPos = it.kpPos, pnKdVel = it.kdVel,
                    pnFlightStabilizationLaw = it.flightStabilizationLaw,
                    // Their own frame, sent only by firmware that has them.
                    pnTiltLimitBoostDeg = cfg.flightStabilizationTilt?.boostDeg ?: pnTiltLimitBoostDeg,
                    pnTiltLimitCoastDeg = cfg.flightStabilizationTilt?.coastDeg ?: pnTiltLimitCoastDeg,
                    pnGainFallSpeed = cfg.flightStabilizationTilt?.rateTilt?.gainFallSpeed ?: pnGainFallSpeed,
                    pnRateDamp = cfg.flightStabilizationTilt?.rateTilt?.rateDamp ?: pnRateDamp,
                    pnBoostTilt = cfg.flightStabilizationTilt?.rateTilt?.boostTilt ?: pnBoostTilt,
                    pnFinPulseDeg = cfg.flightStabilizationTilt?.rateTilt?.finPulseDeg ?: pnFinPulseDeg,
                )
            },
        )
        // Azimuths come back as degrees; the settings hold the ring slot each
        // servo sits in, which is what the screen edits.
        ConfigGroup.FIN_LAYOUT -> listOf(
            cfg.servoExtras?.takeIf { slotsFromAzimuths(it.finAzimuths) != null }.part {
                copy(
                    finServoAtSlot = slotsFromAzimuths(it.finAzimuths)!!,
                    finRingMode = ringModeFromAzimuths(it.finAzimuths),
                    finReverse = (0..3).map { i -> (it.finReverseMask shr i) and 1 == 1 },
                    finRollReverse = (0..3).map { i -> (it.finRollReverseMask shr i) and 1 == 1 },
                )
            },
        )
        ConfigGroup.CAMERA -> listOf(
            cfg.cameraType.takeIf { cfg.cameraIsFlightComputerSourced }.part { copy(cameraType = it) },
        )
        ConfigGroup.IMU_ORIENT -> listOf(cfg.imuOrientSetting.part { copy(imuOrientSetting = it) })
        ConfigGroup.IMU_RATE -> listOf(cfg.imuRateHz.part { copy(imuRateHz = it) })
        ConfigGroup.GNSS_LOG -> listOf(cfg.gnssLogSetting.part { copy(gnssLogSetting = it) })
        ConfigGroup.ANTENNA_OFFSET -> listOf(
            cfg.antennaOffset?.takeIf { cfg.antennaOffsetFromFlightComputer }.part { withAntennaOffset(it) },
        )
        // The out computer's own setting, not a copy.  A board nobody has set
        // vouches for the default it judges the pack by: a rocket with no
        // battery type of its own takes that.  One that has another keeps it,
        // and the board is sent it (ActiveRocketSyncer.neverGivenBatteryType).
        ConfigGroup.BATTERY -> listOf(cfg.batteryType.part { copy(batteryType = it) })
        ConfigGroup.PYRO -> listOf(
            cfg.takeIf { pyroReportedAt != null }.part { withPyroChannels(it.pyroChannels(over = pyroChannels)) },
        )
    }
}

/**
 * The four channels as this readback has them.  The max tilt when it fires
 * comes with the channel, and a recovery channel has none.  The limits of the
 * other frame stay those in [over] where it does not report them: a recovery
 * channel's, which the rocket neither reads nor reports, or any on a flight
 * computer that predates that frame (one the out computer sent from its own
 * copy then says nothing of what that flight computer flies).  Delay until
 * reported off (0) keeps its predicted tilt and max delay for when it is
 * switched on again.
 */
internal fun RocketConfig.pyroChannels(over: List<PyroChannelConfig>): List<PyroChannelConfig> {
    val enabled = listOf(pyro1Enabled, pyro2Enabled, pyro3Enabled, pyro4Enabled)
    val mode = listOf(pyro1TriggerMode, pyro2TriggerMode, pyro3TriggerMode, pyro4TriggerMode)
    val value = listOf(pyro1TriggerValue, pyro2TriggerValue, pyro3TriggerValue, pyro4TriggerValue)
    val tilt = listOf(pyro1MaxTiltDeg, pyro2MaxTiltDeg, pyro3MaxTiltDeg, pyro4MaxTiltDeg)
    val tiltEver = listOf(pyro1MaxTiltEverDeg, pyro2MaxTiltEverDeg, pyro3MaxTiltEverDeg, pyro4MaxTiltEverDeg)
    val height = listOf(pyro1MinHeightM, pyro2MinHeightM, pyro3MinHeightM, pyro4MinHeightM)
    val climb = listOf(pyro1MinClimbMps, pyro2MinClimbMps, pyro3MinClimbMps, pyro4MinClimbMps)
    val until = listOf(pyro1UntilTiltDeg, pyro2UntilTiltDeg, pyro3UntilTiltDeg, pyro4UntilTiltDeg)
    val untilMax = listOf(pyro1UntilMaxDelayS, pyro2UntilMaxDelayS, pyro3UntilMaxDelayS, pyro4UntilMaxDelayS)
    return over.mapIndexed { i, own ->
        val ascent = PyroTriggerRule.isAscent(mode[i])
        val channel = own.copy(
            enabled = enabled[i], mode = mode[i], value = value[i],
            maxTiltDeg = if (ascent) tilt[i] ?: own.maxTiltDeg else PyroTriggerRule.DEFAULT_MAX_TILT_DEG,
        )
        if (!ascent || pyroLimitsSource != pyroSource) return@mapIndexed channel
        val untilOn = until[i]?.let { it != 0 }
        channel.copy(
            maxTiltEverDeg = tiltEver[i] ?: own.maxTiltEverDeg,
            minHeightM = height[i] ?: own.minHeightM,
            minClimbMps = climb[i] ?: own.minClimbMps,
            untilTiltOn = untilOn ?: own.untilTiltOn,
            untilTiltDeg = until[i]?.takeIf { untilOn == true } ?: own.untilTiltDeg,
            untilMaxDelayS = untilMax[i]?.takeIf { untilOn == true } ?: own.untilMaxDelayS,
        )
    }
}

/**
 * Ring mode from the reported azimuths: "+" is the on-axis set
 * {0,90,180,270}, "×" the 45°-rotated one.  Anything else reads as "+" — the
 * settings have no third mode, and the azimuths still round-trip through
 * finServoAtSlot.
 */
internal fun ringModeFromAzimuths(az: List<Float>): Int {
    val rotated = az.any { a ->
        val m = ((a % 90) + 90) % 90
        abs(m - 45f) < 1f
    }
    return if (rotated) 1 else 0
}

/**
 * Invert the app's slot→servo mapping from the azimuths the FC reports.
 * Returns null if they don't describe four distinct slots, in which case the
 * layout is left alone rather than guessed at — putting the wrong servo on the
 * wrong fin is worse than not knowing.
 */
internal fun slotsFromAzimuths(az: List<Float>): List<Int>? {
    if (az.size != 4) return null
    val slots = IntArray(4)
    val filled = mutableSetOf<Int>()
    az.forEachIndexed { servoIdx, a ->
        val norm = ((a % 360f) + 360f) % 360f
        // FLOOR, not round-to-nearest: a slot IS a quadrant of the ring, and
        // the "x" layout's azimuths (45/135/225/315) land exactly on rounding
        // ties — where Kotlin breaks to even and Swift breaks away from zero,
        // so the two platforms derived DIFFERENT fin mappings from the same
        // rocket.  Flooring has no tie to break and gives 0..3 for both ring
        // modes.
        val slot = floor(norm / 90f).toInt().coerceIn(0, 3)
        if (!filled.add(slot)) return null      // two servos, one slot
        slots[slot] = servoIdx + 1              // servos are 1-based
    }
    return slots.toList()
}

package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.PyroTriggerRule

/**
 * A rocket has one main deploy height (#2157 `T09-S5`, decided 2026-12-28):
 * that of the pyro channel that fires on altitude. Without one it is free to
 * set, for a chute release. [RocketProfileStore] keeps the rocket's number in
 * step. iOS: PyroMain.swift; the cases are in
 * tests_cpp/fixtures/app_behavior/main_deploy.json.
 */
public data class PyroMain(
    /** 1 to 4: the channel that puts the main out. */
    val channel: Int,
    /** Above the pad. */
    val altitudeM: Double,
) {
    /** As the rocket's main deploy height is stored and shown. */
    val altitudeFt: Double get() = Math.round(altitudeM / 0.3048 * 10) / 10.0

    /** Under the height, where it cannot be typed over. */
    val source: String get() = "From CH$channel, which fires at this height. Change it there."
}

/**
 * The highest channel that is on and fires on altitude: a lower one is a backup.
 * An ascent channel (staging, air start) is never the main, nor one set lower
 * than the rocket accepts, which never fires.
 */
public val RocketProfile.pyroMain: PyroMain?
    get() = listOf(
        Triple(pyro1Enabled, pyro1TriggerMode, pyro1TriggerValue),
        Triple(pyro2Enabled, pyro2TriggerMode, pyro2TriggerValue),
        Triple(pyro3Enabled, pyro3TriggerMode, pyro3TriggerValue),
        Triple(pyro4Enabled, pyro4TriggerMode, pyro4TriggerValue),
    ).mapIndexedNotNull { i, (enabled, mode, value) ->
        PyroMain(i + 1, value.toDouble()).takeIf {
            enabled && mode == RecoveryProfile.ALTITUDE_ON_DESCENT_MODE && value >= PyroTriggerRule.MIN_ALTITUDE_M
        }
    }.maxByOrNull { it.altitudeM }

/** [this] with the one main deploy height: [main]'s, when a channel fires on altitude. */
internal fun Rocket.following(main: PyroMain?): Rocket =
    if (main == null) this else copy(mainDeployAltAglFt = main.altitudeFt)

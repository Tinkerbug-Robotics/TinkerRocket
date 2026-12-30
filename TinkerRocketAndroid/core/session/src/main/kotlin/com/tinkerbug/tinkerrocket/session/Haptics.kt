package com.tinkerbug.tinkerrocket.session

/**
 * How a tap that does something is confirmed by a short vibration (#2157
 * `GAP-E15`): with gloves on, in sunlight, or looking up at the rocket, the
 * screen alone does not say that the phone took it.
 */
public enum class HapticKind {
    /** The tap was taken. */
    TAP,

    /** The same, for what fires, powers or launches. */
    FIRM,

    /** Not a tap: with a warning that comes up by itself. */
    WARNING,
}

/**
 * The taps that vibrate.  A tap that only opens a page, or that asks first, does
 * not: the page and the question are the answer.
 *
 * iOS twin: Haptics.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/voice_alerts.json ("taps").
 */
public enum class HapticTap(public val key: String, public val kind: HapticKind = HapticKind.TAP) {
    FIRE("fire", HapticKind.FIRM),
    STOP_FIRE("stopFire"),
    POWER_ON("powerOn", HapticKind.FIRM),
    POWER_OFF("powerOff", HapticKind.FIRM),
    DISCONNECT("disconnect"),
    LOGGING("logging"),
    CAMERA("camera"),
    VOICE("voice"),
    SIM_LAUNCH("simLaunch", HapticKind.FIRM),
    SIM_STOP("simStop"),
    GROUND_TEST("groundTest"),
    PYRO_SAVE("pyroSave"),
    RECONNECT("reconnect"),
    STOP_LOOKING("stopLooking"),
    SWITCH_ROCKET("switchRocket"),
}

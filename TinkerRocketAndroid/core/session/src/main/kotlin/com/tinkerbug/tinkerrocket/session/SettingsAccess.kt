package com.tinkerbug.tinkerrocket.session

/**
 * What the Settings screen may offer for a directly connected rocket, decided
 * in one place so the screen and its tests agree.  iOS twin:
 * `SettingsAccess.evaluate` in SettingsAccess.swift; both suites run the cases
 * in tests_cpp/fixtures/app_behavior/settings_access.json.
 *
 * The rule is the one the rocket imposes.  The settings the flight computer
 * stores and answers need it running: with its rail off or its boot
 * unfinished, the OC's #366 queue HOLDS the writes and drains them much later,
 * out of order, or not at all.  The out computer's own settings (LoRa
 * telemetry on/off, network ID) and the firmware update need only the
 * Bluetooth link to the out computer, so they stay available whatever the
 * flight computer is doing.  That matters most for the update: it is how a
 * flight computer that cannot finish booting gets a working image without
 * opening the airframe (reported 2026-10-16, an FC parked on "Starting
 * sensors").
 */
public enum class SettingsAccess {
    /** The flight computer is running its flight software: every setting. */
    FULL,

    /** The flight computer's rail is off. */
    ROCKET_OFF,

    /**
     * The rail is on, but the flight computer is not running its flight
     * software: still starting, stuck partway, silent, in rescue mode, or with
     * no flight loop.
     */
    FLIGHT_COMPUTER_NOT_RUNNING,

    /**
     * A whole-rocket firmware update is running or was left unfinished, so
     * the two computers may disagree: the flight computer's settings stay
     * locked until it is finished ([RocketUpdatePlan.holdsSettings]).  A pyro
     * config saved by a new out computer is one an old flight computer
     * refuses.
     */
    FIRMWARE_UPDATING;

    /**
     * Settings the flight computer stores and answers: calibrations, IMU
     * mounting and rate, camera, servo control, PID, roll and flight stabilization, fin
     * layout, pyro channels and pyro tests.
     */
    public val allowsFlightComputerSettings: Boolean get() = this == FULL

    /**
     * The out computer's own settings and the firmware update.  Always on for
     * a connected rocket: none of them goes through the flight computer.
     */
    public val allowsOutComputerSettings: Boolean get() = true
}

/**
 * @param hasReceivedTelemetry #377: before the first frame, telemetry is all
 *   defaults, and a defaulted pwrPinOn reads exactly like a rocket that is off.
 * @param bootStepReported "bs" is present, which the OC forwards only while the
 *   FC is in setup_fc() (or rescue mode, or has no flight loop).
 * @param firmwareUpdateHeld [RocketUpdateStore.holdsSettings] for this rocket.
 */
public fun settingsAccess(
    isConnected: Boolean,
    isBaseStation: Boolean,
    hasReceivedTelemetry: Boolean,
    pwrPinOn: Boolean,
    state: String,
    bootStepReported: Boolean,
    firmwareUpdateHeld: Boolean = false,
): SettingsAccess {
    // Offline, profile edits are saved and pushed on a later connect.  A base
    // station has its own read-only layout, and its relayed telemetry never
    // carries pwrPinOn (the LoRa packet has no room), so a gate scoped to it
    // would lock its Settings for good.
    if (!isConnected || isBaseStation) return SettingsAccess.FULL
    // Ahead of the rail: an unfinished update is the reason to give, and the
    // firmware screen it points to powers the rocket on by itself.
    if (firmwareUpdateHeld) return SettingsAccess.FIRMWARE_UPDATING
    if (hasReceivedTelemetry && !pwrPinOn) return SettingsAccess.ROCKET_OFF
    // INITIALIZATION is what the OC's zeroed rocket_state reads until the FC
    // sends its first NonSensorData, i.e. until loop_fc() runs.
    if (state == "INITIALIZATION" || bootStepReported) {
        return SettingsAccess.FLIGHT_COMPUTER_NOT_RUNNING
    }
    return SettingsAccess.FULL
}

/**
 * The words that stand in for the flight computer's settings while it is not
 * running.  iOS twin: FlightComputerNotRunningSection.title/explanation in
 * SettingsView.swift, worded the same.  They matter more than usual, because
 * the operator reading them may be looking at a rocket that will not boot: say
 * what it is doing, what still works, and the way out that does not involve
 * opening the airframe.
 */
public object FlightComputerNotice {
    /**
     * [bootStepReported]: "bs" is present.  [rescue]: it is FCB_RESCUE.
     * [noFlightLoop]: it is FCB_NO_FLIGHT_LOOP.
     */
    public fun title(bootStepReported: Boolean, rescue: Boolean, noFlightLoop: Boolean = false): String = when {
        !bootStepReported -> "Waiting for flight computer"
        noFlightLoop -> "Flight computer not running"
        rescue -> "Flight computer in rescue mode"
        else -> "Flight computer starting"
    }

    public fun explanation(bootStepReported: Boolean, rescue: Boolean, noFlightLoop: Boolean = false): String = when {
        !bootStepReported ->
            "The flight computer hasn't reported yet. Its settings unlock once it's running. " +
                "The radio, network ID and firmware below still work."
        noFlightLoop ->
            "Its flight loop didn't start: this firmware leaves it too little memory. A power " +
                "cycle won't help, and the app's update can't reach it. Flash a different image " +
                "over USB. The radio and network ID below still work."
        rescue ->
            "Its last boots failed, so it started only what a firmware update needs. Update " +
                "the flight computer from Firmware below, or power-cycle the rocket to try a " +
                "normal boot."
        else ->
            "Its settings unlock once it finishes starting. The radio, network ID and " +
                "firmware below still work. If it's stuck, try a flight computer update; it " +
                "shows whether the flight computer answered."
    }
}

/**
 * The words that stand in for the flight computer's settings while a
 * whole-rocket firmware update is running or unfinished
 * ([SettingsAccess.FIRMWARE_UPDATING]).  iOS twin: FirmwareUpdateHeldSection
 * in SettingsView.swift, worded the same.
 */
public object FirmwareUpdateHeldNotice {
    public const val TITLE: String = "Firmware update not finished"
    public const val EXPLANATION: String =
        "The out computer and the flight computer may be on different firmware. " +
            "Their settings unlock once both are updated: open Firmware below " +
            "and finish the update. Don't fly the rocket like this."
}

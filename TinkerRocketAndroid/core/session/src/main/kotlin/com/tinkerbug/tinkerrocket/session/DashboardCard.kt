package com.tinkerbug.tinkerrocket.session

/**
 * The cards under the pinned rows, and their order in each part of the flight.
 * It changes with the phase only, never because a number did, and Signal is
 * always the card above Pyro (owner, 2026-12-27).  Warnings, when there are
 * any, stand before the first card.
 *
 * iOS twin: DashboardCard.swift.  Both apps run the orders in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json.
 */
public enum class DashboardCard {
    ROCKET, READINESS, FLIGHT, RECOVERY, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, SUMMARY, TOOLS, POWER, DETAILS;

    public companion object {
        public fun order(phase: DisplayPhase): List<DashboardCard> = when (phase) {
            DisplayPhase.OFF -> listOf(ROCKET, BATTERY, POWER, PYRO, TOOLS, DETAILS)
            DisplayPhase.WAITING, DisplayPhase.STARTING, DisplayPhase.CALIBRATING,
            DisplayPhase.ON_PAD, DisplayPhase.UNKNOWN ->
                listOf(READINESS, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, SUMMARY, TOOLS, POWER, DETAILS)
            DisplayPhase.BOOST, DisplayPhase.COAST ->
                listOf(FLIGHT, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, TOOLS, POWER, DETAILS)
            DisplayPhase.DESCENT, DisplayPhase.LANDED ->
                listOf(RECOVERY, SIGNAL, PYRO, SUMMARY, BATTERY, POSITION, RECORDING, TOOLS, POWER, DETAILS)
            DisplayPhase.POWER_OFF_SENT -> listOf(PYRO, DETAILS)
        }
    }
}

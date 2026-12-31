package com.tinkerbug.tinkerrocket.session

/**
 * The cards under the pinned rows, and their order in each part of the flight.
 * It changes with the phase only, never because a number did, and Signal is
 * always the card above Pyro (owner, 2026-12-27).  Nothing changes places in
 * the air: Recovery comes on top of the rest once the rocket is down, or not
 * heard any more (owner, 2026-12-30).  Warnings, when there are any, stand
 * before the first card.
 *
 * iOS twin: DashboardCard.swift.  Both apps run the orders in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json.
 */
public enum class DashboardCard {
    ROCKET, READINESS, FLIGHT, RECOVERY, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, SUMMARY, TOOLS, POWER, DETAILS;

    public companion object {
        /**
         * @param lost nobody hears the rocket any more ([RocketFreshness.Lost]).
         *   In the air it counts as down then, as in its pinned row: someone
         *   will walk to it.
         */
        public fun order(phase: DisplayPhase, lost: Boolean = false): List<DashboardCard> = when (phase) {
            DisplayPhase.OFF -> listOf(ROCKET, BATTERY, POWER, PYRO, TOOLS, DETAILS)
            DisplayPhase.WAITING, DisplayPhase.STARTING, DisplayPhase.CALIBRATING,
            DisplayPhase.ON_PAD, DisplayPhase.UNKNOWN ->
                listOf(READINESS, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, SUMMARY, TOOLS, POWER, DETAILS)
            DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT, DisplayPhase.LANDED ->
                listOfNotNull(
                    RECOVERY.takeIf { lost || phase == DisplayPhase.LANDED },
                    FLIGHT, SIGNAL, PYRO, POSITION, BATTERY, RECORDING, TOOLS, POWER, DETAILS,
                )
            DisplayPhase.POWER_OFF_SENT -> listOf(PYRO, DETAILS)
        }
    }
}

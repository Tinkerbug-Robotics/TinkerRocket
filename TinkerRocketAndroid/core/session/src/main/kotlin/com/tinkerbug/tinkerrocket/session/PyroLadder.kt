package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData

/**
 * What the dashboard's pyro card says of the board (#2157): which of the five
 * state lines of docs/glossary.md holds, the sentence under it, what is known
 * of the charges once the rocket has landed, the mark beside each channel's
 * name, and what a base station's radio does not carry.  Pure rules, no views.
 *
 * Exactly one state shows wherever the card does.  A wrong SAFE is worse than
 * no word, so SAFE is said only of live Bluetooth data that has the flight
 * computer off, and never while a Power On is on its way.  Everything else
 * that cannot be told reads NOT KNOWN.
 *
 * Through a base station the charges are the rocket's own report
 * ([com.tinkerbug.tinkerrocket.protocol.RadioPyroReport]).  Nothing may read as
 * "not fired" for want of one: that takes a report from after the landing.
 *
 * iOS twin: PyroLadder.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pyro_card.json, words included.
 */
public data class PyroLadder(
    val state: State,
    /** Under the title, in order. */
    val lines: List<Line>,
    /** CH1 to CH4: what stands beside the channel's name on its tile. */
    val marks: List<Mark?>,
    /** Under the tiles of a relayed rocket: what its radio does not carry. */
    val footer: String?,
) {
    /** docs/glossary.md, "The board's pyro state". */
    public enum class State(public val word: String) {
        SAFE("SAFE"),
        ARMED("ARMED"),
        FIRING("FIRING"),
        LOCKED("LOCKED"),
        NOT_KNOWN("NOT KNOWN"),
    }

    /** [level]: plain grey, orange or red. */
    public data class Line(val text: String, val level: StatusLevel = StatusLevel.NEUTRAL)

    public enum class Mark(public val text: String) {
        /** The flight computer sent the channel's pulse. */
        FIRED("FIRED"),

        /** Enabled, and the flight ended without its pulse: its charge is live. */
        NOT_FIRED("Not Fired"),

        /** Through a base station: the rocket has not said whether it fired. */
        NOT_REPORTED("Not Reported"),

        /** A simulated flight ran its pulse dry: nothing was sent to the charge. */
        SIM("Sim"),
    }

    public val title: String get() = "Pyro ${state.word}"

    public companion object {
        public const val ARMED_ON: String =
            "The flight computer is on. It fires its enabled channels by itself in flight, and a test can fire" +
                " any channel."
        public const val ARMED_STARTING: String = "Power On was sent, and the flight computer is starting."
        public const val ARMED_IN_FLIGHT: String = "In flight the flight computer fires its enabled channels by itself."
        public const val FIRING: String = "A channel is getting its firing pulse now."
        public const val LOCKED: String =
            "The rocket has landed, and the flight computer fires nothing until it is restarted."
        public const val LOCKED_SIM: String =
            "The simulated flight has landed, and the flight computer fires nothing until the simulation is stopped."
        public const val NO_FRESH_DATA: String = "The app has no fresh data from the rocket."

        public const val FIRED_UNKNOWN: String = "Cannot tell which charges fired. Treat all as live."
        public const val NONE_ENABLED: String = "No pyro channel was enabled for this flight."
        public const val SIM_FIRES_NOTHING: String = "A simulation fires nothing, so treat every charge as live."
        public const val FIRED_MEANS: String = "FIRED means that the pulse was sent, not that the charge burned."

        public const val RADIO_NO_POWER_OFF: String =
            "The radio does not carry Power Off. It needs Bluetooth at the rocket."

        /**
         * From launch on.  The rocket is found through the base station, so
         * nothing here sends anybody to Bluetooth (owner, 2026-12-28).
         */
        public const val RADIO_NO_POWER_OFF_FLOWN: String = "Power Off does not work over the radio."

        /**
         * @param freshness how old [t] is on the link it came by
         * @param powerOffSent the link dropped after a confirmed Power Off, and
         *   nobody has seen what came of it
         * @param poweringOn Power On was tapped and the board has not answered yet
         * @param linkDown the Bluetooth link [t] came by has dropped
         */
        public fun of(
            t: TelemetryData,
            relayed: Boolean,
            freshness: RocketFreshness,
            nowMs: Long,
            powerOffSent: Boolean = false,
            poweringOn: Boolean = false,
            linkDown: Boolean = false,
        ): PyroLadder {
            val phase = if (powerOffSent) DisplayPhase.POWER_OFF_SENT else DisplayPhase.of(t, relayed)
            val live = !linkDown && freshness.staleAgeSec(nowMs) == null
            val lost = freshness is RocketFreshness.Lost
            val state = state(t, phase, relayed, live, lost, poweringOn)
            val charges = if (t.state == "LANDED") chargeLines(t, relayed, lost) else emptyList()
            return PyroLadder(
                state = state,
                // What to keep clear of comes first: red, then orange, then the rest as it stands.
                lines = (stateLines(state, phase, sim = t.simActive) + charges).sortedBy {
                    when (it.level) {
                        StatusLevel.STOP -> 0
                        StatusLevel.CAUTION -> 1
                        StatusLevel.NEUTRAL, StatusLevel.OK -> 2
                    }
                },
                // Nobody has seen the board since Power Off: its card has no tiles.
                marks = if (powerOffSent) List(4) { null } else marks(t, phase, relayed, lost),
                footer = when {
                    !relayed -> null
                    phase.inFlight || phase == DisplayPhase.LANDED -> RADIO_NO_POWER_OFF_FLOWN
                    else -> RADIO_NO_POWER_OFF
                },
            )
        }

        private fun state(
            t: TelemetryData,
            phase: DisplayPhase,
            relayed: Boolean,
            live: Boolean,
            lost: Boolean,
            poweringOn: Boolean,
        ): State = when {
            phase == DisplayPhase.POWER_OFF_SENT -> State.NOT_KNOWN
            // ARMED starts at the Power On tap (docs/glossary.md, ruling 1).
            phase == DisplayPhase.OFF -> if (poweringOn) State.ARMED else if (live) State.SAFE else State.NOT_KNOWN
            lost -> State.NOT_KNOWN
            // No state yet: only its own link's flags say that the flight computer is on.
            phase == DisplayPhase.WAITING -> if (!relayed && t.pwrPinOn) State.ARMED else State.NOT_KNOWN
            phase == DisplayPhase.LANDED -> State.LOCKED
            // The pulse bit is not sent over the radio, and an old one is over.
            !relayed && live && t.pyroArmed -> State.FIRING
            else -> State.ARMED
        }

        private fun stateLines(state: State, phase: DisplayPhase, sim: Boolean): List<Line> = when (state) {
            State.SAFE -> listOf(Line(LinkLoss.SAFE))
            State.ARMED -> listOf(
                Line(
                    when {
                        phase == DisplayPhase.OFF -> ARMED_STARTING
                        phase.inFlight -> ARMED_IN_FLIGHT
                        else -> ARMED_ON
                    },
                ),
            )
            State.FIRING -> listOf(Line(FIRING))
            State.LOCKED -> listOf(Line(if (sim) LOCKED_SIM else LOCKED))
            State.NOT_KNOWN -> listOf(
                Line(LinkLoss.TREAT_AS_ARMED, StatusLevel.CAUTION),
                Line(if (phase == DisplayPhase.POWER_OFF_SENT) LinkLoss.NOT_SEEN_OFF else NO_FRESH_DATA),
            )
        }

        /**
         * What the last frame of a landed rocket says of its charges.  LOCKED
         * says nothing of a charge that was not fired, so these always stand
         * with it (docs/glossary.md).  Red only for a charge that is known to
         * be live, orange where nobody can tell.
         */
        private fun chargeLines(t: TelemetryData, relayed: Boolean, lost: Boolean): List<Line> {
            if (t.simActive) return listOf(Line(SIM_FIRES_NOTHING))
            val fired = PadVerdict.firedChannels(t, relayed)
            val unfired = PadVerdict.unfiredChannels(t, relayed)
            val unknown = PadVerdict.firedUnknown(t, relayed, lost)
            // It fired and its circuit is still closed: the charge may not have burned.
            val closed = if (PadVerdict.noFlightBattery(t)) emptyList()
            else fired.filter { t.pyroMeasuredContinuity(it) == TelemetryData.SensorHealth.OK }
            return buildList {
                if (unfired.isNotEmpty()) {
                    val were = if (unfired.size == 1) "was" else "were"
                    add(Line("${list(unfired)} $were not fired. ${treat(unfired)}.", StatusLevel.STOP))
                }
                if (unknown.isNotEmpty()) {
                    val text = if (fired.isEmpty()) FIRED_UNKNOWN
                    else "Cannot tell whether ${list(unknown)} fired. ${treat(unknown)}."
                    add(Line(text, StatusLevel.CAUTION))
                }
                if (closed.isNotEmpty()) {
                    val read = if (closed.size == 1) "reads" else "read"
                    add(Line("${list(closed)} FIRED but still $read CONT. ${treat(closed)}.", StatusLevel.CAUTION))
                }
                if (fired.isNotEmpty()) {
                    add(Line("${list(fired)} FIRED."))
                    add(Line(FIRED_MEANS))
                } else if (unfired.isEmpty() && unknown.isEmpty() && t.hasSensorHealth) {
                    add(Line(NONE_ENABLED))
                }
            }
        }

        private fun treat(channels: List<Int>): String =
            "Treat ${if (channels.size == 1) "its charge" else "their charges"} as live"

        private fun marks(t: TelemetryData, phase: DisplayPhase, relayed: Boolean, lost: Boolean): List<Mark?> {
            if (phase == DisplayPhase.OFF || phase == DisplayPhase.WAITING) return List(4) { null }
            val flown = phase.inFlight || phase == DisplayPhase.LANDED
            val fired = PadVerdict.firedChannels(t, relayed)
            val unfired = PadVerdict.unfiredChannels(t, relayed)
            val unknown = if (flown) PadVerdict.firedUnknown(t, relayed, lost) else emptyList()
            return (1..4).map {
                when (it) {
                    in fired -> if (t.simActive && flown) Mark.SIM else Mark.FIRED
                    in unfired -> Mark.NOT_FIRED
                    in unknown -> Mark.NOT_REPORTED
                    else -> null
                }
            }
        }

        /** "CH1", "CH1 and CH2", "CH1, CH2 and CH3", as Power Off's question has them. */
        private fun list(channels: List<Int>): String {
            val names = channels.map { "CH$it" }
            return if (names.size < 2) names.joinToString() else names.dropLast(1).joinToString() + " and " + names.last()
        }
    }
}

/**
 * What stands under the Power On button (#2157): that it arms, and how long it
 * takes.  The start itself is measured (25.4 s to the end of the flight
 * computer's start-up); before it the out computer can be busy with a flight
 * log for up to about 90 s.
 *
 * iOS twin: PowerOnText in PyroLadder.swift.
 */
public object PowerOnText {
    public const val CAPTION: String =
        "Starts the flight computer and arms the pyro channels. The start takes about 25 seconds."
    public const val BUSY_CAPTION: String =
        "Usually a few seconds. Up to 90 seconds while the board saves a flight log."
}

package com.tinkerbug.tinkerrocket.protocol

import java.time.Instant
import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sin
import kotlin.math.sqrt

/**
 * Which base station log is of which rocket flight (#2210).
 *
 * A rocket's flight log and the part of a base station's log that heard the
 * same flight are one flight: one entry in Saved Flights, with the base
 * station's log on the flight's page. Nothing here reads a file: it works on
 * what the two summary files say ([FlightRadio], [RadioFlights]), so it can be
 * worked out again whenever the list is shown, and a flight already on the
 * phone is put together like a new one.
 *
 * The flight ID the rocket sends is a hint and never proof: it starts again
 * when the rocket's storage is cleared, and two rockets can be given the same
 * IDs. What proves a flight is the frames: the rocket's log holds every frame
 * it sent and the base station's every frame it heard, byte for byte. The ID,
 * the times and the numbers decide only where the frames cannot, and each can
 * say no.
 *
 * iOS's FlightPairing.swift has the same rules, and
 * tests_cpp/fixtures/app_behavior/flight_pairing.json has the cases both apps
 * are held to.
 */
public object FlightPairing {

    // ── What each log says ──────────────────────────────────────────────

    /** What a rocket's own log says of its flight, from its summary file. */
    public data class Rocket(
        /** The saved flight's name. */
        val name: String,
        val networkId: Int? = null,
        val rocketId: Int? = null,
        /**
         * The flight IDs in the frames it sent, and the one its rocket listed
         * it with. Empty: none.
         */
        val flightIds: List<Int> = emptyList(),
        /**
         * The marks of the frames it sent in the air. null: the summary has
         * none (an app from before); empty: the log has none.
         */
        val frames: Set<Long>? = null,
        val maxAltitudeM: Double? = null,
        val landing: FlightLanding? = null,
        /**
         * When its log ended: the time in its file's name, where a phone had
         * set the rocket's clock.
         */
        val endedAt: Instant? = null,
        /** Base station logs put on this flight by hand, and taken off. */
        val added: List<String> = emptyList(),
        val removed: List<String> = emptyList(),
    )

    /** One flight a base station heard, from its log's summary file. */
    public data class Heard(
        /** The base station log's name. */
        val log: String,
        /** Which of the flights in that log. */
        val index: Int,
        val networkId: Int? = null,
        val rocketId: Int,
        val flightIds: List<Int> = emptyList(),
        val frames: Set<Long>? = null,
        val maxAltitudeM: Double? = null,
        val landing: FlightLanding? = null,
        /**
         * The landing was heard, so the log has the whole flight from where
         * it begins.
         */
        val landed: Boolean = false,
        /**
         * When the flight was first and last heard in the air (the landing,
         * where it was heard), where a phone had set the base station's clock.
         */
        val from: Instant? = null,
        val to: Instant? = null,
    )

    // ── The verdict on one flight and one heard flight ──────────────────

    /** How a log came to be on a flight. [key] is its name in the shared cases. */
    public enum class Basis(public val key: String) {
        FRAMES("frames"), ID("id"), TIMES("times"), HAND("hand"),
    }

    /** Why a log is not a flight's. [key] is its name in the shared cases. */
    public enum class Why(public val key: String) {
        ROCKET("rocket"), FRAMES("frames"), ID("id"), TIMES("times"), ALTITUDE("altitude"), LANDING("landing"),
    }

    public sealed interface Verdict {
        public data class Same(val basis: Basis) : Verdict
        public data class Different(val why: Why) : Verdict

        /** Nothing says either way: not put together. */
        public data object Unsure : Verdict
    }

    /** This many frames in both logs prove one flight. */
    public const val FRAMES_FOR_SAME: Int = 3

    /** With this many in each and none in both, they are two flights. */
    public const val FRAMES_FOR_DIFFERENT: Int = 20

    /**
     * A phone set each clock, so they agree to seconds; this is for two
     * phones and a rocket that names its file a moment early.
     */
    public const val CLOCK_SLACK_S: Long = 120

    /**
     * A rocket ends its log when it lands. Lost by the radio on the way down,
     * it may land this long after it was last heard.
     */
    public const val ENDS_WITHIN_S: Long = 900

    /**
     * A log left recording ends later than that; one that ended this long
     * after is another day's.
     */
    public const val ENDS_NEVER_AFTER_S: Long = 12 * 3600

    /**
     * The log's own highest altitude and the rocket's count by radio differ:
     * the pressure pulse of an ejection charge reads as height in one of them.
     */
    public const val ALTITUDE_SLACK_M: Double = 30.0
    public const val ALTITUDE_SLACK_SHARE: Double = 0.35
    public const val LANDING_SLACK_M: Double = 1000.0

    public fun verdict(r: Rocket, h: Heard): Verdict {
        if (!sameRocket(r, h)) return Verdict.Different(Why.ROCKET)

        val mine = r.frames
        val theirs = h.frames
        if (mine != null && theirs != null) {
            val both = mine.count { it in theirs }
            if (both >= FRAMES_FOR_SAME) return Verdict.Same(Basis.FRAMES)
            if (both == 0 && mine.size >= FRAMES_FOR_DIFFERENT && theirs.size >= FRAMES_FOR_DIFFERENT &&
                mine.size < RadioFrames.KEPT && theirs.size < RadioFrames.KEPT
            ) {
                return Verdict.Different(Why.FRAMES)
            }
        }

        val times = timesAgree(r, h)
        if (times == false) return Verdict.Different(Why.TIMES)
        if (altitudesDiffer(r, h)) return Verdict.Different(Why.ALTITUDE)
        if (landingsDiffer(r, h)) return Verdict.Different(Why.LANDING)

        if (r.flightIds.isNotEmpty() && h.flightIds.isNotEmpty()) {
            return if (r.flightIds.none { it in h.flightIds }) Verdict.Different(Why.ID) else Verdict.Same(Basis.ID)
        }
        return if (times == true) Verdict.Same(Basis.TIMES) else Verdict.Unsure
    }

    /**
     * Both logs name the same rocket and the same flight ID. Only then does a
     * flight's page say why a log was not added: with another ID, or from
     * another rocket, it was never this flight's.
     */
    public fun sameNumbers(r: Rocket, h: Heard): Boolean =
        sameRocket(r, h) && r.flightIds.any { it in h.flightIds }

    private fun sameRocket(r: Rocket, h: Heard): Boolean {
        if (r.rocketId != null && r.rocketId != h.rocketId) return false
        // 0 is no network set (LandingLog.sameRocket reads it so too).
        val a = r.networkId
        val b = h.networkId
        return !(a != null && b != null && a != 0 && b != 0 && a != b)
    }

    /**
     * true: the rocket's log ended when this flight did. false: it cannot
     * have. null: a clock was not set, or the log ended some hours later.
     */
    private fun timesAgree(r: Rocket, h: Heard): Boolean? {
        val ended = r.endedAt ?: return null
        val from = h.from ?: return null
        val to = h.to ?: return null
        if (ended < from.minusSeconds(CLOCK_SLACK_S) || ended > to.plusSeconds(ENDS_NEVER_AFTER_S)) return false
        return if (ended <= to.plusSeconds(ENDS_WITHIN_S)) true else null
    }

    private fun altitudesDiffer(r: Rocket, h: Heard): Boolean {
        val log = r.maxAltitudeM ?: return false
        val radio = h.maxAltitudeM ?: return false
        val slack = max(ALTITUDE_SLACK_M, ALTITUDE_SLACK_SHARE * max(log, radio))
        // What the radio brought is the rocket's own highest so far: lost on
        // the way up, it is lower than the log's and no difference.
        return if (h.landed) abs(log - radio) > slack else radio - log > slack
    }

    private fun landingsDiffer(r: Rocket, h: Heard): Boolean {
        val a = r.landing?.takeIf { it.landed } ?: return false
        val b = h.landing?.takeIf { it.landed } ?: return false
        return distanceM(a, b) > LANDING_SLACK_M
    }

    private fun distanceM(a: FlightLanding, b: FlightLanding): Double {
        val rad = Math.PI / 180
        val dLat = (b.lat - a.lat) * rad
        val dLon = (b.lon - a.lon) * rad
        val s = sin(dLat / 2) * sin(dLat / 2) +
            cos(a.lat * rad) * cos(b.lat * rad) * sin(dLon / 2) * sin(dLon / 2)
        return 2 * 6_371_000 * asin(min(1.0, sqrt(s)))
    }

    // ── A whole phone ───────────────────────────────────────────────────

    /** A base station log on a flight. */
    public data class Link(
        val log: String,
        /**
         * The flight in that log. null: added by hand, and no flight in it is
         * this rocket's.
         */
        val index: Int?,
        val basis: Basis,
    )

    /** A log with this flight's rocket and flight ID that was not added. */
    public data class Refusal(val log: String, val why: Why)

    public data class Pairs(
        /** By the rocket flight's name. A flight with none has no entry. */
        val links: Map<String, List<Link>> = emptyMap(),
        val refusals: Map<String, List<Refusal>> = emptyMap(),
    ) {
        /** The rocket flights a base station log is on. */
        public fun flights(log: String): List<String> =
            links.filterValues { list -> list.any { it.log == log } }.keys.sorted()

        /** The base station logs on a flight, each once. */
        public fun logs(flight: String): List<String> = links[flight].orEmpty().map { it.log }.distinct()
    }

    /** One flight of one log's summary. */
    private data class Spot(val log: String, val index: Int)

    /**
     * Every flight on the phone against every flight its base station logs
     * heard. [logs] is every base station log on the phone, by name: one added
     * by hand may have no flight the app could read.
     */
    public fun pair(rockets: List<Rocket>, heard: List<Heard>, logs: List<String>): Pairs {
        val links = LinkedHashMap<String, MutableList<Link>>()
        val proven = HashMap<Spot, MutableSet<String>>()
        val byTime = ArrayList<Pair<String, Spot>>()
        val refused = ArrayList<Triple<String, Spot, Why>>()

        for (r in rockets) {
            for (h in heard) {
                if (h.log in r.removed && h.log !in r.added) continue
                val spot = Spot(h.log, h.index)
                when (val v = verdict(r, h)) {
                    is Verdict.Same -> if (v.basis == Basis.TIMES) {
                        byTime += r.name to spot
                    } else {
                        links.getOrPut(r.name) { ArrayList() } += Link(h.log, h.index, v.basis)
                        proven.getOrPut(spot) { HashSet() } += r.name
                    }
                    is Verdict.Different ->
                        if (v.why != Why.ROCKET && v.why != Why.ID && sameNumbers(r, h)) refused += Triple(r.name, spot, v.why)
                    Verdict.Unsure -> Unit
                }
            }
        }

        // By its time alone, only where that leaves no choice: no other flight
        // fits what was heard, this flight fits nothing else in that log, and
        // what was heard is not already a flight's by its frames or its ID.
        for ((rocket, spot) in byTime) {
            val rivals = byTime.any { it.second == spot && it.first != rocket }
            val others = byTime.any { it.first == rocket && it.second.log == spot.log && it.second != spot }
            val taken = spot in proven || links[rocket].orEmpty().any { it.log == spot.log }
            if (!rivals && !others && !taken) {
                links.getOrPut(rocket) { ArrayList() } += Link(spot.log, spot.index, Basis.TIMES)
            }
        }

        // By hand: the log whole, and the part of it that is this rocket's
        // where the app can tell.
        for (r in rockets) {
            for (log in r.added) {
                if (log !in logs) continue
                val inLog = heard.filter { it.log == log }
                val index = inLog.firstOrNull { it.rocketId == r.rocketId }?.index ?: inLog.singleOrNull()?.index
                if (links[r.name].orEmpty().none { it.log == log }) {
                    links.getOrPut(r.name) { ArrayList() } += Link(log, index, Basis.HAND)
                }
            }
        }

        val outLinks = links.filterValues { it.isNotEmpty() }
            .mapValues { (_, list) -> list.sortedWith(compareBy({ it.log }, { it.index ?: -1 })) }
        // Why a log was not added, unless it is on the flight after all, or
        // what it heard has been found to be another flight.
        val outRefusals = LinkedHashMap<String, MutableList<Refusal>>()
        for ((rocket, spot, why) in refused) {
            val onFlight = outLinks[rocket].orEmpty().any { it.log == spot.log }
            val anothers = proven[spot].orEmpty().any { it != rocket }
            val said = outRefusals[rocket].orEmpty().any { it.log == spot.log }
            if (!onFlight && !anothers && !said) outRefusals.getOrPut(rocket) { ArrayList() } += Refusal(spot.log, why)
        }
        return Pairs(outLinks, outRefusals)
    }

    // ── Words ───────────────────────────────────────────────────────────

    public const val SECTION_TITLE: String = "Base Station Log"
    public const val ADD_TITLE: String = "Add a Base Station Log"
    public const val ADD_ANYWAY_TITLE: String = "Add Anyway"
    public const val REMOVE_TITLE: String = "Remove from This Flight"
    public const val REMOVE_NOTE: String = "A log removed from this flight stays on this phone, as an entry of its own."

    /** How the app came to put a log on a flight. */
    public fun text(basis: Basis): String = when (basis) {
        Basis.FRAMES -> "The same radio frames are in both logs."
        Basis.ID -> "The same flight ID, and the logs agree."
        Basis.TIMES -> "Recorded at the same time, with no flight ID to go by."
        Basis.HAND -> "Added by you."
    }

    /** Why a log with this flight's ID is not on it. null: nothing to say. */
    public fun text(why: Why): String? {
        val because = when (why) {
            Why.FRAMES -> "none of its radio frames are in this flight's log"
            Why.TIMES -> "it was recorded at another time"
            Why.ALTITUDE -> "its highest altitude does not fit this flight"
            Why.LANDING -> "the rocket came down somewhere else in it"
            Why.ROCKET, Why.ID -> return null
        }
        return "Not added: it has this flight's ID, but $because."
    }

    /**
     * What deleting a flight says of the base station logs on it: those on no
     * other flight go with it. null: none goes.
     */
    public fun deleteNote(logsGoing: Int, flights: Int = 1): String? {
        if (logsGoing <= 0) return null
        val logs = if (logsGoing == 1) "base station log is" else "$logsGoing base station logs are"
        return if (flights == 1) "Its $logs deleted with it." else "Their $logs deleted with them."
    }

    /** A flight's line in Saved Flights for the logs on it. */
    public fun listLine(logs: Int): String? = when {
        logs <= 0 -> null
        logs == 1 -> "With the base station's log"
        else -> "With $logs base station logs"
    }
}

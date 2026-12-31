package com.tinkerbug.tinkerrocket.session

/**
 * What the app says of a rocket outside a flight's own callouts (#2157
 * `T01-S6`, `T05-S6`, `GAP-E5`).  For every rocket on the dashboard; the
 * flight's callouts stay one rocket's ([FlightAnnouncer]).
 *
 * Two things only, by the owner's rule of 2026-12-29 that on the pad the voice
 * is kept for what means "do not fly":
 *
 *  - a rocket that was Ready to fly and turned red: "Do not fly", with why;
 *  - the radio no longer hearing a rocket, and hearing it again.
 *
 * Never said: "Ready to fly", an orange "Not ready", a rocket that came good
 * again, and a Bluetooth link that dropped or came back, a base station's or a
 * rocket's (that one was spoken for a few hours and was very annoying).
 * "Rocket link" is the radio, between a rocket and a base station.
 *
 * Pure rules: the app hands them each rocket's row once a second
 * ([FleetAlerts]) and speaks what comes back.  iOS twin: RocketCallouts.swift.
 * Both apps run the cases in tests_cpp/fixtures/app_behavior/voice_alerts.json
 * ("rockets").
 */
public class RocketCallouts {

    /** One rocket as its row has it. */
    public data class Facts(
        /** The same for as long as it is the same rocket. */
        val id: String,
        /** The rocket its board flies in. */
        val name: String,
        val phase: Phase,
        /** The verdict's colour and its words ([PadVerdict]).  NEUTRAL where it
         *  says nothing of readiness, as while it is held. */
        val level: StatusLevel,
        val headline: String,
        /** How long since a base station last heard it over the radio.  Null when
         *  none has: a rocket on its own Bluetooth link alone has no radio link
         *  to lose. */
        val radioSilentMs: Long? = null,
        /** From when a rocket on the pad counts as lost: a minute, more where a
         *  region spaces the frames on the pad ([LoraPadPacing]). */
        val lostAfterMs: Long = LoraPadPacing.USUAL_LOST_MS,
        /** The flight's callouts are this rocket's. */
        val isVoice: Boolean = false,
        /** The base station that hears it has no Bluetooth link to the phone just
         *  now: nobody can say whether the radio still hears the rocket. */
        val baseDown: Boolean = false,
    ) {
        public enum class Phase {
            /** On the ground before a flight, starting and calibrating too. */
            PAD,
            FLIGHT,

            /** Landed, or its landing was called from the prediction. */
            LANDED,

            /** The flight computer is off, or a Power off is on its way. */
            OFF,
        }
    }

    /** One thing to say. */
    public data class Line(
        val rocket: String,
        /** As the voice says it, with the rocket in front where more than one is
         *  on the dashboard: "Atlas. Do not fly. Channel 2 open." */
        val spoken: String,
    )

    private class Memory {
        /** It stood Ready to fly on this stay on the pad, and nothing was said
         *  against it since.  A rocket that is still being set up never was, so
         *  what it lacks is on the screen only. */
        var wasReady = false

        /** Since when it is red. */
        var stopSinceMs: Long? = null
        var lostSaid = false
        var baseDown = false

        /** When its base station came back: the silence before that proves
         *  nothing of the radio. */
        var baseBackAtMs: Long? = null
        val saidAtMs = mutableMapOf<String, Long>()
    }

    private var memory: Map<String, Memory> = emptyMap()

    /**
     * @param rockets every rocket on the dashboard, in its order
     * @return what to say now, in that order.  Nothing is ever said twice for
     *   one change.
     */
    public fun note(rockets: List<Facts>, nowMs: Long): List<Line> {
        val names = rockets.distinctBy { it.name }.size > 1
        val next = mutableMapOf<String, Memory>()
        val lines = rockets.mapNotNull { rocket ->
            val m = memory[rocket.id] ?: Memory()
            next[rocket.id] = m
            step(rocket, m, nowMs)?.let {
                Line(rocket.id, VoiceWords.named(if (names) rocket.name else null, it))
            }
        }
        // A rocket that left the dashboard is forgotten: the flier took it off.
        memory = next
        return lines
    }

    /**
     * Whether the radio has lost it.  After the landing it goes quiet for
     * whoever is not standing next to it, which is no news.
     */
    private fun isLost(r: Facts, silentMs: Long): Boolean = when (r.phase) {
        Facts.Phase.PAD -> silentMs >= r.lostAfterMs
        Facts.Phase.FLIGHT -> r.isVoice && silentMs >= FLIGHT_LOST_MS
        Facts.Phase.LANDED, Facts.Phase.OFF -> false
    }

    private fun step(r: Facts, m: Memory, nowMs: Long): String? {
        fun free(sentence: String): Boolean = m.saidAtMs[sentence]?.let { nowMs - it >= REPEAT_MS } ?: true

        if (m.baseDown && !r.baseDown) m.baseBackAtMs = nowMs
        m.baseDown = r.baseDown

        val heard = r.radioSilentMs
        if (!r.baseDown && heard != null) {
            val silent = minOf(heard, m.baseBackAtMs?.let { nowMs - it } ?: heard)
            if (isLost(r, silent)) {
                if (m.lostSaid || !free(VoiceWords.ROCKET_LINK_LOST)) return null
                m.lostSaid = true
                m.saidAtMs[VoiceWords.ROCKET_LINK_LOST] = nowMs
                return VoiceWords.ROCKET_LINK_LOST
            }
            // Heard again, and not only believed to be.
            if (m.lostSaid && heard < FLIGHT_LOST_MS) {
                m.lostSaid = false
                return VoiceWords.ROCKET_LINK_BACK
            }
        }

        if (r.phase != Facts.Phase.PAD) {
            // The flight has its own callouts, and what comes after it is a new
            // stay on the pad.
            m.wasReady = false
            m.stopSinceMs = null
            return null
        }
        when (r.level) {
            StatusLevel.OK -> {
                m.wasReady = true
                m.stopSinceMs = null
            }
            StatusLevel.CAUTION, StatusLevel.NEUTRAL -> m.stopSinceMs = null
            StatusLevel.STOP -> {
                if (!m.wasReady) return null
                val since = m.stopSinceMs ?: nowMs
                m.stopSinceMs = since
                if (nowMs - since < HOLD_MS) return null
                val spoken = VoiceWords.verdict(r.headline)
                // Said a moment ago, of the same fault coming and going: it waits.
                if (!free(spoken)) return null
                m.wasReady = false
                m.stopSinceMs = null
                m.saidAtMs[spoken] = nowMs
                return spoken
            }
        }
        return null
    }

    public companion object {
        /** A red verdict has to stand this long before it is said: a reading that
         *  comes and goes says nothing. */
        public const val HOLD_MS: Long = 5_000

        /** The same sentence about the same rocket, at most this often. */
        public const val REPEAT_MS: Long = 60_000

        /** In flight the rocket sends twice a second, so this much silence is a
         *  lost link.  On the pad it is the row's own minute. */
        public const val FLIGHT_LOST_MS: Long = 5_000
    }
}

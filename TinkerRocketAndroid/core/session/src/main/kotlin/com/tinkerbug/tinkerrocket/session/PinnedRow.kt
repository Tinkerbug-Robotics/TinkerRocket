package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth

/**
 * What the three lines of a rocket's pinned row say, from its newest frame:
 * name, phase and how old the data is; the one thing that matters in this
 * phase; and four slots (Pyro, Battery, GNSS, Log).  Pure rules, no views.
 *
 * iOS twin: PinnedRow.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json, words included.
 */
public data class PinnedRow(
    val phase: DisplayPhase,
    /** How old the data is, in words, and its colour: old is orange, lost red. */
    val age: Slot,
    val headline: Headline,
    /** Also when [headline] shows something else, for the cards under the row. */
    val verdict: PadVerdict,
    val pyro: Slot,
    val battery: Slot,
    val gnss: Slot,
    val log: Slot,
    /** A simulated flight: the phase and the numbers are those of a real one, so the row says so. */
    val sim: Boolean = false,
) {
    /** One of the four slots of line 3. */
    public data class Slot(val text: String, val level: StatusLevel = StatusLevel.NEUTRAL)

    /** How far off the rocket is, seen from the phone. */
    public data class Away(val distanceM: Double, val bearingDeg: Double) {
        public companion object {
            /** [phone]: latitude, longitude. */
            public fun between(phone: Pair<Double, Double>, fix: LastValidRocketFix): Away = Away(
                DriftCast.haversineM(phone.first, phone.second, fix.latitude, fix.longitude),
                DriftCast.bearingDeg(phone.first, phone.second, fix.latitude, fix.longitude),
            )
        }
    }

    /** Line 2, which changes with the phase. */
    public sealed interface Headline {
        public data class Verdict(val verdict: PadVerdict) : Headline

        /** Above the ground, and up (+) or down. */
        public data class Flight(val altitudeM: Double?, val rateMps: Double?) : Headline
        public data class Recovery(val away: Away) : Headline
    }

    /** The verdict is on line 2 and has reasons: a tap on the row opens them right under it. */
    public val opensReasons: Boolean
        get() = headline is Headline.Verdict && headline.verdict.reasons.isNotEmpty()

    public companion object {
        /**
         * @param away the last fix as seen from the phone; null when either
         *   position is unknown.
         */
        public fun of(
            t: TelemetryData,
            relayed: Boolean,
            freshness: RocketFreshness,
            nowMs: Long,
            away: Away? = null,
            known: PadVerdict.Known = PadVerdict.Known(),
            powerOffSent: Boolean = false,
        ): PinnedRow {
            if (powerOffSent) {
                val sent = PadVerdict.powerOffSent
                return PinnedRow(
                    DisplayPhase.POWER_OFF_SENT, ageSlot(freshness, nowMs), Headline.Verdict(sent), sent,
                    pyro = Slot("Not Known", StatusLevel.CAUTION), battery = Slot("—"), gnss = Slot("—"), log = Slot("—"),
                )
            }
            val phase = DisplayPhase.of(t, relayed)
            val staleAge = freshness.staleAgeSec(nowMs)
            // On the ground, or out of the radio's reach: someone will walk to it.
            val down = phase == DisplayPhase.LANDED || (phase.inFlight && freshness is RocketFreshness.Lost)
            val verdict = PadVerdict.of(t, relayed, staleAge, known)
            return PinnedRow(
                phase = phase,
                age = ageSlot(freshness, nowMs),
                headline = headline(t, phase, down, away, verdict),
                verdict = verdict,
                pyro = pyroSlot(t, phase, relayed, held = staleAge != null, down = down),
                battery = batterySlot(t),
                gnss = gnssSlot(t, phase),
                log = logSlot(t, phase),
                sim = SimBanner.isTagged(t, phase),
            )
        }

        // ── Line 1 ───────────────────────────────────────────────────────

        private fun ageSlot(freshness: RocketFreshness, nowMs: Long): Slot = when (freshness) {
            RocketFreshness.Live -> Slot("Now")
            is RocketFreshness.Paced -> Slot(RocketFreshness.ageText(freshness.ageMs))
            is RocketFreshness.Stale -> Slot("${RocketFreshness.ageText(freshness.ageMs)} Old", StatusLevel.CAUTION)
            is RocketFreshness.Lost -> Slot(
                freshness.lastSeenMs?.let { "Lost ${RocketFreshness.ageText(nowMs - it)}" } ?: "Not Heard Yet",
                StatusLevel.STOP,
            )
        }

        // ── Line 2 ───────────────────────────────────────────────────────

        private fun headline(
            t: TelemetryData,
            phase: DisplayPhase,
            down: Boolean,
            away: Away?,
            verdict: PadVerdict,
        ): Headline = when {
            away != null && down -> Headline.Recovery(away)
            phase.inFlight -> Headline.Flight(t.pressureAlt?.toDouble(), t.altitudeRate?.toDouble())
            else -> Headline.Verdict(verdict)
        }

        // ── Line 3 ───────────────────────────────────────────────────────

        /**
         * [held]: the newest frame is old. On the pad an old reading is not
         * shown as continuity at all (#297); in flight it is the last reading,
         * and the age on line 1 says so. [down]: someone will walk to it, and
         * through the base station this row is all they have (owner,
         * 2026-12-28).
         */
        private fun pyroSlot(
            t: TelemetryData,
            phase: DisplayPhase,
            relayed: Boolean,
            held: Boolean,
            down: Boolean,
        ): Slot {
            val enabled = PadVerdict.enabledChannels(t)
            // SAFE is only said of live Bluetooth data (docs/glossary.md): once
            // the link is gone, another phone can power it on.
            if (phase == DisplayPhase.OFF) return if (held) Slot("Not Known", StatusLevel.CAUTION) else Slot("SAFE")
            if (phase.saysNothing) return Slot("—")
            if (phase == DisplayPhase.DESCENT || phase == DisplayPhase.LANDED) {
                if (t.simActive) return Slot("Sim")
                if (PadVerdict.firedUnknown(t, relayed, lost = down).isNotEmpty()) {
                    return if (down) Slot("Treat as Live", StatusLevel.CAUTION)
                    else Slot(PyroLadder.Mark.NOT_REPORTED.text)
                }
                if (enabled.isEmpty()) return Slot("None Enabled")
                if (phase == DisplayPhase.DESCENT) {
                    val fired = PadVerdict.firedChannels(t, relayed)
                    return Slot("${enabled.count(fired::contains)}/${enabled.size} FIRED")
                }
                // Every one of them fired. That the board is locked too is not
                // said here: LOCKED never stands without the charge words
                // (docs/glossary.md).
                val live = PadVerdict.unfiredChannels(t, relayed).firstOrNull()
                    ?: return Slot("${enabled.size}/${enabled.size} FIRED")
                return Slot("CH$live Not Fired", StatusLevel.STOP)
            }
            if (!t.hasSensorHealth) return Slot("—")
            if (held && !phase.inFlight) return Slot("No Data")
            if (!phase.inFlight) {
                for (ch in 1..4) {
                    if (PadVerdict.wiredNotEnabled(t, ch)) return Slot("CH$ch Not Enabled", StatusLevel.STOP)
                    if (t.pyroHealth(ch) != SensorHealth.BAD) continue
                    val invalid = t.pyroMeasuredContinuity(ch) == SensorHealth.OK
                    return Slot(if (invalid) "CH$ch Invalid" else "CH$ch OPEN", StatusLevel.STOP)
                }
                enabled.firstOrNull { t.pyroHealth(it) == SensorHealth.DEGRADED }?.let { ch ->
                    return Slot("CH$ch Not Read", StatusLevel.CAUTION)
                }
            }
            if (enabled.isEmpty()) return Slot("None Enabled")
            if (!phase.inFlight && PadVerdict.noFlightBattery(t)) {
                return Slot(PyroReading.NEEDS_BATTERY, StatusLevel.CAUTION)
            }
            return Slot("${enabled.count { t.pyroHealth(it) == SensorHealth.OK }}/${enabled.size} CONT")
        }

        /**
         * The charge in percent (user, 2026-12-28); the volts while the rocket
         * sends none (a LiFePO4 pack has none), and where a percentage would
         * mislead: a pack too high for the board would read 100%, and no pack
         * at all 0%.
         */
        private fun batterySlot(t: TelemetryData): Slot {
            val volts = t.voltage ?: return Slot("—")
            val noPack = t.hasSensorHealth && t.battHealth == SensorHealth.NA
            val soc = t.soc?.takeIf { it.isFinite() && !noPack && t.batteryHighAdvisoryText == null }
            return Slot(
                soc?.let(PadVerdict::percentText) ?: PadVerdict.voltsText(volts),
                when (t.battHealth) {
                    SensorHealth.BAD -> StatusLevel.STOP
                    SensorHealth.DEGRADED -> StatusLevel.CAUTION
                    SensorHealth.OK, SensorHealth.NA -> StatusLevel.NEUTRAL
                },
            )
        }

        public fun gnssSlot(t: TelemetryData, phase: DisplayPhase): Slot {
            if (phase.saysNothing) return Slot("—")
            val fix = if (t.numSats > 0) "3D · ${t.numSats}" else "3D"
            if (t.gnssHealth != SensorHealth.OK) {
                if (t.noGnssReason == TelemetryData.NoGnssReason.NO_ANSWER) return Slot("No Answer", StatusLevel.CAUTION)
                if (t.noGnssReason == TelemetryData.NoGnssReason.LEFT_OUT) return Slot("Off", StatusLevel.CAUTION)
            }
            return when (t.gnssHealth) {
                // The navigation filter started without GNSS and has not taken this fix.
                SensorHealth.OK -> Slot(fix, if (t.gnssAbsentMode) StatusLevel.CAUTION else StatusLevel.NEUTRAL)
                SensorHealth.DEGRADED -> Slot(fix, StatusLevel.CAUTION)
                SensorHealth.BAD -> Slot("No Fix", StatusLevel.CAUTION)
                SensorHealth.NA -> when {   // not reported: older firmware
                    t.numSats > 0 -> Slot(fix)
                    t.numSatsReceived -> Slot("No Fix", StatusLevel.CAUTION)
                    else -> Slot("—")
                }
            }
        }

        /**
         * The flight log starts by itself at launch, so on the pad "not
         * recording" is right and says when it will be.
         */
        private fun logSlot(t: TelemetryData, phase: DisplayPhase): Slot = when {
            phase.saysNothing -> Slot("—")
            phase == DisplayPhase.LANDED -> Slot("Ended")
            phase.inFlight -> when {
                t.rocketLoggingActive -> Slot("Recording")
                t.flagsReceived -> Slot("Not Recording", StatusLevel.STOP)
                else -> Slot("—")
            }
            t.storageHealth == SensorHealth.BAD -> Slot("Won't Record", StatusLevel.CAUTION)
            t.rocketLoggingActive -> Slot("Recording")
            t.storageHealth == SensorHealth.DEGRADED -> Slot("Space Low", StatusLevel.CAUTION)
            else -> Slot("Starts at Launch")
        }
    }
}

/**
 * What a tap on another rocket's row does.
 *
 * The whole dashboard switches: cards, arrow, voice, the pyro test's target
 * and the rocket the base station follows (owner, 2026-12-27). Nothing may
 * show one rocket and act on another.
 *
 * The base station's radio keeps every tracked rocket's hopping only while
 * three rockets' frames fit its half second (`bs_tx_slots::airtimeFits`). At a
 * slower setting it follows one, so switching away from a rocket in the air can
 * lose it. Then the tap asks first.
 */
public enum class RowTap {
    SELECT,

    /** The rocket it would let go of is in the air. */
    CONFIRM;

    public companion object {
        public const val CONFIRM_TITLE: String = "Switch while a rocket is in the air?"

        /** [lost]: nothing has heard it for a minute, so where it is now nobody knows. */
        public fun confirmText(flying: String, lost: Boolean, target: String): String =
            "$flying ${if (lost) "was last heard" else "is"} in flight. At this radio setting the Tinker Base can" +
                " follow only one rocket, so switching to $target may lose $flying's telemetry."

        /**
         * @param followed the phase of the rocket the base station follows;
         *   null when it follows none or the tapped one.
         * @param sf with [bwKHz] and [cr], its radio settings; null when not
         *   read yet, which counts as slow.
         */
        public fun of(followed: DisplayPhase?, sf: Int?, bwKHz: Double?, cr: Int?): RowTap = when {
            followed == null || !followed.inFlight -> SELECT
            sf == null || bwKHz == null || cr == null -> CONFIRM
            followsAll(sf, bwKHz, cr) -> SELECT
            else -> CONFIRM
        }

        /**
         * `bs_tx_slots::airtimeFits`: a FAST frame and its 30 ms guard, three
         * times in 500 ms.
         */
        public fun followsAll(sf: Int, bwKHz: Double, cr: Int): Boolean =
            (LoraPadPacing.timeOnAirMs(LoraPadPacing.FAST_FRAME_BYTES, sf, bwKHz, cr) + 30) * 3 <= 500
    }
}

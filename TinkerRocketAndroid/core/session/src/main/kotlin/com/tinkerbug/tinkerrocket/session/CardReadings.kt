package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BatteryType
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.formatFixed
import kotlin.math.abs
import kotlin.math.floor

/*
 * What the dashboard's cards say of the newest frame: the Flight card's
 * numbers, the rocket's battery, the satellite lock and the radio's strength.
 * Pure rules, no views (#2157, T07-S3, S6, S7, S9).
 *
 * iOS twin: CardReadings.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/card_readings.json, words included.
 */

/**
 * The Flight card. In the air the height and the up or down rate are large
 * enough to read at arm's length, and after landing the two highest are. The
 * top speed is the whole speed on the way up, so it never stands with the rate
 * (user, 2026-12-30).
 */
public data class FlightReading(
    val large: List<Figure> = emptyList(),
    val small: List<Figure> = emptyList(),
    /** Under the live two, in one line: "Max 2841 ft AGL · 548 ft/s, Mach 0.49". */
    val highest: String? = null,
) {
    public data class Figure(val label: String, val text: String)

    public companion object {
        public fun of(t: TelemetryData, phase: DisplayPhase, units: UnitSystem): FlightReading {
            val all = all(t, units)
            return when {
                phase.inFlight -> FlightReading(
                    large = all.subList(0, 2),
                    highest = listOfNotNull(
                        t.maxAltM?.let { height(it, units) + " AGL" }, t.maxSpeedMps?.let { topSpeed(it, units) },
                    ).takeIf { it.isNotEmpty() }?.joinToString(" · ", prefix = "Max "),
                )
                // The Mach number on its own: beside the speed it is too long for large digits.
                phase == DisplayPhase.LANDED -> FlightReading(
                    large = listOf(
                        all[2],
                        Figure("Max Speed", t.maxSpeedMps?.let { UnitFormatter.speed(it.toDouble(), units, decimals = 0) } ?: "—"),
                    ),
                    small = listOfNotNull(all[0], mach(t.maxSpeedMps)?.let { Figure("Max Mach", it) }),
                )
                else -> FlightReading(small = all.subList(0, 2))
            }
        }

        /** The height, the rate and the two highest, as the Details page lists them. */
        public fun all(t: TelemetryData, units: UnitSystem): List<Figure> = listOf(
            Figure("Altitude AGL", height(t.pressureAlt, units)),
            rate(t, units),
            Figure("Max Altitude AGL", height(t.maxAltM, units)),
            Figure("Max Speed", topSpeed(t.maxSpeedMps, units)),
        )

        private fun height(meters: Float?, units: UnitSystem): String =
            meters?.let { UnitFormatter.altitude(it.toDouble(), units) } ?: "—"

        /** Up (+) or down (−); past apogee how fast it comes down, without a sign. */
        private fun rate(t: TelemetryData, units: UnitSystem): Figure {
            val label = "Vertical Speed"
            val mps = t.altitudeRate?.toDouble() ?: return Figure(label, "—")
            val text = UnitFormatter.speed(abs(mps), units, decimals = 0)
            if (t.pastApogee && mps <= 0) return Figure("Descent Rate", text)
            // Nothing that reads 0 has a direction.
            val zero = text == UnitFormatter.speed(0.0, units, decimals = 0)
            return Figure(label, (if (zero) "" else if (mps < 0) "−" else "+") + text)
        }

        /** "548 ft/s, Mach 0.49". */
        private fun topSpeed(mps: Float?, units: UnitSystem): String {
            if (mps == null) return "—"
            return UnitFormatter.speed(mps.toDouble(), units, decimals = 0) + (mach(mps)?.let { ", Mach $it" } ?: "")
        }

        /** By the speed of sound at sea level. A tenth of it is not worth saying. */
        private fun mach(mps: Float?): String? =
            mps?.let { it / 340.3 }?.takeIf { it >= 0.1 }?.let { formatFixed(it, 2) }
    }
}

/**
 * One board's row of the Battery card. The volts lead, in the colour of the
 * battery's health dot and with a word for it: they are what the flight
 * computer judges by. The charge is only worked out from them, so it is whole
 * and marked "~".
 */
public data class BatteryReading(
    val volts: PinnedRow.Slot,
    /**
     * Under the volts; null where nothing judges them, and for a LiFePO4 pack,
     * whose Charge reading is that word.
     */
    val word: String?,
    val charge: String,
    /** Under the row: what the pack needs. Null once it can no longer be changed,
     *  and where the board flies on no pack of its type. */
    val note: String? = null,
) {
    public companion object {
        public fun rocket(t: TelemetryData, phase: DisplayPhase): BatteryReading {
            val code = t.batteryCode
            val health = t.battHealth
            val volts = t.voltage
            val (level, word) = when (health) {
                SensorHealth.OK -> StatusLevel.OK to "OK"
                SensorHealth.DEGRADED -> StatusLevel.CAUTION to "Low"
                SensorHealth.BAD -> StatusLevel.STOP to if (t.batteryHighAdvisoryText == null) "Too Low" else "Too High"
                SensorHealth.NA -> StatusLevel.NEUTRAL to null
            }
            // Where the pinned row shows volts and no percentage, a percentage
            // would mislead: no pack at all reads 0%, one too high for the board 100%.
            val unsure = (t.hasSensorHealth && health == SensorHealth.NA) || t.batteryHighAdvisoryText != null
            val charge = if (code == BatteryCode.PERCENT) {
                t.soc?.takeIf { it.isFinite() && !unsure }?.let { "~" + PadVerdict.percentText(it) }
            } else {
                BatteryText.charge(code, volts, health)
            }
            val flying = phase.inFlight || phase == DisplayPhase.LANDED
            // A LiFePO4 pack that the board does not start on: no voltage makes it ready.
            val unfit = code == BatteryCode.LIFEPO4_UNFIT
            return BatteryReading(
                volts = PinnedRow.Slot(voltsText(volts), if (volts == null) StatusLevel.NEUTRAL else level),
                word = if (volts == null || code != BatteryCode.PERCENT) null else word,
                charge = charge ?: "—",
                note = if (flying || unfit || volts == null) null else note(code.type),
            )
        }

        /** The base station's cell, by the app's own two lines ([BaseBatteryWatch]). */
        public fun base(t: TelemetryData, level: StatusLevel): BatteryReading = BatteryReading(
            volts = PinnedRow.Slot(voltsText(t.bsVoltage), level),
            word = when (level) {
                StatusLevel.CAUTION -> "Low"
                StatusLevel.STOP -> "Very Low"
                else -> null
            },
            charge = t.bsSoc?.takeIf { it.isFinite() }?.let { "~" + PadVerdict.percentText(it) } ?: "—",
        )

        /** The verdict's own two limits ([PadVerdict]). */
        private fun note(type: BatteryType): String =
            "Minimum to fly: ${PadVerdict.voltsText(type.minVolts)}. Ready from ${PadVerdict.voltsText(type.readyVolts)}." +
                if (type == BatteryType.LIPO) " The charge is an estimate from the voltage." else ""

        /** Rounded down: 6.998 V must not read "7.00 V" in red. */
        public fun voltsText(volts: Float?): String {
            if (volts == null || !volts.isFinite()) return "—"
            return formatFixed(floor(volts.toDouble() * 100 + 0.01) / 100, 2) + " V"
        }
    }
}

/**
 * How good the satellite lock is, in one line and in the colour of the GNSS
 * health dot: the Position card, the GNSS page and the bar on the Signal card.
 */
public object GnssReading {
    /**
     * @param hadFix a position is known from before, so the lock was lost and
     *   is not still to come.
     */
    public fun line(t: TelemetryData, hadFix: Boolean): PinnedRow.Slot {
        val sats = t.numSats
        val used = if (sats > 0) " · $sats Satellite${if (sats == 1) "" else "s"}" else ""
        val none = if (hadFix) "No Fix" else "No Fix Yet"
        val reason = t.noGnssReason.takeIf { t.gnssHealth != SensorHealth.OK }
        val text = when {
            reason == TelemetryData.NoGnssReason.NO_ANSWER -> "GNSS Not Answering"
            reason == TelemetryData.NoGnssReason.LEFT_OUT -> "GNSS Off"
            t.gnssHealth == SensorHealth.OK -> "3D Fix$used"
            t.gnssHealth == SensorHealth.DEGRADED -> "Weak Fix$used"
            t.gnssHealth == SensorHealth.BAD -> none
            // Not reported: older firmware, or the flight computer is off.
            sats > 0 -> "3D Fix$used"
            else -> if (t.numSatsReceived) none else "—"
        }
        return PinnedRow.Slot(text, level(t.gnssHealth))
    }

    /** The bar's colour: what the dot says, not how many satellites there are. */
    public fun level(health: SensorHealth): StatusLevel = when (health) {
        SensorHealth.OK -> StatusLevel.OK
        SensorHealth.DEGRADED -> StatusLevel.CAUTION
        SensorHealth.BAD -> StatusLevel.STOP
        SensorHealth.NA -> StatusLevel.NEUTRAL
    }

    /** Under the bar. */
    public fun bar(t: TelemetryData): String = "${t.numSats} sat${if (t.numSats == 1) "" else "s"}"

    /** The narrowest it is drawn, so that a tenth satellite moves nothing. */
    public const val BAR_MIN_WIDTH: String = "88 sats"
}

/** The strength of a radio link, under its bar. */
public object StrengthReading {
    public fun text(dbm: Float?): String =
        if (dbm == null || !dbm.isFinite()) "—" else formatFixed(dbm.toDouble(), 0) + " dBm"

    /** The narrowest it is drawn: a reading going from -99 to -100 dBm moves nothing. */
    public const val MIN_WIDTH: String = "-888 dBm"
}

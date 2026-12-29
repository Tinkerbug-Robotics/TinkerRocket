package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.NoGnssReason
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealthRow

/**
 * What a health dot's page says when the dot is not green: why, what to do, and
 * what it means for a flight flown like this (user, 2026-12-28).
 *
 * Why and what to do are the verdict's own reason where it has one
 * ([PadVerdict.Reason]), so the page and the bar cannot disagree.  The Mag and
 * GNSS IMU dots never hold the rocket back, so they have their words here.
 * What each means for the flight is what the flight computer does without it.
 *
 * iOS twin: DotDetail.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json ("dots"), words included.
 */
public data class DotDetail(
    val title: String,
    val why: String,
    /** "" where there is nothing to do. */
    val fix: String,
    /** "" for a dot that is green (again). */
    val flight: String,
) {
    public companion object {
        public const val WHY_TITLE: String = "Why"
        public const val FIX_TITLE: String = "What to Do"

        /** Over [flight]. */
        public fun flightTitle(state: SensorHealth): String =
            if (state == SensorHealth.NA) "In Flight" else "If You Fly Anyway"

        /** The dot's colour in a word, for TalkBack. */
        public fun word(state: SensorHealth): String = when (state) {
            SensorHealth.OK -> "Good"
            SensorHealth.DEGRADED -> "Orange"
            SensorHealth.BAD -> "Red"
            SensorHealth.NA -> "Gray"
        }

        /** A green dot has nothing to explain. */
        public fun opens(row: SensorHealthRow): Boolean = row.state != SensorHealth.OK

        public fun of(row: SensorHealthRow, t: TelemetryData, relayed: Boolean, known: PadVerdict.Known): DotDetail {
            val title = title(row.name)
            // The page stays open while the dot turns green.
            if (row.state == SensorHealth.OK) return DotDetail(title, "It is good now.", "", "")
            val pyro = row.name.startsWith("Pyro")
            // The one gray "Pyro" stands for every channel.
            val reasons = PadVerdict.padReasons(t, relayed, known).filter { reason ->
                val about = reason.about ?: return@filter false
                about == row.name || (pyro && about == "Pyro") || (row.name == "Pyro" && about.startsWith("Pyro"))
            }
            val own = words(row, known)
            return DotDetail(
                title,
                why = if (reasons.isEmpty()) own.first else reasons.joinToString(" ") { it.why },
                fix = if (reasons.isEmpty()) own.second
                else reasons.map { it.fix }.filter { it.isNotEmpty() }.joinToString(" "),
                flight = flight(row, t, known, itself = reasons.any { it.about == row.name }),
            )
        }

        private fun title(dot: String): String = when (dot) {
            "Pyro" -> "Pyro Channels"
            "Storage" -> "Flight Log Storage"
            "Mag" -> "Magnetometer"
            "EKF" -> "Navigation Filter"
            "GNSS IMU" -> "GNSS Board's IMU"
            "Baro" -> "Barometer"
            else -> if (dot.startsWith("Pyro ")) "Pyro Channel ${dot.removePrefix("Pyro ")}" else dot
        }

        /** Why and what to do, of a dot the verdict has no reason for. */
        private fun words(row: SensorHealthRow, known: PadVerdict.Known): Pair<String, String> = when {
            row.name == "Pyro" -> "No pyro channel is enabled. Many rockets fly that way." to
                "To use one, enable it in Settings › Pyro Channels."
            row.name.startsWith("Pyro ") && row.state == SensorHealth.DEGRADED ->
                "On USB power alone every pyro channel reads as connected, so this says nothing about the charge." to
                    "Connect the flight battery."
            // Two things turn it orange (flight computer, SH_MAG_SHIFT): a field
            // whose strength is not the model's for this place, and no reading
            // for half a second. A calibration alone does not make it green.
            row.name == "Mag" && row.state == SensorHealth.DEGRADED -> when (known.magCalibrated) {
                false -> "The board has no magnetometer calibration, so the flight computer does not trust its heading." to
                    "Calibrate it in Settings › Calibration › Magnetometer, with the rocket assembled as it will fly."
                true -> "The board is calibrated, but the strength of the magnetic field it measures does not match" +
                    " Earth's field at this place, or its readings have stopped. Steel or a magnet nearby can cause" +
                    " that, and so can anything added to the rocket since it was calibrated." to
                    "Move the rocket away from cars, tools, steel tables and speakers, and watch this dot. If it stays" +
                    " orange, calibrate again in Settings › Calibration › Magnetometer, with the rocket assembled as it will" +
                    " fly."
                null -> "The strength of the magnetic field it measures does not match Earth's field at this place, or its" +
                    " readings have stopped. The board may not be calibrated, or steel or a magnet may be near." to
                    "Move the rocket away from cars, tools, steel tables and speakers, and watch this dot. If it stays" +
                    " orange, calibrate it in Settings › Calibration › Magnetometer, with the rocket assembled as it will fly."
            }
            row.name == "Mag" && row.state == SensorHealth.BAD -> "The magnetometer does not answer." to
                "Power the rocket off and on. If the dot stays red, the board may have a fault."
            row.name == "GNSS IMU" -> row.detail.orEmpty() to ""
            else -> "The board does not report it." to ""
        }

        private const val NO_BATTERY =
            "Without the flight battery no channel can fire, and the board goes off when USB is unplugged."

        /** What the flight computer does without it. [itself]: one of the reasons is this dot's own. */
        private fun flight(row: SensorHealthRow, t: TelemetryData, known: PadVerdict.Known, itself: Boolean): String {
            fun steering(sentence: String) = if (known.steers) " $sentence" else ""
            return when (row.name) {
                "Pyro" ->
                    "The board fires no charge, so the parachute has to open some other way, such as the motor's ejection" +
                        " charge."
                "Battery" -> when {
                    t.batteryHighAdvisoryText != null ->
                        "The board is built for a 2S pack. Firing a channel from a higher one can damage it."
                    t.isNotItsBatteryType ->
                        "The board goes by the limits of a LiFePO4 pack, so this pack can run nearly empty and still" +
                            " read OK."
                    row.state == SensorHealth.DEGRADED ->
                        "Little is left in the pack, and it falls further while the rocket waits. Under " +
                            PadVerdict.voltsText(t.batteryCode.type.minVolts) +
                            ", firing a channel can switch the board off for the rest of the flight."
                    row.state == SensorHealth.BAD ->
                        "Firing a channel can switch the board off, and the pack may be too low for it to come back on." +
                            " Later channels may then not fire, and the flight log may end there."
                    else -> NO_BATTERY
                }
                "Storage" -> "Launch, apogee and the channels work as usual. " +
                    if (row.state == SensorHealth.BAD) "The board keeps no log of the flight."
                    else "Only the end of a long flight's log may be missing."
                "GNSS" -> {
                    // Neither gets a fix by waiting.
                    val gone = t.noGnssReason == NoGnssReason.NO_ANSWER || t.noGnssReason == NoGnssReason.LEFT_OUT
                    if (row.state == SensorHealth.DEGRADED && !gone) {
                        "The position can be wrong, and so can the place the app leads you to after landing. Launch is" +
                            " found without GNSS, and apogee by the barometer and the IMU as well."
                    } else {
                        "Launch and apogee are found by the barometer and the IMU. But " +
                            (if (gone) "" else "until there is a fix ") +
                            "the app has no position, so it cannot lead you to the rocket after landing." +
                            steering("Flight stabilization stays off.")
                    }
                }
                "Mag" ->
                    "You can fly like this: launch, apogee and the channels do not use the magnetometer. The direction the" +
                        " rocket points can be wrong in the app and the flight log." +
                        steering(
                            "Flight stabilization stays off for the whole flight, because it needs a heading it can trust.",
                        )
                "EKF" ->
                    "Position, speed and tilt can be wrong in the app and the flight log. Launch is found without the" +
                        " navigation filter, and so is apogee, by the barometer, GNSS and the IMU." +
                        steering("Flight stabilization may stay off.")
                "Mounting" ->
                    "If the board still sits as it did, nothing changes. If it has moved, the rocket's tilt is wrong, which" +
                        " can also mislead the IMU about apogee."
                "GNSS IMU" ->
                    "You can fly like this. In a hard boost the GNSS board may lose satellites sooner, so the position can" +
                        " be missing or wrong until it has them back."
                "IMU" ->
                    "Launch is then found late, by the barometer alone, and apogee without the IMU. A channel may fire late" +
                        " or not at all."
                "Baro" ->
                    "Apogee is then found by the IMU and GNSS alone. A channel set to an altitude goes by the GNSS height," +
                        " and may not fire without a good fix."
                else -> if (!row.name.startsWith("Pyro ")) "" else if (itself) {
                    "If this stays, CH${row.name.removePrefix("Pyro ")} will not fire. If it opens a parachute, the rocket" +
                        " comes down without it."
                } else if (known.pyroSettings == PadVerdict.PyroSettings.ON_BOARD) {
                    NO_BATTERY
                } else {
                    "The channels fire by the settings the board already has, which are not this rocket's."
                }
            }
        }
    }
}

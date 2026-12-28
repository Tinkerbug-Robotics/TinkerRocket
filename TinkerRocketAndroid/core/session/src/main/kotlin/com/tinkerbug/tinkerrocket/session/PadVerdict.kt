package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.ReadinessHold
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.formatFixed
import com.tinkerbug.tinkerrocket.protocol.mountHealthDetail
import kotlin.math.floor

/**
 * How a value is coloured. [NEUTRAL] is plain text: a slot has colour only
 * when something is wrong.
 */
public enum class StatusLevel { NEUTRAL, OK, CAUTION, STOP }

/**
 * The part of the flight a rocket is in, in the dashboard's words. Voice and
 * the app's rules keep the firmware's own state words.
 */
public enum class DisplayPhase(public val word: String) {
    WAITING("WAITING"),
    OFF("OFF"),
    STARTING("STARTING"),
    CALIBRATING("CALIBRATING"),
    ON_PAD("ON PAD"),
    BOOST("BOOST"),
    COAST("COAST"),
    DESCENT("DESCENT"),
    LANDED("LANDED"),
    UNKNOWN("UNKNOWN");

    /** In the air, from launch to landing. */
    public val inFlight: Boolean get() = this == BOOST || this == COAST || this == DESCENT

    public companion object {
        /**
         * [relayed]: heard through a base station. The power state is not sent
         * over LoRa, so only a direct link can say a rocket is off.
         */
        public fun of(t: TelemetryData, relayed: Boolean): DisplayPhase = when {
            !relayed && t.flagsReceived && !t.pwrPinOn -> OFF
            t.state == "READY" || t.state == "PRELAUNCH" -> ON_PAD
            t.state == "INFLIGHT" -> if (t.pastApogee) DESCENT else if (t.burnoutFlag) COAST else BOOST
            t.state == "LANDED" -> LANDED
            t.state == "INITIALIZATION" || t.state == "INIT" -> STARTING
            t.state == "MAG_CAL" -> CALIBRATING
            t.stateReceived -> UNKNOWN
            else -> WAITING
        }
    }
}

/**
 * Whether the rocket may be flown, and why not.
 *
 * It never says "ready" where [TelemetryData.flightReadiness] does not: the two
 * read the same health bits, and this adds what those bits cannot say (no
 * channel enabled, pyro settings the board does not have, a fault trip).
 *
 * iOS twin: PadVerdict.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json, words included.
 */
public data class PadVerdict(
    val level: StatusLevel,
    val headline: String,
    /** The whole sentence, where [headline] is a short form of it. */
    val detail: String?,
    /** Red ones first; the headline carries the first. */
    val reasons: List<Reason>,
) {
    /**
     * One thing that keeps the rocket from being ready. [short] is for the
     * pinned row, [long] for the Readiness card under it.
     */
    public data class Reason(val level: StatusLevel, val short: String, val long: String)

    /** Whether the board has the pyro settings of its rocket. */
    public enum class PyroSettings { ON_BOARD, SENDING, NOT_SENT }

    /** The headline without its reason, for a row with one line. */
    public val brief: String get() = headline.substringBefore(" — ")

    /** The count beside the headline: reasons it does not name. */
    public val more: Int get() = maxOf(0, reasons.size - 1)

    public companion object {
        /**
         * @param staleAgeSec age of the newest frame while the stream is not
         *   live, else null. The verdict is held then, not repeated (#836).
         * @param pyroSettings of a relayed board only what this phone still
         *   owes it ([RocketProfileStore.pyroSettings]): a base station cannot
         *   tell.
         * @param noPyroOnPurpose the rocket's own settings have all four
         *   channels off, so flying without charges is what the user chose.
         */
        public fun of(
            t: TelemetryData,
            relayed: Boolean,
            staleAgeSec: Double? = null,
            pyroSettings: PyroSettings = PyroSettings.ON_BOARD,
            noPyroOnPurpose: Boolean = false,
        ): PadVerdict {
            if (staleAgeSec != null) {
                return plain(StatusLevel.NEUTRAL, ReadinessHold.label(t.flightReadiness, staleAgeSec))
            }
            when (DisplayPhase.of(t, relayed)) {
                DisplayPhase.OFF -> return plain(
                    StatusLevel.NEUTRAL, "Flight computer off", "The flight computer is off, so no channel can fire.",
                )
                DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT ->
                    return plain(StatusLevel.NEUTRAL, "In flight")
                DisplayPhase.LANDED -> return landed(t, relayed)
                DisplayPhase.STARTING -> return plain(StatusLevel.STOP, "Do not fly — starting")
                DisplayPhase.CALIBRATING -> return plain(
                    StatusLevel.STOP, "Do not fly — calibrating", "The magnetometer calibration is running.",
                )
                DisplayPhase.UNKNOWN -> return plain(
                    StatusLevel.STOP, "Do not fly — state unknown", "The rocket reports a state this app does not know.",
                )
                DisplayPhase.WAITING, DisplayPhase.ON_PAD ->
                    if (!t.hasSensorHealth) return plain(StatusLevel.NEUTRAL, "Waiting for telemetry…")
            }

            val reasons = padReasons(t, relayed, pyroSettings, noPyroOnPurpose)
            val first = reasons.firstOrNull() ?: return plain(
                StatusLevel.OK, "Ready to fly",
                if (enabledChannels(t).isEmpty()) "No pyro channel is enabled, as this rocket is set up." else null,
            )
            return PadVerdict(
                level = first.level,
                headline = (if (first.level == StatusLevel.STOP) "Do not fly — " else "Not ready — ") + first.short,
                detail = null,
                reasons = reasons,
            )
        }

        private fun plain(level: StatusLevel, headline: String, detail: String? = null) =
            PadVerdict(level, headline, detail, emptyList())

        // ── After landing ────────────────────────────────────────────────

        /**
         * Orange, not red: the lock is there to protect whoever walks up to
         * it. Red is kept for a charge that is still live.
         */
        private fun landed(t: TelemetryData, relayed: Boolean): PadVerdict {
            if (t.simActive) {
                return plain(
                    StatusLevel.CAUTION, "Do not fly — sim landed",
                    "Do not fly — the sim's LANDED: press Stop on the SIM banner to re-arm",
                )
            }
            val lock = "Do not fly — LANDED: power-cycle to re-arm"
            val unfired = unfiredChannels(t, relayed)
            val live = unfired.firstOrNull() ?: return plain(StatusLevel.CAUTION, "Do not fly — LANDED", lock)
            val names = unfired.joinToString(", ") { "CH$it" }
            return PadVerdict(
                StatusLevel.STOP, "Do not fly — CH$live not fired", lock,
                listOf(
                    Reason(
                        StatusLevel.STOP, "CH$live not fired",
                        "$names did not fire: the charge may still be live. Keep clear of it, and power the rocket" +
                            " off before you touch it.",
                    ),
                ),
            )
        }

        /**
         * Enabled channels that never fired, once the flight is over. Whether a
         * channel fired is not sent over LoRa, and a sim fires nothing.
         */
        public fun unfiredChannels(t: TelemetryData, relayed: Boolean): List<Int> =
            if (relayed || t.simActive || t.state != "LANDED") emptyList()
            else enabledChannels(t).filter { !t.pyroFired(it) }

        /**
         * Heard over the radio, so nobody can say which of its charges fired.
         * Not of a rocket that flew without any.
         */
        public fun firedUnknown(t: TelemetryData, relayed: Boolean): Boolean =
            relayed && !t.simActive && !(t.hasSensorHealth && enabledChannels(t).isEmpty())

        /** The channels the flight computer has enabled for this flight. */
        public fun enabledChannels(t: TelemetryData): List<Int> =
            (1..4).filter { t.pyroHealth(it) != SensorHealth.NA }

        /**
         * Volts to a tenth, rounded down: 6.96 V must not read "7.0 V" beside a
         * line saying it is under 7.0 V.
         */
        public fun voltsText(volts: Float): String = formatFixed(floor(volts.toDouble() * 10 + 0.01) / 10, 1) + " V"

        // ── On the pad ───────────────────────────────────────────────────

        /**
         * Red before orange, and each in the order of the health dots
         * (`TelemetryData.sensorHealthRows`).
         */
        private fun padReasons(
            t: TelemetryData,
            relayed: Boolean,
            pyroSettings: PyroSettings,
            noPyroOnPurpose: Boolean,
        ): List<Reason> {
            val red = mutableListOf<Reason>()
            val orange = mutableListOf<Reason>()
            fun stop(short: String, long: String) { red += Reason(StatusLevel.STOP, short, long) }
            fun wait(short: String, long: String) { orange += Reason(StatusLevel.CAUTION, short, long) }

            // Pyro. A channel is also bad when its stored trigger is not one the
            // flight computer accepts; its measured continuity tells the two apart.
            val enabled = enabledChannels(t)
            for (ch in enabled) {
                when (t.pyroHealth(ch)) {
                    SensorHealth.BAD -> if (t.pyroMeasuredContinuity(ch) == SensorHealth.OK) {
                        stop(
                            "CH$ch trigger invalid",
                            "CH$ch: the trigger stored on the flight computer is not valid, so the channel will not" +
                                " fire. Set it again in Settings › Pyro.",
                        )
                    } else {
                        stop("CH$ch open", "CH$ch open: no continuity. Check both igniter leads and CMN.")
                    }
                    SensorHealth.DEGRADED ->
                        wait("CH$ch not read", "CH$ch: continuity not read yet. Wait a second or tap Test Continuity.")
                    SensorHealth.OK, SensorHealth.NA -> {}
                }
            }
            if (!relayed) t.pyroFaultAdvisoryText?.let { stop("pyro fault trip", it) }
            when (pyroSettings) {
                PyroSettings.ON_BOARD -> {}
                PyroSettings.SENDING ->
                    wait("sending pyro settings", "The rocket's pyro settings are on their way to the board.")
                PyroSettings.NOT_SENT -> stop(
                    "pyro not sent",
                    "The board does not have this rocket's pyro settings, so it may fire at the wrong moment or not" +
                        " at all.",
                )
            }
            if (enabled.isEmpty() && !noPyroOnPurpose) {
                wait(
                    "no pyro enabled",
                    "The flight computer has no pyro channel enabled, so it will fire nothing. For motor ejection," +
                        " set every channel to Disabled in Settings › Pyro and send that to the board. Otherwise" +
                        " enable your channels.",
                )
            }

            // Battery: 7.0 and 7.2 V are the firmware's own limits (shBatteryState).
            val volts = t.voltage?.let(::voltsText)
            when (t.battHealth) {
                SensorHealth.OK -> {}
                SensorHealth.BAD -> t.batteryHighAdvisoryText?.let { stop("battery too high", it) } ?: stop(
                    "battery ${volts ?: "low"}",
                    (volts?.let { "Battery $it, " } ?: "The battery is ") +
                        "under the 7.0 V minimum. Charge or change the pack.",
                )
                SensorHealth.DEGRADED -> wait(
                    "battery ${volts ?: "low"}",
                    (volts?.let { "Battery $it is" } ?: "The battery is") + " low. Ready starts at 7.2 V.",
                )
                SensorHealth.NA -> wait("no battery reading", "No battery voltage yet. Connect the flight battery.")
            }

            when (t.storageHealth) {
                SensorHealth.BAD -> stop(
                    "log storage",
                    "Flight log storage is full or not working, so this flight would not be recorded. Delete old" +
                        " flights in Files. If it stays red, power the rocket off and on.",
                )
                SensorHealth.DEGRADED -> wait(
                    "log storage low",
                    "Flight log storage is low, so a long flight's log could be cut short. Download and delete old" +
                        " flights in Files.",
                )
                SensorHealth.OK, SensorHealth.NA -> {}
            }

            // In order of cause: the navigation filter waits for the fix.
            if (t.gnssHealth != SensorHealth.OK) {
                if (t.gnssAbsentMode) {
                    wait("no GNSS module", "The flight computer cannot hear its GNSS module.")
                } else if (t.gnssHealth == SensorHealth.DEGRADED) {
                    wait("GNSS fix weak", "The GNSS fix is weak or has stopped updating. Give it open sky.")
                } else {
                    val count = if (t.numSatsReceived) ", ${t.numSats} satellites in use." else "."
                    wait("no GNSS fix", "GNSS: no fix yet$count Give it open sky.")
                }
            }
            when (t.ekfHealth) {
                SensorHealth.OK -> {}
                SensorHealth.DEGRADED ->
                    wait("nav settling", "The navigation filter is still settling. Keep the rocket still.")
                SensorHealth.BAD, SensorHealth.NA ->
                    wait("nav starting", "The navigation filter has not started. It needs a GNSS fix first.")
            }
            if (t.mountHealth != SensorHealth.NA && t.mountHealth != SensorHealth.OK) {
                wait("mounting not confirmed", mountHealthDetail(t.mountHealth).orEmpty())
            }

            // Almost never wrong, so last.
            for ((name, health) in listOf("IMU" to t.imuHealth, "barometer" to t.baroHealth)) {
                if (health == SensorHealth.BAD) {
                    stop(
                        "$name failed",
                        "The $name is not reporting. Power the rocket off and on. Do not fly if it stays red.",
                    )
                } else if (health != SensorHealth.OK) {
                    wait("$name not ready", "The $name is not ready yet. If this stays, power the rocket off and on.")
                }
            }
            return red + orange
        }
    }
}

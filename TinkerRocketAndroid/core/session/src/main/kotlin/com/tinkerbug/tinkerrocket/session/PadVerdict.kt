package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.FcBootStep
import com.tinkerbug.tinkerrocket.protocol.ReadinessHold
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.NoGnssReason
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
    UNKNOWN("UNKNOWN"),

    /**
     * Not from a frame: the link dropped after a confirmed Power off, and nobody
     * has seen what came of it ([LostLink.poweringOff]).
     */
    POWER_OFF_SENT("—");

    /** In the air, from launch to landing. */
    public val inFlight: Boolean get() = this == BOOST || this == COAST || this == DESCENT

    /** There is no flight computer to speak for its readings. */
    internal val saysNothing: Boolean get() = this == OFF || this == WAITING || this == POWER_OFF_SENT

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
 * What each colour means (owner, 2026-12-28, #2157).  Red: a charge may not
 * fire or the flight computer cannot fly the rocket, and waiting will not fix
 * it.  Orange: still coming, weak, or up to the flier.  Green only on live
 * data in PRELAUNCH, with nothing red or orange.  No pyro channel enabled is
 * no fault: many rockets fly that way.
 *
 * It never says "ready" where [TelemetryData.flightReadiness] does not: the two
 * read the same health bits, and this adds what those bits cannot say.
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
     * pinned row, [long] for the list that opens under it, and [why] and [fix]
     * apart for the page of the health dot it is [about] ([DotDetail]).
     */
    public data class Reason(
        val level: StatusLevel,
        val short: String,
        val why: String,
        /** What to do, or "" where nothing can be done or [why] says it. */
        val fix: String = "",
        /** The name of the dot it colours, "Pyro" for every channel's. */
        val about: String? = null,
    ) {
        public val long: String get() = if (fix.isEmpty()) why else "$why $fix"
    }

    /** Whether the board has the pyro settings of its rocket. */
    public enum class PyroSettings { ON_BOARD, SENDING, NOT_SENT }

    /** What the phone knows of the board and none of its frames says. */
    public data class Known(
        /**
         * Of a relayed board only what this phone still owes it
         * ([RocketProfileStore.pyroSettings]): a base station cannot tell.
         */
        val pyroSettings: PyroSettings = PyroSettings.ON_BOARD,
        /** The base station may be hearing two boards on its Board ID. */
        val sharesId: Boolean = false,
        /**
         * Its two computers do not run one firmware, as after an update that
         * stopped half-way ([BoardFirmware]).  Only its own link says.
         */
        val firmware: BoardFirmware? = null,
        /** Whether the board has a magnetometer calibration, null while nobody has said. */
        val magCalibrated: Boolean? = null,
        /**
         * The rocket steers with fins ([AppFeatures.finControl]), so what keeps
         * flight stabilization off is worth saying.
         */
        val steers: Boolean = false,
        /**
         * What the board is, null while that is not known: a Beetle V3 needs
         * more volts to start than a LiFePO4 pack has.
         */
        val family: BoardFamily? = null,
    )

    /** The headline without its reason, for a row with one line. */
    public val brief: String get() = headline.substringBefore(" — ")

    /** The count beside the headline: reasons it does not name. */
    public val more: Int get() = maxOf(0, reasons.size - 1)

    public companion object {
        /** Under the health dots of a relayed rocket: what no reason can name there. */
        public fun notOverRadio(t: TelemetryData): String =
            if (t.radioPyro == null) "Not checked over the radio: pyro fault protection, hold-up capacitor, calibration."
            else "Not checked over the radio: hold-up capacitor, calibration."

        /** The short form of the reason for a pyro fault trip, which the Attention list does not repeat. */
        public const val FAULT_TRIP: String = "pyro fault trip"

        /**
         * The health dots under the verdict.  For a pyro channel the board's
         * own word is only that a charge is connected, by the settings it has.
         * While those are not the rocket's, its dot is as red or orange as the
         * verdict: a green one beside "pyro not sent" read as good (user,
         * 2026-12-28).  Nor is it green on USB power alone, where the reading
         * proves nothing.
         */
        public fun healthRows(t: TelemetryData, pyroSettings: PyroSettings): List<TelemetryData.SensorHealthRow> =
            t.sensorHealthRows.map { row ->
                when {
                    !row.name.startsWith("Pyro") -> row
                    pyroSettings == PyroSettings.NOT_SENT -> row.copy(state = SensorHealth.BAD)
                    pyroSettings == PyroSettings.SENDING && row.state != SensorHealth.BAD ->
                        row.copy(state = SensorHealth.DEGRADED)
                    row.state == SensorHealth.OK && noFlightBattery(t) -> row.copy(state = SensorHealth.DEGRADED)
                    else -> row
                }
            }

        /**
         * @param staleAgeSec age of the newest frame while the stream is not
         *   live, else null. The verdict is held then, not repeated (#836).
         */
        internal val powerOffSent: PadVerdict =
            plain(StatusLevel.CAUTION, LinkLoss.POWER_OFF_SENT, LinkLoss.NOT_SEEN_OFF)

        public fun of(
            t: TelemetryData,
            relayed: Boolean,
            staleAgeSec: Double? = null,
            known: Known = Known(),
        ): PadVerdict {
            if (staleAgeSec != null) {
                return plain(StatusLevel.NEUTRAL, ReadinessHold.label(t.flightReadiness, staleAgeSec))
            }
            val phase = DisplayPhase.of(t, relayed)
            val waiting = plain(StatusLevel.NEUTRAL, "Waiting for telemetry…")
            when (phase) {
                DisplayPhase.OFF -> return plain(
                    StatusLevel.NEUTRAL, "Flight computer off", "The flight computer is off, so no channel can fire.",
                )
                DisplayPhase.BOOST, DisplayPhase.COAST, DisplayPhase.DESCENT ->
                    return plain(StatusLevel.NEUTRAL, "In flight")
                DisplayPhase.LANDED -> return landed(t, relayed)
                DisplayPhase.STARTING ->
                    return startUpFailure(t, relayed)?.let { plain(StatusLevel.STOP, "Do not fly — start-up failed", it) }
                        ?: plain(StatusLevel.CAUTION, "Not ready — starting")
                DisplayPhase.CALIBRATING -> return plain(
                    StatusLevel.CAUTION, "Not ready — calibrating", "The magnetometer calibration is running.",
                )
                DisplayPhase.UNKNOWN -> return plain(
                    StatusLevel.STOP, "Do not fly — state unknown", "The rocket reports a state this app does not know.",
                )
                DisplayPhase.POWER_OFF_SENT -> return powerOffSent
                DisplayPhase.WAITING, DisplayPhase.ON_PAD ->
                    if (!t.hasSensorHealth) return waiting
            }

            val reasons = padReasons(t, relayed, known)
            // With no state in the frame nothing says it is in PRELAUNCH.
            val first = reasons.firstOrNull()
                ?: return if (phase == DisplayPhase.WAITING) waiting else plain(StatusLevel.OK, "Ready to fly")
            return PadVerdict(
                level = first.level,
                headline = (if (first.level == StatusLevel.STOP) "Do not fly — " else "Not ready — ") + first.short,
                detail = null,
                reasons = reasons,
            )
        }

        private fun plain(level: StatusLevel, headline: String, detail: String? = null) =
            PadVerdict(level, headline, detail, emptyList())

        /**
         * Why the flight computer will not finish starting, or null while it
         * may. Its boot steps are not sent over LoRa.
         */
        private fun startUpFailure(t: TelemetryData, relayed: Boolean): String? =
            when (if (relayed) null else t.fcBootStep) {
                FcBootStep.RESCUE ->
                    "The flight computer could not start and is waiting for new firmware. Update it in Settings ›" +
                        " Firmware."
                FcBootStep.NO_FLIGHT_LOOP ->
                    "The flight computer started, but the part that flies the rocket did not. It needs new firmware" +
                        " over USB."
                else -> null
            }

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
            val lock = "Do not fly — LANDED: restart the flight computer to re-arm"
            val unfired = unfiredChannels(t, relayed)
            val live = unfired.firstOrNull() ?: return plain(StatusLevel.CAUTION, "Do not fly — LANDED", lock)
            val names = unfired.joinToString(", ") { "CH$it" }
            return PadVerdict(
                StatusLevel.STOP, "Do not fly — CH$live not fired", lock,
                listOf(
                    Reason(
                        StatusLevel.STOP, "CH$live not fired",
                        "$names did not fire: the charge may still be live.",
                        // Power Off is not sent over the radio, and after a
                        // landing the radio may be all there is (owner,
                        // 2026-12-28).
                        if (relayed) "Keep clear of it."
                        else "Keep clear of it, and power off the flight computer before you touch it.",
                    ),
                ),
            )
        }

        /**
         * The channels whose pulse the flight computer sent: its own word, or
         * the last one a base station heard.
         */
        public fun firedChannels(t: TelemetryData, relayed: Boolean): List<Int> =
            (1..4).filter { if (relayed) t.radioPyro?.fired(it) == true else t.pyroFired(it) }

        /**
         * Enabled channels that never fired, once the flight is over; a sim
         * fires nothing. Through a base station only the rocket's own word from
         * after the landing counts (owner, 2026-12-28).
         */
        public fun unfiredChannels(t: TelemetryData, relayed: Boolean): List<Int> =
            if (t.simActive || t.state != "LANDED" || (relayed && t.radioPyro?.isFinal != true)) emptyList()
            else enabledChannels(t) - firedChannels(t, relayed).toSet()

        /**
         * The channels of a relayed rocket that flew of which nobody can say
         * whether they fired: it has not reported it (older firmware, or
         * nothing was heard), or it went silent before its last word on it.
         * None of a rocket that flew without any.
         *
         * [lost]: nothing more is heard of it, so one that had not fired yet
         * may have since.
         */
        public fun firedUnknown(t: TelemetryData, relayed: Boolean, lost: Boolean): List<Int> {
            if (!relayed || t.simActive) return emptyList()
            // Without a health word nobody knows which channels are enabled.
            val mayHave = if (t.hasSensorHealth) enabledChannels(t) else (1..4).toList()
            val report = t.radioPyro?.takeIf { it.isCurrent } ?: return mayHave
            val rest = mayHave.filter { !report.fired(it) }
            if (t.state == "LANDED") return if (report.isFinal && t.hasSensorHealth) emptyList() else rest
            return if (lost) rest else emptyList()
        }

        /** The channels the flight computer has enabled for this flight. */
        public fun enabledChannels(t: TelemetryData): List<Int> =
            (1..4).filter { t.pyroHealth(it) != SensorHealth.NA }

        /**
         * A charge is wired to the channel and nothing will fire it. The board
         * measures every channel, enabled or not.
         *
         * A sim is flown on the bench.
         */
        public fun wiredNotEnabled(t: TelemetryData, channel: Int): Boolean =
            t.hasSensorHealth && t.pyroHealth(channel) == SensorHealth.NA &&
                t.pyroMeasuredContinuity(channel) == SensorHealth.OK &&
                !noFlightBattery(t) && !t.simActive

        /**
         * On USB power alone every channel measures as connected, so it takes a
         * battery reading to believe one.
         */
        public fun noFlightBattery(t: TelemetryData): Boolean =
            t.hasSensorHealth && t.battHealth == SensorHealth.NA

        /**
         * Volts to a tenth, rounded down: 6.96 V must not read "7.0 V" beside a
         * line saying it is under 7.0 V.
         */
        public fun voltsText(volts: Float): String = formatFixed(floor(volts.toDouble() * 10 + 0.01) / 10, 1) + " V"

        /** A battery's charge for a row, whole and rounded down as the volts are. */
        public fun percentText(soc: Float): String = "${soc.coerceIn(0f, 100f).toInt()}%"

        // ── On the pad ───────────────────────────────────────────────────

        /**
         * Red before orange. Each begins with what makes the rest doubtful, and
         * goes on in the order of the health dots (`TelemetryData.sensorHealthRows`).
         */
        internal fun padReasons(t: TelemetryData, relayed: Boolean, known: Known): List<Reason> {
            val red = mutableListOf<Reason>()
            val orange = mutableListOf<Reason>()
            fun stop(about: String?, short: String, why: String, fix: String = "") {
                red += Reason(StatusLevel.STOP, short, why, fix, about)
            }
            fun wait(about: String?, short: String, why: String, fix: String = "") {
                orange += Reason(StatusLevel.CAUTION, short, why, fix, about)
            }

            if (t.simActive) {
                wait(
                    null, "simulation running",
                    "A simulation is running, so these readings are not the rocket's own.",
                    "Press Stop on the SIM banner before you fly.",
                )
            }
            if (relayed && known.sharesId) {
                wait(
                    null, "two boards, one ID",
                    "Two boards may be using the same board ID, so these readings may come from either one.",
                    "Give one of them a different ID in My Devices.",
                )
            }
            if (!relayed && t.selfPowered) {
                stop(null, RestoredFlight.SHORT, RestoredFlight.WHY, RestoredFlight.FIX)
            }
            if (!relayed) known.firmware?.let { wait(null, it.short, it.why, it.fix) }

            // Pyro. A channel is also bad when its stored trigger is not one the
            // flight computer accepts; its measured continuity tells the two apart.
            for (ch in 1..4) {
                when (t.pyroHealth(ch)) {
                    SensorHealth.BAD -> if (t.pyroMeasuredContinuity(ch) == SensorHealth.OK) {
                        stop(
                            "Pyro $ch", "CH$ch trigger invalid",
                            "CH$ch: the trigger stored on the flight computer is not valid, so the channel will not fire.",
                            "Set it again in Settings › Pyro Channels.",
                        )
                    } else {
                        stop(
                            "Pyro $ch", "CH$ch open", "CH$ch open: no continuity.",
                            "Check both leads and CMN. Not used? Set it to not enabled.",
                        )
                    }
                    SensorHealth.DEGRADED ->
                        wait(
                            "Pyro $ch", "CH$ch not read", "CH$ch: continuity not read yet.",
                            "Wait a few seconds: the flight computer reads it by itself.",
                        )
                    SensorHealth.NA -> if (wiredNotEnabled(t, ch)) {
                        stop(
                            "Pyro $ch", "CH$ch not enabled",
                            "CH$ch has a charge wired to it but is not enabled, so it will not fire.",
                            "Enable it in Settings › Pyro Channels, or unplug the charge.",
                        )
                    }
                    SensorHealth.OK -> {}
                }
            }
            t.pyroFaultAdvisoryText?.let { stop(null, FAULT_TRIP, it) }
            when (known.pyroSettings) {
                PyroSettings.ON_BOARD -> {}
                PyroSettings.SENDING ->
                    wait("Pyro", "sending pyro settings", "The rocket's pyro settings are on their way to the board.")
                PyroSettings.NOT_SENT -> stop(
                    "Pyro", "pyro not sent",
                    "The board does not have this rocket's pyro settings, so it may fire at the wrong moment or not" +
                        " at all.",
                )
            }

            // Battery, by the limits of its type (BatteryType, the firmware's own).
            val volts = t.voltage?.let(::voltsText)
            val type = t.batteryCode.type
            val tooHigh = t.batteryHighAdvisoryText
            when (t.battHealth) {
                SensorHealth.OK -> {}
                SensorHealth.BAD -> when {
                    tooHigh != null -> stop("Battery", "battery too high", tooHigh)
                    t.batteryCode == BatteryCode.LIFEPO4_UNFIT ->
                        stop("Battery", "wrong battery type", BatteryText.unfit(known.family))
                    else -> stop(
                        "Battery", "battery ${volts ?: "low"}",
                        (volts?.let { "Battery $it, " } ?: "The battery is ") +
                            "under the ${voltsText(type.minVolts)} minimum.",
                        "Charge or change the pack.",
                    )
                }
                SensorHealth.DEGRADED -> if (t.isNotItsBatteryType) {
                    wait("Battery", "check battery type", BatteryText.NOT_LIFEPO4, BatteryText.CHECK_THE_TYPE)
                } else {
                    wait(
                        "Battery", "battery ${volts ?: "low"}",
                        (volts?.let { "Battery $it is" } ?: "The battery is") +
                            " low. Ready starts at ${voltsText(type.readyVolts)}.",
                        "Charge or change the pack.",
                    )
                }
                SensorHealth.NA -> wait(
                    "Battery", "no battery reading", "No battery voltage yet.", "Connect the flight battery.",
                )
            }

            when (t.storageHealth) {
                SensorHealth.BAD -> wait(
                    "Storage", "won't be recorded",
                    "Flight log storage is full or not working, so this flight won't be recorded.",
                    "Delete old flights in Files. If that does not help, restart the flight computer.",
                )
                SensorHealth.DEGRADED -> wait(
                    "Storage", "log storage low",
                    "Flight log storage is low, so a long flight's log could be cut short.",
                    "Download and delete old flights in Files.",
                )
                SensorHealth.OK, SensorHealth.NA -> {}
            }

            // In order of cause: the navigation filter waits for the fix.
            if (t.gnssHealth != SensorHealth.OK) {
                val reason = t.noGnssReason
                if (reason == NoGnssReason.NO_ANSWER) {
                    wait(
                        "GNSS", "GNSS not answering", "The GNSS module does not answer the flight computer.",
                        "Restart the flight computer. If that does not help, the module may be faulty or unplugged.",
                    )
                } else if (reason == NoGnssReason.LEFT_OUT) {
                    wait(
                        "GNSS", "GNSS off",
                        "The flight computer started without its GNSS module, as it does after a crash.",
                        "Restart the flight computer.",
                    )
                } else if (t.gnssHealth == SensorHealth.DEGRADED) {
                    wait("GNSS", "GNSS fix weak", "The GNSS fix is weak or has stopped updating.", "Give it open sky.")
                } else {
                    val count = t.gnssTrackingLine
                        ?: if (t.numSatsReceived) "${t.numSats} satellites in use" else null
                    // The flight computer has given up waiting and does not say
                    // why (older firmware). What a receiver tracks proves that it
                    // answers; without that nobody can tell.
                    val faulty = t.gnssAbsentMode && reason == null && t.gnssTrackingLine == null
                    wait(
                        "GNSS", "no GNSS fix",
                        (if (reason == NoGnssReason.NO_FIX) "The GNSS module answers but has no fix yet" else "GNSS: no fix yet") +
                            count?.let { ", $it" }.orEmpty() + ".",
                        "Give it open sky." + if (faulty) " If that does not help, the module may be faulty." else "",
                    )
                }
            }
            when (t.ekfHealth) {
                SensorHealth.OK -> {}
                SensorHealth.DEGRADED ->
                    wait("Nav", "nav settling", "The navigation filter is still settling.", "Keep the rocket still.")
                SensorHealth.BAD, SensorHealth.NA ->
                    wait("Nav", "nav starting", "The navigation filter has not started. It needs a GNSS fix first.")
            }
            if (t.mountHealth != SensorHealth.NA && t.mountHealth != SensorHealth.OK) {
                wait("Mounting", "mounting not confirmed", mountHealthDetail(t.mountHealth).orEmpty())
            }

            // Almost never wrong, so last.
            for ((dot, name, health) in listOf(
                Triple("IMU", "IMU", t.imuHealth), Triple("Baro", "barometer", t.baroHealth),
            )) {
                if (health == SensorHealth.BAD) {
                    stop(
                        dot, "$name failed", "The $name is not reporting.",
                        "Restart the flight computer. Do not fly if it stays red.",
                    )
                } else if (health != SensorHealth.OK) {
                    wait(
                        dot, "$name not ready", "The $name is not ready yet.",
                        "If this stays, restart the flight computer.",
                    )
                }
            }
            // What it waits for is mostly a reason of its own, a fix above all.
            if (red.isEmpty() && orange.isEmpty() && t.state == "READY") {
                wait(
                    null, "finishing checks",
                    "The flight computer is finishing its checks, which takes a few seconds after a good GNSS fix.",
                    "If it stays, restart it.",
                )
            }
            return red + orange
        }
    }
}

package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealth
import com.tinkerbug.tinkerrocket.protocol.TelemetryData.SensorHealthRow

/**
 * The LoRa dot of the Readiness card, there while a base station is connected
 * (user, 2026-12-28): whether that base station hears the rocket on screen.  The
 * one dot that comes from the links and not from the rocket's frame, so it is
 * put between the others here and is none of `sensorHealthRows`.  It never
 * touches the verdict: without the radio the rocket flies all the same.
 *
 * iOS twin: LoraDot.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pinned_rows.json ("lora"), words included.
 */
public sealed interface LoraDot {
    public data object Hears : LoraDot
    public data class LastHeard(val agoMs: Long) : LoraDot
    public data object NeverHeard : LoraDot

    /** LoRa Telemetry is switched off on the rocket. */
    public data object SwitchedOff : LoraDot

    /** It reports that it has no LoRa region, and then sends nothing. */
    public data object NoRegion : LoraDot

    /** The base station looks for radio noise and hears no rocket meanwhile. */
    public data object Scanning : LoraDot
    public data object FlightComputerOff : LoraDot

    /** The board has yet to say which rocket it is. */
    public data object NotIdentified : LoraDot

    /** The base station has gone while the dot's page is open. */
    public data object NoBaseStation : LoraDot

    public val state: SensorHealth
        get() = when (this) {
            Hears -> SensorHealth.OK
            is LastHeard, NeverHeard, SwitchedOff, NoRegion -> SensorHealth.DEGRADED
            Scanning, FlightComputerOff, NotIdentified, NoBaseStation -> SensorHealth.NA
        }

    /** The card's dots with this one among them, right after GNSS. */
    public fun among(rows: List<SensorHealthRow>): List<SensorHealthRow> {
        val gnss = rows.indexOfFirst { it.name == "GNSS" }
        val at = if (gnss < 0) rows.size else gnss + 1
        return rows.take(at) + SensorHealthRow(NAME, state) + rows.drop(at)
    }

    /** What a tap on it opens. */
    public val detail: DotDetail
        get() {
            val (why, fix) = words
            return DotDetail("Radio Link", why, fix, if (state == SensorHealth.OK) "" else FLIGHT)
        }

    private val words: Pair<String, String>
        get() = when (this) {
            Hears -> "It is good now." to ""
            is LastHeard -> "The base station last heard this rocket ${RocketFreshness.ageText(agoMs)} ago." to LOOK
            NeverHeard -> "The base station has not heard this rocket yet." to
                "$LOOK If that does not help, check the network and the frequency in Settings."
            SwitchedOff -> "LoRa Telemetry is switched off, so the rocket sends nothing over the radio." to
                "Switch it on in Settings › Radio Link."
            NoRegion -> "The rocket has no LoRa region yet, so its radio is off and it sends nothing." to
                "It gets one when its GNSS finds its position, or from this phone's location. You can also pick one in" +
                " Settings › Radio Link."
            Scanning -> "The base station is checking the band for radio noise, and hears no rocket until it is done." to
                "Wait for it to finish."
            FlightComputerOff -> "The flight computer is off, so the rocket sends no telemetry." to
                "Power it on to check the radio."
            NotIdentified -> "The board has not said yet which rocket it is, so the app cannot tell whether the base" +
                " station hears it." to ""
            NoBaseStation -> "The base station is not connected to the phone any more, so the app cannot tell whether" +
                " it hears the rocket." to "Connect the base station again."
        }

    public companion object {
        public const val NAME: String = "LoRa"

        private const val LOOK = "Give the base station a clear view of the rocket, and check the antennas of both."
        private const val FLIGHT =
            "Without the radio link the rocket still flies, fires its enabled channels and records its log as usual. But" +
                " there are no voice callouts, and once it is out of Bluetooth range the phone gets no live data and no" +
                " new position, so the app cannot lead you to it after landing."
    }
}

/**
 * By the same frames and ages as the LoRa bar ([radioFrame]) and the base
 * station's line ([heardSlot]), so the three agree.  Those come first: a rocket
 * heard a second ago is heard, whatever else would explain silence.
 */
public fun RocketSubject.loraDot(baseStation: FleetDevice<DeviceSession>, nowMs: Long): LoraDot {
    val own = direct?.session
    if (own != null && DisplayPhase.of(own.telemetry.value, relayed = false) == DisplayPhase.OFF) {
        return LoraDot.FlightComputerOff
    }
    if (key == null) return LoraDot.NotIdentified
    if (radioFrame(baseStation, nowMs) != null) return LoraDot.Hears
    if (own?.rocketConfig?.value?.loraTxDisabled == true) return LoraDot.SwitchedOff
    if (own?.rocketConfig?.value?.loraRegion == LoraRegion.NONE) return LoraDot.NoRegion
    if ((baseStation.session.telemetry.value.bsScanS ?: 0) > 0) return LoraDot.Scanning
    val remote = relays.firstOrNull { it.baseStation.deviceId == baseStation.deviceId }?.remote
        ?: return LoraDot.NeverHeard
    return LoraDot.LastHeard(nowMs - remote.lastSeenMs)
}

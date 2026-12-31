package com.tinkerbug.tinkerrocket.protocol

import java.util.Locale
import kotlin.math.floor

/*
 * What a rocket's 2S pack is, and what the app says of it (#2157).  The out
 * computer measures the pack and judges it (BatteryType.h); the app keeps the
 * setting with the rocket, words the Charge reading, and says why a battery is
 * red or orange.  iOS twin: BatteryType.swift.
 *
 * The limits and the texts are written down once, in
 * tests_cpp/fixtures/app_behavior/battery_types.json: the firmware and both
 * apps are tested against it.
 */

/**
 * The setting ([raw] on the wire: BLE cmd 88, the readback's "bty").
 *
 * [readyVolts], [minVolts] and [checkTypeVolts] are the out computer's lines:
 * green from the first, "Do not fly" under the second, and over the third it
 * is no pack of this type.
 */
public enum class BatteryType(
    public val raw: Int,
    /** In the settings, and wherever the app names one. */
    public val label: String,
    public val readyVolts: Float,
    public val minVolts: Float,
    public val checkTypeVolts: Float?,
) {
    /** LiPo or Li-ion, the default. */
    LIPO(0, "LiPo or Li-ion", 7.2f, 7.0f, null),
    LIFEPO4(1, "LiFePO4", 6.5f, 6.4f, 7.4f),
    ;

    public companion object {
        public fun of(raw: Int?): BatteryType? = entries.firstOrNull { it.raw == raw }
    }
}

/**
 * What a telemetry frame says of the pack's type ("btp"): a LiFePO4 pack has
 * no percentage, so its frame names the type in place of "soc".
 */
public enum class BatteryCode(public val raw: Int) {
    /** A percentage: a LiPo or Li-ion pack, or firmware from before the setting. */
    PERCENT(0),
    LIFEPO4(1),

    /** ... on a board that needs more than such a pack rests at to switch on. */
    LIFEPO4_UNFIT(2),
    ;

    public val type: BatteryType get() = if (this == PERCENT) BatteryType.LIPO else BatteryType.LIFEPO4

    public companion object {
        public fun of(raw: Int?): BatteryCode? = entries.firstOrNull { it.raw == raw }

        /**
         * A base station from before the setting passes the charge field on as
         * it is: "soc" -100 or -101, which no percentage reaches.
         */
        public fun ofSoc(soc: Double?): BatteryCode = when {
            soc == null || !(soc <= -99.5) -> PERCENT
            soc > -100.5 -> LIFEPO4
            else -> LIFEPO4_UNFIT
        }
    }
}

public object BatteryText {
    public const val CHECK_TYPE: String = "Check Type"

    /**
     * Degraded under this is a pack that runs low, over it one that is not of
     * the type: the relayed voltage is rounded, so near a line it may lie on
     * the other side than the one the board judged by.
     */
    private const val BETWEEN_LINES = 7.0f

    /** Under this the board measures no pack, only the USB supply. */
    private const val NO_PACK_VOLTS = 5.5f

    /** Over this no 2S pack (pack_overvoltage_policy.h). */
    private const val TOO_HIGH_VOLTS = 9.0f

    /**
     * What the board says of this voltage once its flight computer is on: off,
     * it says nothing (BatteryType.h, shBatteryState).
     */
    public fun judged(code: BatteryCode, volts: Float?): TelemetryData.SensorHealth {
        if (volts == null || !(volts >= NO_PACK_VOLTS)) return TelemetryData.SensorHealth.NA
        val t = code.type
        return when {
            code == BatteryCode.LIFEPO4_UNFIT || volts > TOO_HIGH_VOLTS || volts < t.minVolts ->
                TelemetryData.SensorHealth.BAD
            volts >= t.readyVolts && volts <= (t.checkTypeVolts ?: TOO_HIGH_VOLTS) -> TelemetryData.SensorHealth.OK
            else -> TelemetryData.SensorHealth.DEGRADED
        }
    }

    /** The Charge reading of a LiFePO4 pack.  Null: no voltage to go by. */
    public fun charge(code: BatteryCode, volts: Float?, health: TelemetryData.SensorHealth): String? {
        if (code == BatteryCode.PERCENT || volts == null) return null
        if (code == BatteryCode.LIFEPO4) {
            when (health) {
                TelemetryData.SensorHealth.OK -> return "OK"
                TelemetryData.SensorHealth.DEGRADED -> return if (volts > BETWEEN_LINES) CHECK_TYPE else "Low"
                TelemetryData.SensorHealth.BAD -> return if (volts > BETWEEN_LINES) CHECK_TYPE else "Empty"
                TelemetryData.SensorHealth.NA -> {}   // the flight computer is off: by the voltage
            }
        }
        val t = BatteryType.LIFEPO4
        return when {
            t.checkTypeVolts != null && volts > t.checkTypeVolts -> CHECK_TYPE
            volts >= t.readyVolts -> "OK"
            volts >= t.minVolts -> "Low"
            else -> "Empty"
        }
    }

    /**
     * Why the battery is red or orange, where the color alone would mislead,
     * and a low LiPo while the flight computer is off, when nothing judges it:
     * a board left on its pack runs that flat.  Null: nothing to add.  Quiet in
     * flight, where nobody can change the pack.
     */
    public fun advisory(
        code: BatteryCode,
        volts: Float?,
        health: TelemetryData.SensorHealth,
        state: String,
        flightComputerOff: Boolean,
        family: BoardFamily?,
    ): String? {
        if (volts == null || state == "INFLIGHT") return null
        return when (code) {
            BatteryCode.PERCENT ->
                if (flightComputerOff && health == TelemetryData.SensorHealth.NA &&
                    volts >= NO_PACK_VOLTS && volts < BatteryType.LIPO.minVolts
                ) {
                    // Rounded down: 6.97 V must not read as the 7.0 V it is under.
                    String.format(
                        Locale.ROOT, "Battery %.1f V is low. Charge it or unplug it.",
                        floor(volts.toDouble() * 10 + 0.01) / 10,
                    )
                } else {
                    null
                }
            BatteryCode.LIFEPO4_UNFIT -> unfit(family)
            BatteryCode.LIFEPO4 ->
                if (charge(code, volts, health) != CHECK_TYPE) null
                else "$NOT_LIFEPO4 $CHECK_THE_TYPE"
        }
    }

    public const val NOT_LIFEPO4: String = "This is not a LiFePO4 pack: its voltage is too high for one."
    public const val CHECK_THE_TYPE: String = "Check the battery type in the rocket's settings."

    /**
     * "slp": the board was gone because it went to sleep on a nearly empty LiPo
     * (the out computer's pack_sleep_policy.h).
     */
    public const val SLEPT: String = "This board switched itself off to save the battery, which was under 6.4 V."

    /** LiFePO4 is set, and the board does not start on such a pack. */
    public fun unfit(family: BoardFamily?): String =
        if (family == BoardFamily.BEETLE) {
            "This Beetle needs about 7.0 V to start, and a LiFePO4 pack rests at about 6.6 V. " +
                "Use a LiPo or Li-ion pack, or a Beetle V4."
        } else {
            "This board may not start on a LiFePO4 pack, which rests at about 6.6 V. Use a LiPo or Li-ion pack."
        }

    /** Under the setting.  [code]: what the connected board says of the pack. */
    public fun settingCaption(type: BatteryType, code: BatteryCode, family: BoardFamily?): String = when {
        type == BatteryType.LIPO ->
            "The charge is worked out from the pack's voltage. Do not fly under 7.0 V."
        code == BatteryCode.LIFEPO4_UNFIT -> unfit(family)
        else ->
            "A LiFePO4 pack rests at about 6.6 V for most of its charge, so the app cannot show how full it is. " +
                "Charge it before each flying day."
    }

    /** The pre-flight checklist's reason to wait for the pack: USB is about 5 V. */
    public fun needsFlightBattery(type: BatteryType): String =
        String.format(Locale.ROOT, "Needs the flight battery (%.1f V or more)", type.minVolts)
}

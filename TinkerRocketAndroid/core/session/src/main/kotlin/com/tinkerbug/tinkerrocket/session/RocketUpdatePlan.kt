package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryCode
import com.tinkerbug.tinkerrocket.protocol.EspImage
import com.tinkerbug.tinkerrocket.protocol.FirmwareBundle
import java.util.Locale
import kotlin.math.roundToInt

/*
 * The rules of a whole-rocket update: the out computer and the flight
 * computer from one package, in one run (docs/plans/rocket-firmware-bundle.md).
 * Pure decisions only; [RocketUpdateSession] runs them. iOS twin:
 * RocketUpdatePlan.swift. Both suites run the same case table,
 * tests_cpp/fixtures/app_behavior/rocket_update.json, so change the two
 * together.
 *
 * Why there is an order at all. The flight computer's image reaches it
 * through the out computer, and the out computer is the end built to tolerate
 * the other being older: its config-report parser accepts every older version
 * because "an OC updated ahead of its FC is the normal OTA order". A new
 * flight computer behind an old out computer refuses the pyro and flight stabilization
 * settings the old one sends. So while the two disagree, the out computer
 * must be the newer one: an upgrade flashes it first, a downgrade flashes the
 * flight computer first.
 */

/**
 * One of the rocket's two processors. [raw] is the case table's name for it.
 *
 * [label] is iOS `RocketComputer.name`: a Kotlin enum's `name` is its
 * constant's own name and cannot be replaced.
 */
public enum class RocketComputer(public val raw: String, public val label: String) {
    OUT_COMPUTER("oc", "out computer"),
    FLIGHT_COMPUTER("fc", "flight computer"),
}

/**
 * The two versions a run is putting on the rocket: each image's own
 * `esp_app_desc_t.version`.
 */
public data class RocketUpdateTarget(val ocVersion: String, val fcVersion: String) {
    public fun version(of: RocketComputer): String =
        if (of == RocketComputer.OUT_COMPUTER) ocVersion else fcVersion
}

/** Why a run will not start. [raw] is the case table's name for it. */
public enum class RocketUpdateRefusal(public val raw: String) {
    NOT_CONNECTED("notConnected"),
    BASE_STATION("baseStation"),
    NO_TELEMETRY("noTelemetry"),
    IN_FLIGHT("inFlight"),
    PYRO_ARMED("pyroArmed"),
    LOW_BATTERY("lowBattery"),

    /** A base station only: a rocket it hears is in flight (#2157, GAP-U2). */
    HEARD_IN_FLIGHT("heardInFlight");

    /** Written for the person at the rocket. */
    public fun message(
        soc: Float?,
        battery: BatteryCode = BatteryCode.PERCENT,
        volts: Float? = null,
    ): String = when (this) {
        NOT_CONNECTED -> "Connect to the board first."
        BASE_STATION -> "A base station has no flight computer to update with it."
        NO_TELEMETRY -> "Waiting for the board's first telemetry."
        IN_FLIGHT -> "The rocket reports that it is in flight."
        // The flight computer raises its arm line only around a firing pulse,
        // and docs/glossary.md has FIRING for that, not "armed".
        PYRO_ARMED -> "A channel is firing now."
        HEARD_IN_FLIGHT -> "A rocket the base station hears is in flight."
        LOW_BATTERY -> if (battery != BatteryCode.PERCENT) {
            // A LiFePO4 pack has no percentage to go by.
            val at = volts?.let { String.format(Locale.ROOT, "%.2f V", it) } ?: "low"
            "The battery is at $at. Charge it above " +
                String.format(Locale.ROOT, "%.1f V first.", battery.type.readyVolts)
        } else {
            val pct = soc?.let { "${it.roundToInt()} %" } ?: "low"
            "The battery is at $pct. Charge it above " +
                "${RocketUpdatePlan.MIN_BATTERY_PERCENT.toInt()} % first."
        }
    }
}

/**
 * Two picked images sorted into the out computer's and the flight
 * computer's, or the reason they are not a pair.
 */
public sealed interface RocketUpdatePairing {
    /** Indices into the images given. */
    public data class Pair(val oc: Int, val fc: Int) : RocketUpdatePairing
    public data class Refuse(val why: RocketUpdatePairRefusal) : RocketUpdatePairing
}

public enum class RocketUpdatePairRefusal(public val raw: String) {
    NOT_TWO("notTwo"),
    NOT_FIRMWARE("notFirmware"),
    NO_OUT_COMPUTER("noOutComputer"),
    NO_FLIGHT_COMPUTER("noFlightComputer"),
    DIFFERENT_COMMITS("differentCommits");

    public val message: String
        get() = when (this) {
            NOT_TWO ->
                "Choose exactly two files: the out computer's .bin and the flight computer's .bin."
            NOT_FIRMWARE ->
                "One of the files is not a firmware file. Choose the .trfw file of a release, " +
                    "or its two .bin files."
            NO_OUT_COMPUTER ->
                "Neither file is the out computer's firmware."
            NO_FLIGHT_COMPUTER ->
                "Neither file is the flight computer's firmware."
            DIFFERENT_COMMITS ->
                "The two files are not from the same release. Choose two files from one release."
        }
}

public object RocketUpdatePlan {

    /**
     * Below this state of charge a run does not start. A first guess, to be
     * set on the bench (plan, open question 4). Unknown charge does not block.
     */
    public const val MIN_BATTERY_PERCENT: Float = 30f

    public enum class Mode(public val raw: String) {
        /**
         * The user asked for an update: both computers, always, even one
         * that already runs its image.
         */
        FULL("full"),

        /**
         * Finish a run that stopped partway: only the computers not yet on
         * the target.
         */
        FINISH("finish");

        public companion object {
            public fun fromRaw(raw: String): Mode? = entries.firstOrNull { it.raw == raw }
        }
    }

    // ── Version stamps ───────────────────────────────────────────────────

    /**
     * The commit a version stamp names: everything before the first `-` or
     * `+` (`eb631a18-v10+20261209-1141` → `eb631a18`). The same rule as
     * [FirmwareStamp.gitSha]. Null for an empty stamp or the out computer's
     * "unknown" (flight computer unreachable).
     *
     * The rule lives in [FirmwareBundle.commit], in :core:protocol, because
     * the release manifest pairs images by it too; this is the name iOS gives
     * it (`RocketUpdatePlan.commit(of:)`).
     */
    public fun commit(version: String): String? = FirmwareBundle.commit(version)

    /**
     * The build time a stamp carries, `+yyyymmdd-hhmm` → `yyyymmddhhmm`,
     * which sorts as time. Null when the stamp has none.
     */
    public fun buildStamp(version: String): String? {
        val plus = version.indexOf('+')
        if (plus < 0) return null
        val digits = version.substring(plus + 1).filter { it != '-' }
        if (digits.length != 12 || !digits.all { it.isDigit() }) return null
        return digits
    }

    /**
     * A version a computer actually reported: not empty and not the out
     * computer's "unknown" placeholder for a flight computer it cannot reach.
     */
    public fun isKnown(version: String): Boolean {
        val v = version.trim()
        return v.isNotEmpty() && v.lowercase() != "unknown"
    }

    // ── Order ────────────────────────────────────────────────────────────

    /**
     * Which computers a run flashes, in order.
     *
     * The out computer goes first unless this is a downgrade: the out
     * computer's image is older than what it runs now, by build time. A
     * flight computer that has not reported a version cannot go first (it may
     * be off, silent or in rescue mode), so the out computer does.
     */
    public fun steps(
        target: RocketUpdateTarget,
        runningOc: String,
        runningFc: String,
        mode: Mode,
    ): List<RocketComputer> {
        var order = listOf(RocketComputer.OUT_COMPUTER, RocketComputer.FLIGHT_COMPUTER)
        val image = buildStamp(target.ocVersion)
        val running = buildStamp(runningOc)
        if (isKnown(runningFc) && image != null && running != null && image < running) {
            order = listOf(RocketComputer.FLIGHT_COMPUTER, RocketComputer.OUT_COMPUTER)
        }
        if (mode != Mode.FINISH) return order
        return order.filter { c ->
            val now = if (c == RocketComputer.OUT_COMPUTER) runningOc else runningFc
            now != target.version(c)
        }
    }

    /**
     * The computers still owed their image by a run that was started, or
     * empty when there is no such run or both are on its versions.
     */
    public fun unfinished(
        pending: RocketUpdateTarget?,
        runningOc: String,
        runningFc: String,
    ): List<RocketComputer> {
        pending ?: return emptyList()
        return steps(pending, runningOc, runningFc, Mode.FINISH)
    }

    // ── Holding settings back ────────────────────────────────────────────

    /**
     * Whether the app must send the rocket no settings now.
     *
     * From the moment a run starts until both computers run its versions.
     * Between the two steps the computers disagree, and a pyro config the new
     * out computer saves is one the old flight computer refuses. A run that
     * stopped partway keeps holding until it is finished or discarded. A
     * mismatch with no run behind it (a bench pairing on purpose) does not
     * hold: nothing here can tell it from a deliberate one.
     */
    public fun holdsSettings(
        pending: RocketUpdateTarget?,
        runActive: Boolean,
        runningOc: String,
        runningFc: String,
    ): Boolean {
        if (runActive) return true
        return unfinished(pending, runningOc, runningFc).isNotEmpty()
    }

    // ── Starting ─────────────────────────────────────────────────────────

    /** Why a run may not start now, or null when it may. */
    public fun startRefusal(
        isConnected: Boolean,
        isBaseStation: Boolean,
        hasTelemetry: Boolean,
        state: String,
        pyroArmed: Boolean,
        soc: Float?,
        battery: BatteryCode = BatteryCode.PERCENT,
        volts: Float? = null,
    ): RocketUpdateRefusal? {
        if (!isConnected) return RocketUpdateRefusal.NOT_CONNECTED
        if (isBaseStation) return RocketUpdateRefusal.BASE_STATION
        if (!hasTelemetry) return RocketUpdateRefusal.NO_TELEMETRY
        // The firmware refuses an update in flight too (#1106); saying so
        // here keeps a run from starting only to fail at its first step.
        if (state == "INFLIGHT") return RocketUpdateRefusal.IN_FLIGHT
        if (pyroArmed) return RocketUpdateRefusal.PYRO_ARMED
        val low = if (battery != BatteryCode.PERCENT) volts != null && volts < battery.type.readyVolts
        else soc != null && soc < MIN_BATTERY_PERCENT
        if (low) return RocketUpdateRefusal.LOW_BATTERY
        return null
    }

    // ── Starting one computer, or a base station ─────────────────────────

    /**
     * Why a one-computer Flash may not start now, or null when it may (#2157,
     * GAP-U2). The cases both apps share are in
     * tests_cpp/fixtures/app_behavior/update_and_scan_checks.json.
     *
     * A rocket's board goes by the whole-board rules above, in flight, firing
     * and battery, but does not wait for telemetry: this is the way to repair
     * a board that sends none, and the board refuses by itself what it must.
     * A base station has no flight or pyro state of its own. It goes by the
     * rockets it hears ([heardInFlight], see [HeardFlight]) and by its own
     * battery ([baseSoc]); the [state], [pyroArmed] and [soc] in its telemetry
     * are the followed rocket's, and say nothing of it.
     */
    public fun computerStartRefusal(
        isConnected: Boolean,
        isBaseStation: Boolean,
        state: String,
        pyroArmed: Boolean,
        soc: Float?,
        battery: BatteryCode = BatteryCode.PERCENT,
        volts: Float? = null,
        heardInFlight: Boolean,
        baseSoc: Float?,
    ): RocketUpdateRefusal? {
        if (!isBaseStation) {
            return startRefusal(
                isConnected = isConnected, isBaseStation = false, hasTelemetry = true, state = state,
                pyroArmed = pyroArmed, soc = soc, battery = battery, volts = volts,
            )
        }
        if (!isConnected) return RocketUpdateRefusal.NOT_CONNECTED
        // The base station refuses it too (`bsOtaVeto`): its restart would
        // drop the rocket's packets and its log.
        if (heardInFlight) return RocketUpdateRefusal.HEARD_IN_FLIGHT
        if (baseSoc != null && baseSoc < MIN_BATTERY_PERCENT) return RocketUpdateRefusal.LOW_BATTERY
        return null
    }

    /**
     * Whether the app asks about connected charges before it flashes. A base
     * station has no pyro channels.
     */
    public fun asksAboutCharges(isBaseStation: Boolean): Boolean = !isBaseStation

    // ── Pairing two picked files ─────────────────────────────────────────

    /**
     * Sort two images into the out computer's and the flight computer's.
     * [projects] and [versions] are each image's `esp_app_desc_t` fields,
     * null for a file that is not an ESP-IDF image. Whether each image fits
     * THIS rocket's boards is [EspImage.check]'s job, run on each afterwards.
     */
    public fun pair(projects: List<String?>, versions: List<String?>): RocketUpdatePairing {
        if (projects.size != 2 || versions.size != 2) {
            return RocketUpdatePairing.Refuse(RocketUpdatePairRefusal.NOT_TWO)
        }
        if (projects.any { it == null }) {
            return RocketUpdatePairing.Refuse(RocketUpdatePairRefusal.NOT_FIRMWARE)
        }
        val oc = projects.indexOf(EspImage.PROJECT_OC)
        if (oc < 0) return RocketUpdatePairing.Refuse(RocketUpdatePairRefusal.NO_OUT_COMPUTER)
        val fc = projects.indexOf(EspImage.PROJECT_FC)
        if (fc < 0 || fc == oc) {
            return RocketUpdatePairing.Refuse(RocketUpdatePairRefusal.NO_FLIGHT_COMPUTER)
        }
        val a = versions[oc]?.let(::commit)
        val b = versions[fc]?.let(::commit)
        if (a == null || b == null || a != b) {
            return RocketUpdatePairing.Refuse(RocketUpdatePairRefusal.DIFFERENT_COMMITS)
        }
        return RocketUpdatePairing.Pair(oc = oc, fc = fc)
    }
}

/**
 * The words of an update that the whole board and one computer share (#2157,
 * GAP-U2). iOS twin: `RocketUpdateText` in RocketUpdatePlan.swift.
 */
public object RocketUpdateText {
    /** Asked before the whole board is updated. */
    public const val BOARD_TITLE: String = "Update the board?"

    /** Asked before one of a rocket's computers is flashed. */
    public fun title(computer: RocketComputer): String = "Update the ${computer.label}?"

    public const val QUESTION: String =
        "Keep the rocket on, keep the phone next to the rocket, and don't connect any charges."
    public const val CHARGE_UNKNOWN: String = "The battery's charge is not reported. Make sure it is charged."
    public const val CONFIRM: String = "Update"
    public const val CANCEL: String = "Cancel"

    /**
     * The sentence for a board that refused the update by itself. [err] is the
     * word in its ota_status frame (`OtaVetoPolicy`, `bsOtaVeto`). null for a
     * word this app has no sentence for.
     */
    public fun boardRefusal(err: String?, isBaseStation: Boolean): String? = when (err) {
        // The base station holds on to a rocket that restarted in flight too,
        // so its sentence does not say "is in flight".
        "inflight_refused" -> if (isBaseStation) {
            "The base station refused the update: a rocket it heard in flight has not " +
                "reported landing. Nothing was installed. Update it after the rocket has landed."
        } else {
            "The board refused the update: the rocket is in flight. Nothing was installed. " +
                "Update it after the rocket has landed."
        }
        "pyro_armed" ->
            "The board refused the update: a channel is firing now. Nothing was installed. Try again."
        else -> null
    }
}

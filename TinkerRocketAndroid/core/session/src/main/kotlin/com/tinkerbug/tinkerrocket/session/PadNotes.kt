package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BatteryText
import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import com.tinkerbug.tinkerrocket.protocol.TrimAdvisory

/**
 * The lines of the Attention card: what is worth knowing of the rocket on
 * screen and is not a reason of its verdict.  Pure rules, no views:
 * `AttentionCard` only draws them.
 *
 * What is red on the pad is a reason of the verdict ([PadVerdict]), so while
 * the verdict judges the board no line here is red, and none stands red over
 * "Ready to fly" (#2157 T01-S4).  Each line says what to do, where something
 * can be done.
 *
 * iOS twin: PadNotes.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
 */
public object PadNotes {

    /** What a line is about.  The views choose its icon by it.  [raw]: its name in the shared cases. */
    public enum class Kind(public val raw: String) {
        PYRO_FAULT("pyroFault"),
        SELF_POWERED("selfPowered"),
        BATTERY("battery"),
        TWO_BOARDS("twoBoards"),
        FIRMWARE("firmware"),
        LORA_OFF("loraOff"),
        NO_REGION("noRegion"),
        LOST_ON_CHANNEL("lostOnChannel"),
        HOLDUP("holdup"),
        PYRO_OVERLAP("pyroOverlap"),
        RADIO_BOARD("radioBoard"),
        NOT_CALIBRATED("notCalibrated"),
        TRIMMED("trimmed"),
        FIRMWARE_DIFFERS("firmwareDiffers"),
        PACING("pacing"),
    }

    public data class Note(
        val kind: Kind,
        val level: StatusLevel,
        val text: String,
        /** A tap on it opens Settings, where what it names is mended. */
        val opensSettings: Boolean = false,
    )

    /** What the phone knows of the board and none of its frames says. */
    public data class Known(
        /** What the board is, null while that is not known. */
        val family: BoardFamily? = null,
        /** Its two computers do not run one firmware.  Only its own link says. */
        val firmware: BoardFirmware? = null,
        /**
         * Its two computers say they run different commits
         * ([BoardFirmware.computersDiffer]).  [firmware] says so by itself
         * where it is [BoardFirmware.DIFFERS]; while an update is
         * [BoardFirmware.UNFINISHED] only this does, and the boards' line
         * below goes by it.
         */
        val computersDiffer: Boolean = false,
        /** LoRa Telemetry is switched off in its settings. */
        val loraOff: Boolean = false,
        /** It reports that it has no LoRa region (0), and its radio is off. */
        val noRegion: Boolean = false,
        /**
         * How to get a relayed rocket back that was lost on a chosen channel
         * ([RadioLines.lostOnChannel]).
         */
        val lostOnChannel: String? = null,
        /**
         * "Not calibrated: …", as the board said it; of a relayed one, as its
         * record has it from its last Bluetooth link, which the line says.
         */
        val notCalibrated: String? = null,
        /** The frames were cut short to fit the link (#1085). */
        val trimmed: Boolean = false,
        /** The boards on the dashboard run different commits, in the words of [FirmwareStamp.mismatchLine]. */
        val firmwareDiffers: String? = null,
        /**
         * Between the frames of a rocket that spaces them out on the ground,
         * where the Readiness card is not there to say it.
         */
        val pacing: String? = null,
    )

    public const val CALIBRATE: String = "Calibrate in Settings › Calibration."

    /** The hold-up capacitor carries the board over a break in battery power. */
    public const val HOLDUP_FIX: String = "A break in battery power would restart the board. Contact support if the" +
        " problem persists after a restart."
    public const val RADIO_BOARD_FIX: String = "Check its cable, then unplug the battery and plug it in again."
    public const val RADIO_BOARD_FIRMWARE_FIX: String = "Update the daughterboard's firmware."

    /** "mst" of a daughterboard whose firmware does not match the board's (#412). */
    private const val MODEM_INCOMPATIBLE = 3

    /**
     * Whether the verdict has judged the board on the pad: it then gives
     * every reason, and what is one of them is not said twice.
     */
    public fun isJudged(verdict: PadVerdict, phase: DisplayPhase): Boolean =
        (phase == DisplayPhase.ON_PAD || phase == DisplayPhase.WAITING) &&
            (verdict.level == StatusLevel.OK || verdict.reasons.isNotEmpty())

    /** Red first, then orange, then what is only worth knowing. */
    public fun of(
        t: TelemetryData,
        relayed: Boolean,
        phase: DisplayPhase,
        verdict: PadVerdict,
        known: Known = Known(),
    ): List<Note> {
        val notes = mutableListOf<Note>()
        val said = verdict.reasons.map { it.short }.toSet()
        val judged = isJudged(verdict, phase)

        // #1553: the pyro fault-current trip fired this boot, so a channel
        // likely did not fire.
        if (PadVerdict.FAULT_TRIP !in said) {
            t.pyroFaultAdvisoryText?.let { notes += Note(Kind.PYRO_FAULT, StatusLevel.STOP, it) }
        }
        // Not in the air: a flight it took up again has a card of its own
        // ([RestoredFlight.cardText]), and one launched since is a real one.
        val asked = phase == DisplayPhase.OFF || phase == DisplayPhase.POWER_OFF_SENT
        if (!relayed && t.selfPowered && !asked && !phase.inFlight && RestoredFlight.SHORT !in said) {
            notes += Note(Kind.SELF_POWERED, StatusLevel.STOP, "${RestoredFlight.WHY} ${RestoredFlight.FIX}")
        }
        // What the battery's colour does not say.  The best time for it:
        // before the flight computer is on, when nothing judges the pack.
        // On the pad the verdict judges it, and that the board had switched
        // itself off is no reason of it: that is over.
        val battery = t.batteryAdvisoryText(known.family)
        if (t.batterySlept && (judged || battery == BatteryText.SLEPT)) {
            notes += Note(Kind.BATTERY, StatusLevel.CAUTION, BatteryText.SLEPT)
        } else if (!judged && battery != null) {
            notes += Note(Kind.BATTERY, StatusLevel.STOP, battery)
        }
        if (!relayed) {
            // Where the verdict gives no reasons, as while the flight computer
            // is off: there an update that stopped usually leaves it.
            known.firmware?.takeIf { it.short !in said }?.let {
                notes += Note(Kind.FIRMWARE, StatusLevel.CAUTION, it.text, opensSettings = true)
            }
            // A rocket with its radio off looks like any other from a phone
            // on its own link, until it flies and nothing follows it.
            if (phase != DisplayPhase.OFF && (known.loraOff || known.noRegion)) {
                val words = (if (known.loraOff) LoraDot.SwitchedOff else LoraDot.NoRegion).detail
                notes += Note(
                    if (known.loraOff) Kind.LORA_OFF else Kind.NO_REGION, StatusLevel.CAUTION,
                    "${words.why} ${words.fix}", opensSettings = true,
                )
            }
            // #1166: the hold-up capacitor never charged.  It looks like one
            // that did, until the pack loses contact.
            t.holdupAdvisoryText?.let { notes += Note(Kind.HOLDUP, StatusLevel.CAUTION, "$it. $HOLDUP_FIX") }
            t.pyroOverlapAdvisoryText?.let { notes += Note(Kind.PYRO_OVERLAP, StatusLevel.CAUTION, it) }
            // #412: the LoRa daughterboard is absent or its firmware does not
            // match the board's.
            t.modemAdvisoryText?.let {
                val fix = if (t.modemState == MODEM_INCOMPATIBLE) RADIO_BOARD_FIRMWARE_FIX else RADIO_BOARD_FIX
                notes += Note(Kind.RADIO_BOARD, StatusLevel.CAUTION, "$it. $fix")
            }
            // #1629: what this board's flight computer lacks for calibration.
            if (phase != DisplayPhase.OFF) {
                known.notCalibrated?.let {
                    notes += Note(Kind.NOT_CALIBRATED, StatusLevel.CAUTION, "$it. $CALIBRATE", opensSettings = true)
                }
            }
        } else {
            known.lostOnChannel?.let { notes += Note(Kind.LOST_ON_CHANNEL, StatusLevel.CAUTION, it) }
            // Nothing can be calibrated through a base station.
            known.notCalibrated?.let { notes += Note(Kind.NOT_CALIBRATED, StatusLevel.CAUTION, it) }
        }
        if (known.trimmed) notes += Note(Kind.TRIMMED, StatusLevel.CAUTION, TrimAdvisory.TEXT)
        // Not while this board's own two computers differ: they are two of the
        // units that the line compares, so it would say what the list or the
        // verdict says already ("… differ inside Dart: run its firmware update
        // again").  An update left unfinished with both computers still on one
        // commit is another fact than a board on an older release than the
        // base station, so there the line stays: it was gone after an update
        // that failed before it changed anything (owner, 2026-12-31).
        val ownDiffer = known.firmware == BoardFirmware.DIFFERS ||
            (known.firmware == BoardFirmware.UNFINISHED && known.computersDiffer)
        if (relayed || !ownDiffer) {
            known.firmwareDiffers?.let { notes += Note(Kind.FIRMWARE_DIFFERS, StatusLevel.CAUTION, it) }
        }
        known.pacing?.let { notes += Note(Kind.PACING, StatusLevel.NEUTRAL, it) }
        return listOf(StatusLevel.STOP, StatusLevel.CAUTION, StatusLevel.NEUTRAL)
            .flatMap { level -> notes.filter { it.level == level } }
    }

    /**
     * A Board ID that looks like two boards, of every rocket with a row: it
     * keeps that one's pyro test off, whichever is on screen.  Orange, as its
     * reason in the verdict is (owner, 2026-12-28).
     */
    public fun twoBoards(warnings: List<String>): List<Note> =
        warnings.map { Note(Kind.TWO_BOARDS, StatusLevel.CAUTION, it) }
}

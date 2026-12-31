package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.BoardFamily
import com.tinkerbug.tinkerrocket.protocol.EspImage

/**
 * #2157 E5: what a file download or delete on a powered rocket costs if it
 * launches meanwhile.  iOS twin: TransferLaunchRisk.swift.  Both suites run
 * tests_cpp/fixtures/app_behavior/transfer_launch_risk.json.
 *
 * While it serves the phone, an out computer with firmware from before E5 does
 * not hear the flight computer.  A launch then is not recorded.  On a board
 * whose arm needs both computers (the Beetle, and the Mantis from V10 on), the
 * out computer does not give its half either, so no charge fires.  Newer
 * firmware ends the transfer at launch and says so with a flag in its storage
 * frame.
 */
public object TransferLaunchRisk {

    /**
     * Does the app have to say "do not launch" before a download or a delete?
     *
     * Not after a landing: the rocket has to be powered off and on again before
     * it can launch.  Not in flight either: the board refuses both then.
     * [hearsLaunch] is null while the board has sent no storage frame, which a
     * live link brings within 3 s.
     */
    public fun warns(
        baseStation: Boolean,
        hasReceivedTelemetry: Boolean,
        pwrPinOn: Boolean,
        state: String,
        hearsLaunch: Boolean?,
    ): Boolean {
        if (baseStation || !hasReceivedTelemetry || !pwrPinOn) return false
        if (state == "LANDED" || state == "INFLIGHT") return false
        return hearsLaunch != true
    }

    /**
     * Do this board's charges need the out computer's half of the arm
     * (config::ARM_CONSENT_PIN)?  Sources in the order of [BoardFamily.of].  A
     * board that names no revision counts as one that does.
     */
    public fun armNeedsConsent(
        fcBoard: String?,
        ocBoard: String?,
        fcFirmware: String?,
        ocFirmware: String?,
    ): Boolean {
        val revision = listOf(fcBoard, ocBoard, EspImage.boardSuffix(fcFirmware), EspImage.boardSuffix(ocFirmware))
            .firstOrNull { BoardFamily.fromRevision(it) != null }
        if (revision == null || BoardFamily.fromRevision(revision) != BoardFamily.MANTIS) return true
        val number = revision.trim().drop(1).takeWhile { it.isDigit() }.toIntOrNull()
        return (number ?: FIRST_MANTIS_WITH_CONSENT) >= FIRST_MANTIS_WITH_CONSENT
    }

    private const val FIRST_MANTIS_WITH_CONSENT = 10

    public const val DOWNLOAD_TITLE: String = "Do not launch during the download"

    public fun downloadText(armNeedsConsent: Boolean): String =
        "The rocket is on, and this board's firmware can't hear a launch while it sends a file. " +
            "If it launches, " +
            (if (armNeedsConsent) "no charge can fire until the download ends, and the flight is not recorded. "
            else "the flight is not recorded. ") +
            "Updating the firmware removes this limit."

    /** Goes under the question whether to delete. */
    public fun deleteText(armNeedsConsent: Boolean): String =
        "Do not launch until this is done: the board can't hear a launch meanwhile, " +
            (if (armNeedsConsent) "and no charge can fire." else "and the flight would not be recorded.")

    /** After the fact, when the board reports a launch it did not hear (#1271). */
    public fun missedLaunchText(armNeedsConsent: Boolean): String =
        "The rocket launched during a file transfer. " +
            (if (armNeedsConsent) "No charge could fire until the transfer ended, so treat its charges as live. " else "") +
            "That flight's data can't be recovered."
}

/** Say "do not launch" before a download or a delete on this board? */
public val DeviceSession.warnsOfLaunchDuringTransfer: Boolean
    get() = TransferLaunchRisk.warns(
        baseStation = isBaseStation,
        hasReceivedTelemetry = hasReceivedTelemetry.value,
        pwrPinOn = telemetry.value.pwrPinOn,
        state = telemetry.value.state,
        hearsLaunch = rocketStorage.value?.hearsLaunch,
    )

public val DeviceSession.armNeedsConsent: Boolean
    get() = identity.value.let {
        TransferLaunchRisk.armNeedsConsent(it.fcBoardRev, it.ocBoardRev, it.fcFirmwareVersion, it.firmwareVersion)
    }

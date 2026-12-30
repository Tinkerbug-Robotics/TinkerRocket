package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.OwnerCode

/**
 * Every word about the owner code (docs/plans/2157-owner-code.md, words after
 * docs/glossary.md).  Never "lock": LOCKED is the pyro state after landing.
 * iOS twin: OwnerCopy.swift, same words; the shared cases are in
 * tests_cpp/fixtures/app_behavior/owner_code.json.
 */
public object OwnerCopy {
    public const val SHARE_ACCESS: String = "Share Access"
    public const val OWNER_CODE: String = "Owner Code"

    // ── The scan list ────────────────────────────────────────────────────

    public const val NEEDS_CODE: String = "Needs a Code"
    public const val YOURS: String = "Yours"

    public fun sharedBy(from: String?): String = from?.let { "Shared by $it" } ?: "Shared with You"

    // ── Entering a code ──────────────────────────────────────────────────

    public fun enterIntro(board: String?): String =
        if (board == null) {
            "Enter a code that somebody shared with you, or your own from another phone."
        } else {
            "$board has an owner. Ask for the owner code to connect to it."
        }

    /** The code the phone had did not open the board. */
    public fun changedIntro(board: String): String =
        "The code on this phone does not open $board. Ask its owner for the new one."

    public const val SCAN_QR: String = "Scan QR Code"
    public const val KEEP_HEADER: String = "Use This Code"
    public const val TODAY: String = "Just Today"
    public const val TODAY_NOTE: String = "Until midnight, on this phone."
    public const val ALWAYS: String = "Always"
    public const val MINE: String = "These Are My Boards"
    public const val MINE_NOTE: String = "You can share the code and make a new one."
    public const val FROM_LABEL: String = "Shared By"
    public const val FROM_PLACEHOLDER: String = "Name (optional)"
    public const val CONNECT: String = "Connect"
    public const val SAVE: String = "Save"
    public const val INCOMPLETE: String = "An owner code has 8 letters and digits."
    public const val WRONG_CODE: String = "That is not the code of this board."
    public const val NOT_SAVED: String = "This phone could not save the code. Nothing has changed."
    public const val CAMERA_OFF: String =
        "The app may not use the camera. Allow it in the phone's settings, or type the code."
    public const val NO_CODE: String = "That QR code has no owner code in it."

    // ── A lost code ──────────────────────────────────────────────────────

    public const val LOST_CODE: String = "I Lost My Code…"
    public const val LOST_TITLE: String = "Lost Code"
    public const val LOST_INTRO: String = "You can take the board back without its code."
    public const val MAKE_IT_MINE: String = "Make It Mine"

    public fun lostSteps(isBaseStation: Boolean?): List<String> = when (isBaseStation) {
        true -> listOf("Switch the Tinker Base off and wait 10 seconds.", "Switch it on again.")
        false -> listOf(
            "Disconnect the battery and wait 10 seconds.",
            "Connect it again.",
        )
        null -> listOf(
            "Disconnect the battery and wait 10 seconds. Switch a Tinker Base off instead.",
            "Connect it, or switch it on, again.",
        )
    } + "Tap $MAKE_IT_MINE within 2 minutes."

    public const val LOST_FOOTER: String =
        "Settings, calibration, name, and flight logs stay on the board. " +
            "Phones with the old code can no longer connect to it."
    public const val LOST_WAITING: String = "Waiting for the board…"
    public const val LOST_READY: String = "The board is ready."
    public const val LOST_TOO_LATE: String = "The 2 minutes are over. Do the steps again."
    public const val LOST_CONNECTING: String = "Connecting…"

    // ── The user's own code ──────────────────────────────────────────────

    public const val PROTECT_TITLE: String = "Protect your boards with an owner code?"
    public const val PROTECT_MESSAGE: String =
        "Other phones then need the code to connect. You can share it with them."
    public const val PROTECT: String = "Protect"
    public const val NOT_NOW: String = "Not Now"

    /** On the page, once the app has made a code for the first board. */
    public const val NEW_CODE_LINE: String = "Your boards have an owner code now. Other phones need it to connect."
    public const val SHOW_CODE: String = "Show Owner Code"
    public const val ENTER_CODE: String = "Enter Code"

    public const val NEW_CODE_TITLE: String = "Your Owner Code"
    public const val NEW_CODE_BODY: String = "Other phones need this code to connect to your boards. " +
        "Print it and keep it in your flight box. The code is also in $SHARE_ACCESS."
    public const val SEND_MESSAGE: String = "Send as a Message…"
    public const val PRINT: String = "Print for the Flight Box…"
    public const val SHARE: String = "Share"
    public const val PRINT_SHORT: String = "Print"

    public const val CODE_FOOTER: String = "The other phone scans this, or types the code."
    public const val NO_OWN_CODE: String = "Any phone with the app can connect to your boards."
    public const val PROTECT_YOUR_BOARDS: String = "Protect Your Boards"
    public const val BOARDS_HEADER: String = "Your Boards"
    public const val BOARDS_FOOTER: String = "As each board said when it last connected to this phone."
    public const val ENTER_A_CODE: String = "Enter a Code…"
    public const val GIVEN_HEADER: String = "Codes You Were Given"
    public const val GIVEN_TODAY: String = "Until Midnight"
    public const val REMOVE_GIVEN: String = "Remove"

    public const val NEW_CODE: String = "New Code…"
    public const val NEW_CODE_QUESTION: String = "Make a new owner code?"
    public const val NEW_CODE_WARNING: String = "Phones with the old code can no longer connect. " +
        "Each board gets the new code the next time it connects."
    public const val MAKE_NEW_CODE: String = "Make a New Code"

    public const val REMOVE_OWNER: String = "Remove Owner…"
    public const val REMOVE_QUESTION: String = "Remove the owner code?"
    public const val REMOVE_WARNING: String = "Any phone can then connect to your boards. " +
        "Each board drops the code the next time it connects."
    public const val REMOVE_CONFIRM: String = "Remove Owner"

    public const val FORGET_CODE: String = "Forget This Code…"
    public const val FORGET_QUESTION: String = "Forget the owner code on this phone?"
    public const val FORGET_WARNING: String = "This phone can't connect to your boards until you " +
        "enter the code again. Your boards keep it."
    public const val FORGET_CONFIRM: String = "Forget the Code"

    public const val DAMAGED_TITLE: String = "Owner Code Damaged"

    public fun damaged(board: String, givenAgain: Boolean): String =
        "$board could not read its owner code, so any phone could connect to it." +
            if (givenAgain) " The app has given it your code again." else ""

    /** In a message, and in the QR code.  [OwnerCode.find] reads it. */
    public fun message(code: String, from: String?, forQr: Boolean = false): String = listOfNotNull(
        "Tinker Rocket owner code: ${OwnerCode.shown(code)}",
        from?.let { "From: $it" },
        "In the app, tap Scan, then tap the board that says $NEEDS_CODE.".takeUnless { forQr },
    ).joinToString("\n")

    public const val PRINT_BODY: String =
        "With this code a phone can connect to these boards: tap the board in the Tinker Rocket app, " +
            "then scan or type the code. Keep it where somebody can find it if your phone fails."

    // ── One board ────────────────────────────────────────────────────────

    public fun boardState(owner: BoardOwner?, mode: OwnerMode, ownLabel: String?, oldLabels: List<String>): String {
        val isOn = mode == OwnerMode.ON
        return when (owner?.state) {
            BoardOwner.State.CODE -> when {
                owner.label != ownLabel && owner.label !in oldLabels -> "Another Owner's"
                mode == OwnerMode.OFF -> "Loses the Code When It Next Connects"
                owner.label == ownLabel -> "Has the Code"
                else -> "Gets the New Code When It Next Connects"
            }
            BoardOwner.State.OLD_FIRMWARE -> if (isOn) "Needs a Firmware Update" else "No Code"
            BoardOwner.State.NO_OWNER, null -> if (isOn) "Gets the Code When It Next Connects" else "No Code"
        }
    }
}

package com.tinkerbug.tinkerrocket.session

/**
 * Whether a board's two computers run one firmware.  They do not after an
 * update that stopped half-way, and such a board is not ready to fly: the
 * verdict says so, the Attention list says so where the verdict gives no
 * reasons, and the checklist's settings step stays open (#2157 GAP-U6).
 *
 * On any phone (user, 2026-12-29): one that did not run the update sees two
 * different commits and says the same of them.  A board paired from two
 * commits on purpose reads "Not ready" as well.
 *
 * iOS twin: BoardFirmware.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/pad_warnings.json, words included.
 */
public enum class BoardFirmware(
    /** The name the shared cases give it. */
    public val raw: String,
    /** The verdict's short form. */
    public val short: String,
    public val why: String,
    public val fix: String,
) {
    /** An update this phone started has yet to reach both computers. */
    UNFINISHED(
        "unfinished", "update not finished",
        "A firmware update from this phone is not finished, so the board's two computers may not match.",
        "Finish it in Settings › Firmware.",
    ),

    /** They run different firmware, and this phone started no update of it. */
    DIFFERS(
        "differs", "firmware does not match",
        "The board's out computer and flight computer run different firmware, as after an update that did not" +
            " finish.",
        "Update the board in Settings › Firmware.",
    ),
    ;

    /** The whole of it: the Attention list's line, and what the checklist's settings step says. */
    public val text: String get() = "$why $fix"

    public companion object {
        /**
         * @param held an update from this phone is running on the board or was
         *   left unfinished ([ActiveRocketSyncer.settingsHold]).
         * @param runningOc what the out computer says it runs; "" or "unknown"
         *   while it has not said, and then nobody can tell.
         * @param runningFc the same of the flight computer.
         */
        public fun of(held: Boolean, runningOc: String, runningFc: String): BoardFirmware? {
            if (held) return UNFINISHED
            return if (computersDiffer(runningOc, runningFc)) DIFFERS else null
        }

        /**
         * Whether the two computers say they run different commits, whatever
         * an update from this phone says of the board: false while one has not
         * said.  An unfinished update that has reached one of them and one
         * that has reached neither are both [UNFINISHED]; only this tells them
         * apart ([PadNotes.Known.computersDiffer]).
         */
        public fun computersDiffer(runningOc: String, runningFc: String): Boolean {
            // By the commit alone, as the dashboard's "Firmware versions differ" line: a
            // board suffix or a build time does not say which source it is.
            val oc = RocketUpdatePlan.commit(runningOc) ?: return false
            val fc = RocketUpdatePlan.commit(runningFc) ?: return false
            return oc != fc
        }

        /**
         * Of the board on [session]'s own link, by what it last said it runs.
         * Null while its two computers match, or one has not said.
         */
        public fun of(session: DeviceSession, syncer: ActiveRocketSyncer?): BoardFirmware? {
            if (session.isBaseStation) return null
            val id = session.identity.value
            return of(syncer?.settingsHold?.invoke(session) == true, id.firmwareVersion, id.fcFirmwareVersion)
        }
    }
}

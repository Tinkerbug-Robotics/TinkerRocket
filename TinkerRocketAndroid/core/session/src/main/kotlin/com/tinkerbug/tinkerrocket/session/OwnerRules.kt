package com.tinkerbug.tinkerrocket.session

/** Whether the app's boards get an owner code.  iOS `OwnerMode`, same names. */
public enum class OwnerMode(public val raw: String) {
    /** Not asked yet. */
    UNDECIDED("undecided"),
    ON("on"),

    /** The user said no, or removed the owner. */
    OFF("off"),
}

/** What the app last knew of one board's owner.  iOS `BoardOwner`. */
public data class BoardOwner(
    val state: State,
    /** The scan label of its code, as hex. */
    val label: String? = null,
    /** The radio mark this phone gave it last, as hex. */
    val mark: String? = null,
) {
    public enum class State(public val raw: String) {
        /** Its firmware knows no owner code. */
        OLD_FIRMWARE("oldFirmware"),
        NO_OWNER("noOwner"),
        CODE("code"),
    }
}

/**
 * What the app does about the owner of a connected board, one thing at a time:
 * each is answered by a new hello, and then asked again
 * (docs/plans/2157-owner-code.md).  iOS twin: `OwnerRules` in OwnerCode.swift;
 * the shared cases are in tests_cpp/fixtures/app_behavior/owner_code.json.
 */
public object OwnerRules {
    /** The mark of a rocket that takes every base station's commands, as hex. */
    public const val NO_MARK: String = "00000000"

    public enum class Access(public val raw: String) {
        /** The board has no owner. */
        NONE("none"),

        /** The code its owner uses now, and the ones from before "New Code". */
        OWN("own"),
        OLD_OWN("oldOwn"),
        SHARED("shared"),
    }

    public data class Situation(
        val mode: OwnerMode,
        val hasOwner: Boolean,
        val access: Access,
        /** Set up on this phone, on this connection, and whether others are. */
        val isSetUp: Boolean,
        val justSetUp: Boolean,
        val hasOtherBoards: Boolean,
        val isRocket: Boolean,
        val hasOtherMark: Boolean,
        /** [wantedMark], the mark of the board's own code, and the last one given. */
        val wantedMark: String?,
        val ownMark: String?,
        val lastMark: String?,
    )

    public sealed interface Step {
        public data object Nothing : Step

        /** The first board of this phone: make the code, give it, show it once. */
        public data object MakeCode : Step
        public data object AskToProtect : Step
        public data object GiveCode : Step
        public data object RemoveOwner : Step
        public data class SetMark(val mark: String) : Step
    }

    public fun next(s: Situation): Step {
        if (!s.hasOwner) {
            if (!s.isSetUp) return Step.Nothing
            return when (s.mode) {
                OwnerMode.ON -> Step.GiveCode
                OwnerMode.OFF -> Step.Nothing
                OwnerMode.UNDECIDED -> if (s.justSetUp && !s.hasOtherBoards) Step.MakeCode else Step.AskToProtect
            }
        }
        if (s.access == Access.OWN || s.access == Access.OLD_OWN) {
            if (s.mode == OwnerMode.OFF) return Step.RemoveOwner
            if (s.access == Access.OLD_OWN) return Step.GiveCode
        }
        val wanted = s.wantedMark
        if (!s.isRocket || wanted == null) return Step.Nothing
        val isThere = if (wanted == s.ownMark) !s.hasOtherMark else s.hasOtherMark && s.lastMark == wanted
        return if (isThere) Step.Nothing else Step.SetMark(wanted)
    }

    /** A base station on the rocket's network, as My Devices last knew it. */
    public sealed interface Base {
        /** It sends its commands without a mark, or nobody has asked it yet. */
        public data object Unmarked : Base
        public data class Marked(val mark: String) : Base

        /** Its code is not on this phone. */
        public data object Stranger : Base
    }

    /**
     * The mark for a rocket on a network with these base stations: theirs.  null
     * leaves the rocket's as it is.
     */
    public fun wantedMark(bases: List<Base>): String? {
        if (Base.Unmarked in bases) return NO_MARK
        val marks = bases.filterIsInstance<Base.Marked>().map { it.mark }.distinct()
        // Two owners on one network: only a rocket without a mark hears both.
        return if (marks.size > 1) NO_MARK else marks.firstOrNull()
    }
}

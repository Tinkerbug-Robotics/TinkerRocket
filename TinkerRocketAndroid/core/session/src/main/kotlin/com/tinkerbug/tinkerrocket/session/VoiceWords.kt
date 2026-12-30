package com.tinkerbug.tinkerrocket.session

/**
 * The words of the callouts and alerts that came with #2157's "Voice and
 * alerts in one pass": liftoff, the radio link, a rocket that turned red on the
 * pad, which rocket is meant, where it landed, and a launch nobody detected.
 *
 * iOS twin: VoiceWords.swift.  Both apps run the cases in
 * tests_cpp/fixtures/app_behavior/voice_alerts.json, words included.
 */
public object VoiceWords {
    public const val LIFTOFF: String = "Liftoff"
    public const val ROCKET_LINK_LOST: String = "Rocket link lost"
    public const val ROCKET_LINK_BACK: String = "Rocket link back"
    public const val LANDED: String = "Landed"
    public const val PREDICTED_LANDING: String = "Predicted landing"
    public const val LAUNCH_NOT_DETECTED: String = "Launch not detected. No deployment."

    /** The voice moved to another rocket. */
    public fun nowCalling(name: String): String = "Now calling $name"

    /**
     * A callout with the rocket it is about in front; [name] is null while only
     * one rocket is shown.
     */
    public fun named(name: String?, callout: String): String =
        if (name.isNullOrEmpty()) callout else "$name. $callout"

    /**
     * A verdict as it is spoken: "Do not fly — CH2 open" is said as
     * "Do not fly. Channel 2 open."
     */
    public fun verdict(headline: String): String {
        val parts = headline.split(" — ")
        if (parts.size < 2) return headline
        val reason = parts.drop(1).joinToString(", ")
            .replace(Regex("""CH(\d)"""), "channel $1")
            .replace(Regex("""(\d) V\b"""), "$1 volts")
        return "${parts[0]}. ${reason.replaceFirstChar { it.uppercaseChar() }}."
    }

    // ── Where it landed ──────────────────────────────────────────────────

    private val POINTS =
        listOf("north", "north-east", "east", "south-east", "south", "south-west", "west", "north-west")

    /** Nearer than this a direction is the position's own noise. */
    public const val NEAR_PAD_M: Double = 20.0

    /** The nearest of eight compass points. */
    public fun point(bearingDeg: Double): String =
        POINTS[Math.round(bearingDeg.mod(360.0) / 45).toInt() % POINTS.size]

    /**
     * "1900 feet north-east of the pad": how far and which way, seen from where
     * the rocket left.  Right beside it, "12 feet from the pad".
     */
    public fun fromPad(distanceM: Double, bearingDeg: Double, system: UnitSystem): String {
        val far = SpokenUnits.distance(distanceM, system)
        return if (distanceM < NEAR_PAD_M) "$far from the pad" else "$far ${point(bearingDeg)} of the pad"
    }

    /**
     * "Landed. 1900 feet north-east of the pad", or the bare word where the pad
     * or the rocket has no position.
     */
    public fun landing(word: String, fromPad: String?): String = if (fromPad == null) "$word." else "$word. $fromPad"

    // ── A launch nobody detected ─────────────────────────────────────────

    public const val LAUNCH_NOT_DETECTED_TITLE: String = "Launch Not Detected"

    /**
     * What the app can see, and what follows from it.  It reads the rocket's
     * height, not its engine: the words say so.
     */
    public fun launchNotDetectedText(name: String): String =
        "$name is in the air, but its flight computer still reads ON PAD. It fires no charge and records nothing" +
            " while it does. Watch for it coming down without a parachute."
}

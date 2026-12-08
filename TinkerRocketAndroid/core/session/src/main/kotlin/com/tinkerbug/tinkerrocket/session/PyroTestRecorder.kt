package com.tinkerbug.tinkerrocket.session

/**
 * The camera a test fire records with (#1673; iOS `SlowMoCameraManager`).
 * The screen supplies one; [PyroTestFire] decides when it runs.
 */
public interface PyroTestRecorder {
    /**
     * Start a clip.  False when there is nothing to record with (no camera,
     * camera access refused, or the camera not ready): the test then runs
     * without video, and [onEnd] never comes.  Otherwise [onEnd] comes once,
     * on any thread, when the clip is saved or lost.
     */
    public fun start(onEnd: (RecordingEnd) -> Unit): Boolean

    /** Stop the clip started last; its [RecordingEnd] follows. */
    public fun stop()
}

/** How a clip ended. */
public sealed interface RecordingEnd {
    /** Saved as [name]. */
    public data class Saved(val name: String) : RecordingEnd

    /** Lost, for [reason]. */
    public data class Failed(val reason: String) : RecordingEnd
}

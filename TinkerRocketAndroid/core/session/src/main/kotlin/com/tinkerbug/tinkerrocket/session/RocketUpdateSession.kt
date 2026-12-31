package com.tinkerbug.tinkerrocket.session

import com.tinkerbug.tinkerrocket.protocol.FcBootStep
import com.tinkerbug.tinkerrocket.protocol.TelemetryData
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.delay
import kotlinx.coroutines.ensureActive
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.launch
import kotlin.coroutines.cancellation.CancellationException

/**
 * Updates a rocket's out computer and flight computer in one run, from one
 * pair of images (docs/plans/rocket-firmware-bundle.md). iOS twin:
 * RocketUpdateSession.swift.
 *
 * Each transfer is an ordinary [OtaSession] run, the fleet's own for this
 * device (AppContainer.otaSessionFor): that session is what the fleet's
 * reboot reconnect keys on (`FleetManager`'s `rebootReconnectExpected`), so
 * an out-computer flash inside a rocket update comes back exactly as a single
 * one does. What this adds is what a person had to know to do it by hand:
 *
 *  - the order ([RocketUpdatePlan.steps]): out computer first on an upgrade,
 *    flight computer first on a downgrade;
 *  - powering the flight computer on, which the out computer's restart turns
 *    off, and waiting until it can take an image;
 *  - waiting for each new image to confirm itself before the next step can
 *    restart it: the out computer confirms at its first telemetry to the
 *    phone, the flight computer after 10 s of flight loop with its link to the
 *    out computer proven (#1123). A flight computer cut off before that boots
 *    its previous image next time. Firmware that reports it ("fc_identity"
 *    "oc_ok" / "fc_ok", Phase 3) is waited for; older firmware gets a fixed
 *    wait;
 *  - holding every settings send while the two disagree ([RocketUpdateStore]
 *    and [ActiveRocketSyncer.settingsHold]);
 *  - checking at the end that both run the versions sent, and putting the
 *    rail back the way it was.
 *
 * Android differences, deliberate:
 *  - No `RocketUpdateLink` protocol. iOS reads the rocket through a protocol
 *    so its flow tests can fake it; here, as in [OtaSession], the flow reads
 *    the [DeviceSession] it re-resolves through [sessionLookup] on every
 *    poll (the session object changes across the out computer's restart),
 *    and the tests fake the rocket under [FakeFirmware].
 *  - No `timeScale`. Every wait is `delay()`-driven off [scope] and counted
 *    in polls, as [OtaSession]'s are, so virtual time drives the tests.
 *  - The control calls ([start], [finish], [cancel], [reset]) belong on the
 *    fleet dispatcher, like every other session-layer mutator: iOS runs them
 *    on the main actor, which its run shares.
 */
public class RocketUpdateSession(
    private val scope: CoroutineScope,
    /** The fleet's OTA session for this device. */
    public val ota: OtaSession,
    private val store: RocketUpdateStore,
    /** Resolves the CURRENT session for this device, or null between reconnects. */
    private val sessionLookup: () -> DeviceSession?,
) {

    public sealed interface Phase {
        public data object Idle : Phase

        /**
         * Sending [computer]'s image: step [step] of [of]. The transfer's own
         * progress is the [OtaSession]'s state.
         */
        public data class Flashing(val computer: RocketComputer, val step: Int, val of: Int) : Phase

        /**
         * Powering the flight computer on, or waiting until it can take an
         * image.
         */
        public data object StartingFlightComputer : Phase

        /** A new image is confirming itself; nothing may restart its computer. */
        public data class Confirming(val computer: RocketComputer) : Phase

        /** Both computers run the versions sent. */
        public data class Done(val target: RocketUpdateTarget) : Phase

        public data class Failed(val reason: String) : Phase
    }

    private val _phase = MutableStateFlow<Phase>(Phase.Idle)
    public val phase: StateFlow<Phase> = _phase.asStateFlow()

    /**
     * Called with the hardware id once a run has finished and the settings
     * hold is lifted, so the settings syncer can send what it held back. On
     * [scope].
     */
    public var onFinished: ((String) -> Unit)? = null

    private var job: Job? = null
    private var runUnit: String? = null

    public val link: DeviceSession? get() = sessionLookup()

    public val isRunning: Boolean get() = isRunning(_phase.value)

    // ── Control ──────────────────────────────────────────────────────────

    /**
     * Start a run. [RocketUpdatePlan.Mode.FULL] flashes both computers and
     * records the run first; [RocketUpdatePlan.Mode.FINISH] continues the run
     * recorded for this rocket with the images kept from it, flashing only
     * what is still owed.
     */
    public fun start(oc: ByteArray, fc: ByteArray, target: RocketUpdateTarget, mode: RocketUpdatePlan.Mode) {
        job?.cancel()
        job = scope.launch { run(oc, fc, target, mode) }
    }

    /** Continue the run this phone recorded for the connected rocket. */
    public fun finish() {
        val unit = link?.identity?.value?.unitId
        val rec = unit?.let { store.record(it) }
        if (unit == null || rec == null) {
            _phase.value = Phase.Failed("There is no unfinished update for this board on this phone.")
            return
        }
        val images = store.images(unit)
        if (images == null) {
            _phase.value = Phase.Failed(
                "The images kept for this update are missing or damaged. " +
                    "Choose the two files again.",
            )
            return
        }
        start(images.oc, images.fc, rec.target, RocketUpdatePlan.Mode.FINISH)
    }

    public fun cancel() {
        job?.cancel()
        job = null
        val st = ota.state.value
        if (st !is OtaSession.State.Idle && !isTerminal(st)) ota.cancel()
        runUnit?.let { store.setRunning(it, false) }
        runUnit = null
        _phase.value = Phase.Failed(
            "Cancelled. The board may now run a mix of old and new firmware: " +
                "finish the update before flying.",
        )
    }

    public fun reset() {
        if (isRunning) return
        _phase.value = Phase.Idle
    }

    /**
     * The user gave up on the run recorded for [unitId]: drop its record and
     * images, which lifts the settings hold, and let the syncer send what it
     * held back, as a finished run does. On [scope].
     */
    public fun discard(unitId: String) {
        if (isRunning || unitId.isEmpty()) return
        store.clear(unitId)
        _phase.value = Phase.Idle
        onFinished?.invoke(unitId)
    }

    // ── Flow ─────────────────────────────────────────────────────────────

    private suspend fun run(oc: ByteArray, fc: ByteArray, target: RocketUpdateTarget, mode: RocketUpdatePlan.Mode) {
        val first = link
        if (first == null || !first.isConnected.value) {
            _phase.value = Phase.Failed("The board is not connected.")
            return
        }
        val unit = first.identity.value.unitId
        if (unit.isEmpty()) {
            _phase.value = Phase.Failed("The board has not reported its hardware ID yet. Try again in a moment.")
            return
        }
        val railWasOn = first.hasReceivedTelemetry.value && first.telemetry.value.pwrPinOn
        val steps = RocketUpdatePlan.steps(
            target = target,
            runningOc = first.identity.value.firmwareVersion,
            runningFc = first.identity.value.fcFirmwareVersion,
            mode = mode,
        )
        if (mode == RocketUpdatePlan.Mode.FULL) {
            if (!store.begin(unit, target, oc, fc)) {
                _phase.value = Phase.Failed("Could not save the update on this phone, so it was not started.")
                return
            }
        }
        runUnit = unit
        store.setRunning(unit, true)

        try {
            for ((i, computer) in steps.withIndex()) {
                if (computer == RocketComputer.FLIGHT_COMPUTER) startFlightComputer()
                _phase.value = Phase.Flashing(computer, step = i + 1, of = steps.size)
                flash(if (computer == RocketComputer.OUT_COMPUTER) oc else fc, computer)
                confirm(computer, target.version(computer))
            }
            // A downgrade ends on the out computer, whose restart turned the
            // flight computer off; its version is unknown until it runs again.
            startFlightComputer()
            check(target)
        } catch (e: CancellationException) {
            throw e   // cancel() has said what happened
        } catch (e: RunError) {
            store.setRunning(unit, false)
            runUnit = null
            _phase.value = Phase.Failed(e.message)
            return
        } catch (e: Exception) {
            store.setRunning(unit, false)
            runUnit = null
            _phase.value = Phase.Failed(e.message ?: e.toString())
            return
        }

        store.clear(unit)
        store.setRunning(unit, false)
        runUnit = null
        // The rocket was left powered down: put it back. Only now, once the
        // flight computer has confirmed its image.
        if (!railWasOn) link?.takeIf { it.isConnected.value }?.sendPowerState(railOn = false)
        _phase.value = Phase.Done(target)
        onFinished?.invoke(unit)
    }

    private class RunError(override val message: String) : Exception(message)

    /** One transfer, through the fleet's OTA session. */
    private suspend fun flash(image: ByteArray, computer: RocketComputer) {
        ota.reset()
        ota.start(image, targetIsFc = computer == RocketComputer.FLIGHT_COMPUTER)
        // OtaSession bounds every one of its own waits; this only follows it.
        while (true) {
            currentCoroutineContext().ensureActive()
            when (val st = ota.state.value) {
                is OtaSession.State.Verified -> return
                is OtaSession.State.RollbackDetected -> throw wentBack(computer, st.version)
                // The image went in whole, but a run has to check versions to
                // go on, and this one cannot.
                is OtaSession.State.VersionNotReported -> throw RunError(
                    "The ${computer.label} took the new image and restarted but has not " +
                        "reported its version, so the update cannot be checked. Make sure " +
                        "the rocket is on, then tap Finish update.",
                )
                is OtaSession.State.Failed -> throw RunError(
                    UpdateFailureText.inBoardUpdate(computer.label, UpdateFailure(st.reason, st.detail)),
                )
                else -> delay(POLL_MS)
            }
        }
    }

    private fun wentBack(computer: RocketComputer, version: String) = RunError(
        "The ${computer.label} went back to $version: it did not " +
            "keep the new image. The board now runs a mix of firmware; finish the update " +
            "or flash the previous pair before flying.",
    )

    /**
     * Wait while a new image confirms itself, so the next step does not
     * restart its computer first.
     */
    private suspend fun confirm(computer: RocketComputer, version: String) {
        _phase.value = Phase.Confirming(computer)
        val oc = computer == RocketComputer.OUT_COMPUTER
        if (oc) {
            // It confirms at its first telemetry to the connected phone.
            waitFor(OUT_COMPUTER_TELEMETRY_MS, "The out computer came back but sent no telemetry.") {
                link?.hasReceivedTelemetry?.value == true
            }
        }
        val fallback = if (oc) OUT_COMPUTER_CONFIRM_MS else FLIGHT_COMPUTER_CONFIRM_MS
        val limit = if (oc) OUT_COMPUTER_CONFIRM_LIMIT_MS else FLIGHT_COMPUTER_CONFIRM_LIMIT_MS
        // The flight computer's "confirmed" counts only after a "not
        // confirmed" seen here: a same-build flash is verified before the
        // flight computer restarts, while the old image's "confirmed" may
        // still be the latest word. The out computer sets it to "not
        // confirmed" at ready_to_boot, and a new image starts that way, so it
        // is always seen. The out computer's restart brings a new session with
        // nothing carried over, so its first answer stands.
        var sawUnconfirmed = oc
        var waited = 0L
        while (true) {
            currentCoroutineContext().ensureActive()
            val id = link?.identity?.value
            val flag = if (oc) id?.ocImageConfirmed else id?.fcImageConfirmed
            val running = (if (oc) id?.firmwareVersion else id?.fcFirmwareVersion).orEmpty()
            if (RocketUpdatePlan.isKnown(running) && running != version) throw wentBack(computer, running)
            if (flag == false) sawUnconfirmed = true
            if (flag == true && sawUnconfirmed) return
            // Firmware that does not say: the fixed wait.
            if (flag == null && waited >= fallback) return
            if (waited >= limit) {
                throw RunError(
                    "The ${computer.label} runs the new firmware but did not " +
                        "confirm it within ${limit / 1000} s, so it goes back to its previous firmware " +
                        "when it restarts. Turn the rocket off and on, then tap Finish update to send " +
                        "it again. If this happens again, the new firmware does not work on this " +
                        "board: flash the previous pair.",
                )
            }
            delay(POLL_MS)
            waited += POLL_MS
        }
    }

    /**
     * Power the flight computer on if it is off, and wait until it can take
     * an image and has reported its version, or has taken updates for
     * [FLIGHT_COMPUTER_VERSION_GRACE_MS] without one.
     *
     * Bench 2026-12-19: a flight computer that ran an image that never reports
     * held a whole-rocket run here for the full 90 s, and the run ended with
     * "did not start … Check the battery", though the flight computer was up.
     * A version is not needed to send an image (OtaSession reads "unknown" as
     * no answer), and check() still compares both versions at the end.
     */
    private suspend fun startFlightComputer() {
        link?.let { if (it.flightComputerServesUpdates && RocketUpdatePlan.isKnown(it.identity.value.fcFirmwareVersion)) return }
        _phase.value = Phase.StartingFlightComputer
        var waited = 0L
        var lastPowerOnAt: Long? = null
        var servingSince: Long? = null
        while (waited < FLIGHT_COMPUTER_START_MS) {
            currentCoroutineContext().ensureActive()
            val l = link
            if (l != null && l.isConnected.value) {
                if (l.flightComputerServesUpdates) {
                    if (RocketUpdatePlan.isKnown(l.identity.value.fcFirmwareVersion)) return
                    val since = servingSince ?: waited
                    servingSince = since
                    if (waited - since >= FLIGHT_COMPUTER_VERSION_GRACE_MS) return
                } else {
                    servingSince = null
                }
                val rail = l.hasReceivedTelemetry.value && l.telemetry.value.pwrPinOn
                val due = lastPowerOnAt?.let { waited - it >= POWER_ON_RETRY_MS } ?: true
                if (!rail && due) {
                    l.sendPowerState(railOn = true)
                    lastPowerOnAt = waited
                }
            }
            delay(POLL_MS)
            waited += POLL_MS
        }
        // Up and taking updates when the window closed, just not yet past the
        // grace: it started, so go on.
        link?.let { if (it.isConnected.value && it.flightComputerServesUpdates) return }
        throw RunError(
            "The flight computer did not start within " +
                "${FLIGHT_COMPUTER_START_MS / 1000} s. Check the battery and try " +
                "Finish update again.",
        )
    }

    /** Both computers on the versions sent. */
    private fun check(target: RocketUpdateTarget) {
        val l = link
        if (l == null || !l.isConnected.value) {
            throw RunError("The board disconnected before both versions could be read.")
        }
        val oc = l.identity.value.firmwareVersion
        val fc = l.identity.value.fcFirmwareVersion
        if (oc != target.ocVersion || fc != target.fcVersion) {
            throw RunError(
                "After the update the out computer reports " +
                    "${oc.ifEmpty { "nothing" }} and the flight " +
                    "computer ${fc.ifEmpty { "nothing" }}, " +
                    "not the versions sent.",
            )
        }
    }

    // ── Waits ────────────────────────────────────────────────────────────

    private suspend fun waitFor(timeoutMs: Long, orFail: String, predicate: () -> Boolean) {
        var waited = 0L
        while (waited < timeoutMs) {
            currentCoroutineContext().ensureActive()
            if (predicate()) return
            delay(POLL_MS)
            waited += POLL_MS
        }
        throw RunError(orFail)
    }

    public companion object {
        /**
         * How long the flight computer gets to report in after a power-on: a
         * healthy boot is about 25 s, the longest normal one about 50 s
         * (fc-rescue-mode.md).
         */
        public const val FLIGHT_COMPUTER_START_MS: Long = 90_000

        /**
         * A flight computer that runs and takes updates but has reported no
         * version for this long has none to report, and the run goes on
         * without one: the image it gets next reports its own.  A normal image
         * reports on its first poll and every 2 s after, so this is margin.
         * One that never does: a bench image with a built-in replay flight
         * built before #2095, which skips every report while its sim runs
         * (bench 2026-12-19).
         */
        public const val FLIGHT_COMPUTER_VERSION_GRACE_MS: Long = 15_000

        /**
         * Firmware that does not say whether its image has confirmed itself:
         * how long a new flight computer image runs before the next step. Its
         * own rule is 10 s of flight loop with the link proven, so this is
         * that plus margin for the link proof.
         */
        public const val FLIGHT_COMPUTER_CONFIRM_MS: Long = 20_000

        /**
         * The same for the out computer, which confirms at its first telemetry
         * to the phone: margin after that telemetry has been seen.
         */
        public const val OUT_COMPUTER_CONFIRM_MS: Long = 5_000

        /**
         * Firmware that says: how long each new image gets to confirm itself
         * before the run stops. About 1 s and 20 s are normal.
         */
        public const val OUT_COMPUTER_CONFIRM_LIMIT_MS: Long = 30_000
        public const val FLIGHT_COMPUTER_CONFIRM_LIMIT_MS: Long = 60_000

        /**
         * How long the out computer gets to send that first telemetry once it
         * is back on the link.
         */
        public const val OUT_COMPUTER_TELEMETRY_MS: Long = 30_000

        /**
         * How often a power-on is repeated while the rail still reads off: a
         * dropped cmd 8 must not cost the whole start window (#159).
         */
        public const val POWER_ON_RETRY_MS: Long = 10_000

        public const val POLL_MS: Long = 50

        /** Whether [phase] is a run still going: not idle, done or failed. */
        public fun isRunning(phase: Phase): Boolean = when (phase) {
            is Phase.Idle, is Phase.Done, is Phase.Failed -> false
            else -> true
        }

        /**
         * The flight computer can take an image now: its flight loop runs, or
         * it waits in rescue mode. During setup_fc() nothing serves the relay.
         * iOS: `BLEDevice.flightComputerServesUpdates`.
         *
         * The rule [settingsAccess] uses for "running": INITIALIZATION is the
         * out computer's zeroed state until the flight loop sends a frame,
         * and a boot step rides only the boot window.
         */
        public fun servesUpdates(hasReceivedTelemetry: Boolean, t: TelemetryData): Boolean {
            if (!hasReceivedTelemetry || !t.pwrPinOn) return false
            if (t.fcBootStepRaw == FcBootStep.RESCUE.raw) return true
            return t.state != "INITIALIZATION" && t.fcBootStepRaw == null
        }

        private fun isTerminal(st: OtaSession.State): Boolean =
            st is OtaSession.State.Verified ||
                st is OtaSession.State.RollbackDetected ||
                st is OtaSession.State.VersionNotReported ||
                st is OtaSession.State.Failed
    }
}

/**
 * The flight computer behind this link can take an image now
 * ([RocketUpdateSession.servesUpdates]).
 */
public val DeviceSession.flightComputerServesUpdates: Boolean
    get() = RocketUpdateSession.servesUpdates(hasReceivedTelemetry.value, telemetry.value)

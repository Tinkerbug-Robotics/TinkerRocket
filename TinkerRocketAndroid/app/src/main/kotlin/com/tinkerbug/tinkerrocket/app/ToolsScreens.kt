package com.tinkerbug.tinkerrocket.app

import android.content.Context
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Slider
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.LoraApplyRefusal
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.ScanChannelPick
import com.tinkerbug.tinkerrocket.session.ScanStart
import com.tinkerbug.tinkerrocket.session.SimBanner
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import kotlinx.coroutines.launch
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import java.util.Locale

/**
 * Phase 7 utility tools — ports of iOS ServoTestView, SimulationView, and
 * FrequencyScanView, reached from the Dashboard's Tools card.
 */

// ── Servo Test ──────────────────────────────────────────────────────────

/**
 * Manual servo test (cmd 24/25).  Sliders span the fin calibration of the
 * board's rocket so the test can command the full mechanical travel —
 * per-rocket, not a fixed ±20.  Until those settings are known to be the
 * board's the fin limits are not either: the sliders stay disabled and nothing
 * is sent.  The same while the board reads no commands
 * ([DeviceSession.servoTestHold]).  On leave, cmd 25 returns servos to
 * midpoints (the iOS onDisappear discipline).
 */
@Composable
fun ServoTestScreen(
    session: DeviceSession,
    syncer: ActiveRocketSyncer,
    store: RocketProfileStore,
    onBack: () -> Unit,
    /** My Devices, for the name of the board that is synced instead of this one. */
    knownDevices: KnownDeviceStore? = null,
) {
    val profiles by store.profiles.collectAsState()
    val rocketId = rememberMatchedRocketId(syncer, session)
    val settings = profiles.firstOrNull { it.id == rocketId }
    val hold by session.servoTestHold.collectAsState()
    val ready = settings != null && hold == null
    val lo = min(settings?.finMinDeg ?: -20f, settings?.finMaxDeg ?: 20f).toDouble()
    val hi = max(settings?.finMinDeg ?: -20f, settings?.finMaxDeg ?: 20f).toDouble()
    val range = if (lo < hi) lo..hi else -20.0..20.0

    var angles by remember { mutableStateOf(listOf(0.0, 0.0, 0.0, 0.0)) }

    fun send() = session.sendServoTest(angles)

    LaunchedEffect(ready) { if (ready) send() } // the zeros first; after a wait, what the sliders show
    // Keyed on session, not Unit, so the hook re-arms if the session identity
    // changes underneath the screen (OfflineMapsScreen keys the same way).
    // No state gate: SERVO_TEST_STOP has no state or session precondition in
    // firmware -- it clears the flag and, while a test runs or on the pad,
    // stows and arms the pad wake (#1770) -- so sending it when nothing is
    // running is harmless.
    DisposableEffect(session) {
        onDispose { session.sendServoTestStop() }
    }
    // Without this, the system back gesture fell through to the Activity
    // default and finished the app, racing the teardown above against process
    // death -- with the FC left in servo_test_active, its state machine and
    // pyro servicing suspended, and no UI anywhere to stop it.  Routing back
    // through onBack disposes this screen while the app stays alive, so the
    // stop is an ordinary write on a live link.
    BackHandler(onBack = onBack)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text("Servo Test", style = MaterialTheme.typography.titleLarge)
        }
        val reason = hold
        if (settings == null) {
            SyncStateLine(rememberSyncState(syncer, session, knownDevices))
        } else if (reason != null) {
            Text(
                reason,
                style = MaterialTheme.typography.bodySmall,
                color = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn,
            )
        }
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                for (i in 0 until 4) {
                    Row(
                        Modifier.fillMaxWidth(),
                        horizontalArrangement = Arrangement.SpaceBetween,
                    ) {
                        Text("Servo ${i + 1}", style = MaterialTheme.typography.titleSmall)
                        Text(
                            String.format(Locale.ROOT, "%.1f°", angles[i]),
                            fontFamily = FontFamily.Monospace,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                    }
                    Slider(
                        value = angles[i].toFloat(),
                        onValueChange = { v ->
                            // 0.5° steps like iOS.
                            val stepped = (v * 2).toInt() / 2.0
                            if (stepped != angles[i]) {
                                angles = angles.toMutableList().also { it[i] = stepped }
                                send()
                            }
                        },
                        valueRange = range.start.toFloat()..range.endInclusive.toFloat(),
                        enabled = ready,
                    )
                }
            }
        }
        Button(
            onClick = {
                angles = listOf(0.0, 0.0, 0.0, 0.0)
                send()
            },
            enabled = ready,
            modifier = Modifier.fillMaxWidth(),
        ) { Text("Center All") }
        // Below the sliders: they don't jump when it goes with their next step.
        val refusal by session.startRefusal.collectAsState()
        StartRefusedCaption(refusal?.takeIf { it.test == StartRefusal.Test.SERVO_TEST })
        if (settings != null) {
            Text(
                String.format(
                    Locale.ROOT,
                    "Range ±%.0f°–%.0f° from the rocket's fin calibration. Servos return to midpoints when you leave.",
                    abs(range.start), abs(range.endInclusive),
                ),
                style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

// ── Simulation ──────────────────────────────────────────────────────────

/**
 * ESP32 flight-simulator config (cmd 5 + 6).  Wire mass is GRAMS — the OC
 * relay divides by 1000 into SimConfigData.mass_kg (firmware-internal kg;
 * do not "fix" this to pack kg — #592).
 */
@Composable
fun SimulationScreen(session: DeviceSession, onBack: () -> Unit) {
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences("simulation", Context.MODE_PRIVATE) }
    val connected by session.isConnected.collectAsState()
    // #1050: a simulated flight actively drives the fins and resets the flight
    // state to READY, discarding the real one and clearing the post-flight
    // lockout. The firmware refuses it in the lockout states (#1153 item 3),
    // but LANDED is deliberately allowed there — "a deliberate sim start/stop
    // re-arms" (#317) — so the on-pad requirement belongs here, exactly as it
    // already does for the servo test on the dashboard. Without it the
    // operator can walk up to a rocket that has just landed, tap Launch, and
    // have it throw away the flight it just made.
    val telemetry by session.telemetry.collectAsState()
    val simLaunched by session.simLaunched.collectAsState()
    val onPad = telemetry.state == "READY" || telemetry.state == "PRELAUNCH"
    val scope = rememberCoroutineScope()

    var massGrams by remember { mutableStateOf(prefs.getString("massGrams", "500")!!) }
    var thrustN by remember { mutableStateOf(prefs.getString("thrustNewtons", "40")!!) }
    var burnS by remember { mutableStateOf(prefs.getString("burnTimeSeconds", "1.5")!!) }
    var descentMps by remember { mutableStateOf(prefs.getString("descentRateMps", "5.0")!!) }
    // #1073: honour the app-wide unit setting like iOS SimulationView. The
    // stored value stays canonical m/s (it goes on the wire, Commands.kt:54-61);
    // descentDisplay is what the user edits, in the display unit. Re-synced when
    // the unit system changes, mirroring iOS syncDescentRateText/commitDescentRate.
    val units = com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem.current
    var descentDisplay by remember {
        mutableStateOf(
            (descentMps.toDoubleOrNull()?.let { UnitFormatter.speedValue(it, units) }
                ?: 5.0).let { if (it == it.toLong().toDouble()) it.toLong().toString()
                              else String.format(java.util.Locale.ROOT, "%.2f", it) }
        )
    }
    LaunchedEffect(units) {
        descentMps.toDoubleOrNull()?.let { mps ->
            val d = UnitFormatter.speedValue(mps, units)
            descentDisplay = if (d == d.toLong().toDouble()) d.toLong().toString()
                             else String.format(java.util.Locale.ROOT, "%.2f", d)
        }
    }
    var launching by remember { mutableStateOf(false) }
    var confirmLaunch by remember { mutableStateOf(false) }
    val vibrate = rememberHaptics()

    fun persist() {
        prefs.edit()
            .putString("massGrams", massGrams).putString("thrustNewtons", thrustN)
            .putString("burnTimeSeconds", burnS).putString("descentRateMps", descentMps)
            .apply()
    }

    val inputsValid = listOf(massGrams, thrustN, burnS, descentMps)
        .all { (it.toFloatOrNull() ?: 0f) > 0f }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text("Simulation", style = MaterialTheme.typography.titleLarge)
        }
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Rocket Parameters", style = MaterialTheme.typography.titleMedium)
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    SimField("Mass g", massGrams, Modifier.weight(1f)) { massGrams = it; persist() }
                    SimField("Thrust N", thrustN, Modifier.weight(1f)) { thrustN = it; persist() }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    SimField("Burn s", burnS, Modifier.weight(1f)) { burnS = it; persist() }
                    SimField("Descent ${UnitFormatter.speedUnit(units)}", descentDisplay, Modifier.weight(1f)) {
                        descentDisplay = it
                        it.toDoubleOrNull()?.let { d ->
                            descentMps = UnitFormatter.speedToMps(d, units).toString()
                            persist()
                        }
                    }
                }
            }
        }
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(4.dp)) {
                Text("Estimated Performance", style = MaterialTheme.typography.titleMedium)
                val est = estimateSim(
                    massGrams.toFloatOrNull(), thrustN.toFloatOrNull(),
                    burnS.toFloatOrNull(), descentMps.toFloatOrNull(),
                )
                EstRow("Burnout Speed", est?.let { UnitFormatter.speed(it.maxSpeed.toDouble(), units, decimals = 0) } ?: "—")
                EstRow("Max Altitude", est?.let { UnitFormatter.altitude(it.maxAlt.toDouble(), units) } ?: "—")
                EstRow("Flight Duration", est?.let { String.format(Locale.ROOT, "%.0f s", it.totalTime) } ?: "—")
            }
        }
        if (confirmLaunch) {
            // Same informational confirm as iOS (design language): sim pyros
            // DRY-FIRE as of the 2026-07-30 firmware — sequence and report,
            // never energize.
            androidx.compose.material3.AlertDialog(
                onDismissRequest = { confirmLaunch = false },
                title = { Text("Simulated flight") },
                text = {
                    Text("The rocket flies on synthetic sensors. Pyro channels don't fire. ${SimBanner.BEFORE_START}")
                },
                confirmButton = {
                    TextButton(onClick = {
                        vibrate(HapticTap.SIM_LAUNCH)
                        confirmLaunch = false
                        launching = true
                        scope.launch {
                            session.sendTimeSync()
                            // #1089 item 3: the session addresses the config and
                            // the start to the focused rocket on a base-station
                            // link (cmd-50 relay), the form the stop and iOS use;
                            // this screen no longer picks a wire form. The extra
                            // second on a BS link is the config's LoRa uplink.
                            session.startSimulation(
                                Commands.simConfig(
                                    massGrams = massGrams.toFloat(),
                                    thrustN = thrustN.toFloat(),
                                    burnTimeS = burnS.toFloat(),
                                    descentRateMps = descentMps.toFloat(),
                                ),
                                gapMs = if (session.isBaseStation) 1000L else 300L,
                            ).join()
                            launching = false
                            onBack()
                        }
                    }) { Text("Launch") }
                },
                dismissButton = {
                    TextButton(onClick = { confirmLaunch = false }) { Text("Cancel") }
                },
            )
        }
        Button(
            enabled = connected && inputsValid && !launching && onPad && !simLaunched,
            onClick = {
                persist()
                confirmLaunch = true
            },
            modifier = Modifier.fillMaxWidth(),
        ) { Text(if (launching) "Launching…" else "🔥 Launch Simulation") }
        if (!connected) {
            Text("Not connected to a board", color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall)
        } else if (!inputsValid) {
            Text("All fields must be positive numbers", color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall)
        } else if (simLaunched) {
            Text(
                "A simulated flight is already running. Stop it first.",
                color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall,
            )
        } else if (!onPad) {
            Text(
                simNeedsPad(rememberFeatures(session).finControl),
                color = MaterialTheme.colorScheme.error, style = MaterialTheme.typography.bodySmall,
            )
        }
        Text(
            "Runs a 1D flight model on the rocket with synthetic sensor data. " +
                "Voice, LoRa, and logging all work. Pyro channels don't fire. ${SimBanner.BEFORE_START}",
            style = MaterialTheme.typography.bodySmall,
            color = MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
}

/** [steers]: the board has fins to move (`AppFeatures.finControl`). */
internal fun simNeedsPad(steers: Boolean): String =
    "The rocket must be ON PAD: a simulation ${if (steers) "moves the fins and " else ""}resets the flight."

@Composable
private fun SimField(label: String, value: String, modifier: Modifier = Modifier, onChange: (String) -> Unit) {
    OutlinedTextField(
        value = value, onValueChange = onChange, label = { Text(label) },
        singleLine = true, modifier = modifier,
    )
}

@Composable
private fun EstRow(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
        Text(label, color = MaterialTheme.colorScheme.onSurfaceVariant)
        Text(value, fontFamily = FontFamily.Monospace)
    }
}

private class SimEstimate(val maxSpeed: Float, val maxAlt: Float, val totalTime: Float)

/** iOS estimatedPerformance verbatim: Euler at 10 ms, cd 0.5, 50 mm body. */
private fun estimateSim(massG: Float?, thrustN: Float?, burnS: Float?, descentR: Float?): SimEstimate? {
    if (massG == null || massG <= 0 || thrustN == null || thrustN <= 0 ||
        burnS == null || burnS <= 0 || descentR == null || descentR <= 0
    ) {
        return null
    }
    val massKg = massG / 1000f
    val g = 9.80665f
    val cd = 0.5f
    val area = 0.0019635f
    fun rho(alt: Float): Float {
        val x = 1.0f - 2.2558e-5f * alt
        return if (x > 0) 1.225f * x.pow(4.2559f) else 0f
    }

    var alt = 0f
    var vel = 0f
    var maxSpeed = 0f
    var time = 0f
    val dt = 0.01f
    while (time < burnS) {
        val dragA = 0.5f * cd * area * rho(alt) * vel * vel / massKg
        val accel = (thrustN / massKg) - g - (if (vel > 0) dragA else -dragA)
        vel += accel * dt
        alt += vel * dt
        if (alt < 0) alt = 0f
        if (vel > maxSpeed) maxSpeed = vel
        time += dt
    }
    while (vel > 0 && time < 300) {
        val dragA = 0.5f * cd * area * rho(alt) * vel * vel / massKg
        vel += (-g - dragA) * dt
        alt += vel * dt
        time += dt
    }
    return SimEstimate(maxSpeed, alt, time + alt / descentR)
}

// ── Frequency Scan ──────────────────────────────────────────────────────

/**
 * Pre-launch RF collision avoidance (cmd 60, BS only): sweep the ISM band and
 * plot RSSI-per-channel as noise margin. iOS twin: `FrequencyScanView`.
 *
 * On a Fixed Channel link (`hopdis` = 1 on the base station and the Beetle;
 * hopping is the default since 2026-12-10) the user then picks a channel: the
 * quietest is preselected and marked Recommended, and a tap on a bar or the
 * Channel list picks another.
 * Apply sends one transactional cmd 10 to the base station through
 * [DeviceSession.autoApplyFrequency], gated by the same refusals as iOS. What
 * may be picked lives in [ScanChannelPick].
 *
 * In hopping mode (#150) the scan's product is the channel mask the BS pushes
 * automatically; there is no single frequency to move to, so no pick and no
 * Apply.
 */
@Composable
fun FreqScanScreen(session: DeviceSession, onBack: () -> Unit) {
    val context = LocalContext.current
    val prefs = remember { context.getSharedPreferences("freqscan", Context.MODE_PRIVATE) }
    val samples by session.scanSamples.collectAsState()
    val scanning by session.isScanning.collectAsState()
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()

    var startMHz by remember { mutableStateOf(prefs.getString("startMHz", "902.0")!!) }
    var stopMHz by remember { mutableStateOf(prefs.getString("stopMHz", "928.0")!!) }
    var stepKHz by remember { mutableStateOf(prefs.getString("stepKHz", "500")!!) }
    var dwellMs by remember { mutableStateOf(prefs.getString("dwellMs", "30")!!) }

    // The channel the user picked from this scan; null means the recommended
    // one. Keyed on the samples so every new scan shows its own recommendation.
    var pickMHz by remember(samples) { mutableStateOf<Float?>(null) }
    // The frequency the confirm is open for (null = closed), so the dialog
    // text and the command sent cannot disagree.
    var confirmMHz by remember { mutableStateOf<Float?>(null) }
    // What became of the last change: the base station's readback says.
    val move by session.frequencyMove.collectAsState()

    // Recomputed whenever an input to the decision changes; the roster and
    // readback arrive at ~1 Hz on a live link, which keeps the beacon age
    // fresh (the same arrangement as Settings' LoraSections).
    val refusal = remember(config, connected, rockets) { session.loraApplyRefusal() }
    // #2157, GAP-U18: the base station hears no rocket while it scans, and
    // refuses a scan during a flight itself. Asked again with every frame of a
    // heard rocket, as the refusal above.
    val startRefusal = remember(connected, rockets) {
        ScanStart.refusal(isConnected = connected, heardInFlight = session.hearsRocketInFlight())
    }
    // The base station refused the last scan, or nothing came back.
    val scanProblem by session.scanProblem.collectAsState()

    fun persist() {
        prefs.edit()
            .putString("startMHz", startMHz).putString("stopMHz", stopMHz)
            .putString("stepKHz", stepKHz).putString("dwellMs", dwellMs)
            .apply()
    }

    val start = startMHz.toDoubleOrNull() ?: 0.0
    val stop = stopMHz.toDoubleOrNull() ?: 0.0
    val step = stepKHz.toDoubleOrNull() ?: 0.0
    val dwell = dwellMs.toDoubleOrNull() ?: 0.0
    val channels = if (step > 0 && stop > start) ((stop - start) * 1000.0 / step).toInt() + 1 else 0
    val paramsValid = stop > start && step > 0 && dwell > 0 && channels in 1..128
    val durationMs = channels * (dwell + 2.0)

    // #150: hopping is readback truth; null (no readback) is not hopping.
    val hopping = config?.loraHopDisabled == false
    val bw = config?.loraBwKHz
    // The base station's LoRa region ("lrg"); 0 = none or firmware from before
    // regions, which keeps the 902–928 MHz rule.
    val region = config?.loraRegion ?: 0
    val offer = if (!hopping && bw != null) ScanChannelPick.choices(samples, bw, region) else emptyList()
    val recommended = if (!hopping && bw != null) ScanChannelPick.recommended(samples, bw, region) else null
    val picked = if (!hopping && bw != null) ScanChannelPick.resolve(pickMHz, samples, bw, region) else null
    fun isCurrent(s: FrequencyScanSample) = ScanChannelPick.sameChannel(s.freqMhz, config?.loraFreqMHz)

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Dashboard") }
            Text("Frequency Scan", style = MaterialTheme.typography.titleLarge)
        }

        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Text("Scan Range", style = MaterialTheme.typography.titleMedium)
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    SimField("Start MHz", startMHz, Modifier.weight(1f)) { startMHz = it; persist() }
                    SimField("Stop MHz", stopMHz, Modifier.weight(1f)) { stopMHz = it; persist() }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    SimField("Step kHz", stepKHz, Modifier.weight(1f)) { stepKHz = it; persist() }
                    SimField("Dwell ms", dwellMs, Modifier.weight(1f)) { dwellMs = it; persist() }
                }
                EstRow("Channels", if (channels in 1..128) "$channels" else "$channels (max 128)")
                EstRow(
                    "Est. Duration",
                    if (durationMs < 1000) String.format(Locale.ROOT, "%.0f ms", durationMs) else String.format(Locale.ROOT, "%.1f s", durationMs / 1000),
                )
            }
        }

        Button(
            enabled = !scanning && paramsValid && startRefusal == null,
            onClick = {
                session.startFrequencyScan(
                    startMHz = start.toFloat(), stopMHz = stop.toFloat(),
                    // #1054: both are u16 on the wire; clamp here so the frame
                    // carries what the field shows (the firmware clamps dwell
                    // again on arrival, but 70000 ms must not become 4464).
                    stepKHz = step.toInt().coerceIn(0, 65535),
                    dwellMs = dwell.toInt().coerceIn(0, 65535),
                )
            },
            modifier = Modifier.fillMaxWidth(),
        ) {
            if (scanning) {
                CircularProgressIndicator(Modifier.height(18.dp))
                Text("  Scanning…")
            } else {
                Text("Start Scan")
            }
        }
        // Off, gray, with the reason under it.
        startRefusal?.let {
            Text(it.message, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
        }
        scanProblem?.let {
            Text(it, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)
        }
        ScanCaption(ScanStart.DEAF_NOTE)

        if (samples.isNotEmpty()) {
            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("Result", style = MaterialTheme.typography.titleMedium)
                    ScanChart(
                        samples = samples,
                        picked = picked,
                        pickable = if (picked != null) offer.map { it.freqMhz }.toSet() else null,
                        onTapMHz = if (offer.isNotEmpty()) { mhz ->
                            ScanChannelPick.nearest(mhz, offer)?.let { pickMHz = it.freqMhz }
                        } else null,
                    )

                    val quiet = samples.minByOrNull { it.rssiDbm }
                    if (quiet != null) {
                        EstRow(
                            "Quietest channel",
                            String.format(
                                Locale.ROOT, "%.2f MHz · %d dB",
                                quiet.freqMhz, ScanChannelPick.marginDb(quiet.rssiDbm),
                            ),
                        )
                        val noisy = samples.count {
                            ScanChannelPick.marginDb(it.rssiDbm) < ScanChannelPick.QUIET_MARGIN_DB
                        }
                        EstRow("Below ${ScanChannelPick.QUIET_MARGIN_DB} dB margin", "$noisy of ${samples.size}")
                    }
                }
            }

            Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text("Change Channel", style = MaterialTheme.typography.titleMedium)
                    when {
                        // #150: no single frequency to move to mid-hop — the
                        // mask is the product and the BS already pushed it
                        // (cmd 15). The firmware refuses cmd 10 while hopping.
                        hopping -> ScanCaption(
                            "Hopping: noisy channels from this scan are now skipped automatically. " +
                                "No frequency change needed.",
                        )
                        // No bandwidth means no readback (or no base station):
                        // the refusal names which.
                        bw == null -> ScanCaption(
                            (refusal ?: LoraApplyRefusal.CONFIG_MISSING).message, warn = true,
                        )
                        picked == null -> {
                            ScanCaption(ScanChannelPick.noChoice(region), warn = true)
                            ScanCaption(ScanChannelPick.bandNote(bw, region))
                        }
                        else -> {
                            ChannelPicker(
                                offer = offer,
                                picked = picked,
                                recommended = recommended,
                                isCurrent = ::isCurrent,
                                onPick = { pickMHz = it },
                            )
                            Button(
                                onClick = { confirmMHz = picked.freqMhz },
                                enabled = refusal == null && !isCurrent(picked) && move?.failed != false,
                                modifier = Modifier.fillMaxWidth(),
                            ) { Text(ScanChannelPick.applyLabel(picked.freqMhz)) }
                            val change = move
                            when {
                                change?.failed == false -> ScanCaption(change.text(null))
                                refusal != null -> ScanCaption(refusal.message, warn = true)
                                change != null -> ScanCaption(change.text(config?.loraFreqMHz), warn = true)
                                isCurrent(picked) -> ScanCaption(ScanChannelPick.ALREADY_ON_CHANNEL)
                                else -> ScanCaption(ScanChannelPick.APPLY_HELP)
                            }
                            ScanCaption(ScanChannelPick.bandNote(bw, region))
                        }
                    }
                }
            }
        }
    }

    confirmMHz?.let { f ->
        AlertDialog(
            onDismissRequest = { confirmMHz = null },
            title = { Text(ScanChannelPick.CONFIRM_TITLE) },
            text = { Text(ScanChannelPick.confirmMessage(f)) },
            confirmButton = {
                TextButton(onClick = {
                    confirmMHz = null
                    session.autoApplyFrequency(f)
                }) { Text("Apply", color = MaterialTheme.colorScheme.error) }
            },
            dismissButton = {
                TextButton(onClick = { confirmMHz = null }) { Text("Cancel") }
            },
        )
    }
}

@Composable
private fun ScanCaption(text: String, warn: Boolean = false) {
    Text(
        text,
        style = MaterialTheme.typography.bodySmall,
        color = if (warn) com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors.statusWarn
        else MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

/**
 * The scanned channels on offer, each with its noise margin, the recommended
 * one and the current one marked. iOS shows the same rows in a list picker.
 */
@Composable
private fun ChannelPicker(
    offer: List<FrequencyScanSample>,
    picked: FrequencyScanSample,
    recommended: FrequencyScanSample?,
    isCurrent: (FrequencyScanSample) -> Boolean,
    onPick: (Float) -> Unit,
) {
    var open by remember { mutableStateOf(false) }
    fun row(s: FrequencyScanSample) = ScanChannelPick.rowText(
        s.freqMhz, s.rssiDbm, isRecommended = s == recommended, isCurrent = isCurrent(s),
    )
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text("Channel")
        Box {
            OutlinedButton(onClick = { open = true }) {
                Text(row(picked), fontFamily = FontFamily.Monospace)
                Text("  ▾")
            }
            DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                offer.forEach { s ->
                    DropdownMenuItem(
                        text = {
                            Text(
                                (if (s == picked) "✓ " else "   ") + row(s),
                                fontFamily = FontFamily.Monospace,
                            )
                        },
                        onClick = {
                            onPick(s.freqMhz)
                            open = false
                        },
                    )
                }
            }
        }
    }
}

/**
 * Noise-margin bar chart: green = comfortable (≥70 dB), orange = noisy. When a
 * channel can be picked, the picked bar is drawn in the accent colour, bars
 * that cannot be picked (bandwidth would leave 902–928 MHz) are greyed, and a
 * tap picks the nearest channel on offer — bars are 6 dp wide, so a direct hit
 * is not required.
 */
@Composable
private fun ScanChart(
    samples: List<FrequencyScanSample>,
    picked: FrequencyScanSample?,
    pickable: Set<Float>?,
    onTapMHz: ((Double) -> Unit)?,
) {
    val tr = com.tinkerbug.tinkerrocket.app.theme.TrTheme.colors
    val textMeasurer = rememberTextMeasurer()
    val labelColor = MaterialTheme.colorScheme.onSurfaceVariant
    val greyed = labelColor.copy(alpha = 0.35f)
    if (samples.isEmpty()) return
    val freqLo = samples.minOf { it.freqMhz.toDouble() }
    val freqHi = samples.maxOf { it.freqMhz.toDouble() }
    val pad = if (samples.size > 1) (freqHi - freqLo) / (samples.size - 1) * 0.5 else 0.5
    val lo = freqLo - pad
    val hi = freqHi + pad
    val span = hi - lo
    val tap = if (onTapMHz != null) {
        Modifier.pointerInput(lo, hi, onTapMHz) {
            detectTapGestures { pos -> onTapMHz(lo + pos.x / size.width * span) }
        }
    } else {
        Modifier
    }
    Canvas(Modifier.fillMaxWidth().height(220.dp).then(tap)) {
        val bottomPad = 18.dp.toPx()
        val plotH = size.height - bottomPad
        val barW = 6.dp.toPx()

        for (s in samples) {
            val freq = s.freqMhz.toDouble()
            val margin = ScanChannelPick.marginDb(s.rssiDbm)
            val x = ((freq - lo) / span * size.width).toFloat()
            val h = (margin.coerceIn(0, 100) / 100f) * plotH
            val color = when {
                picked != null && s == picked -> tr.accent
                pickable != null && s.freqMhz !in pickable -> greyed
                margin >= ScanChannelPick.QUIET_MARGIN_DB -> tr.statusOk
                else -> tr.statusWarn
            }
            drawRect(
                color = color,
                topLeft = Offset(x - barW / 2, plotH - h),
                size = Size(barW, h),
            )
        }
        val style = TextStyle(fontSize = 9.sp, color = labelColor)
        for (i in 0..4) {
            val f = lo + span * i / 4
            val label = textMeasurer.measure(String.format(Locale.ROOT, "%.0f", f), style)
            drawText(
                label,
                topLeft = Offset(
                    (((f - lo) / span * size.width).toFloat() - label.size.width / 2)
                        .coerceIn(0f, size.width - label.size.width),
                    plotH + 2.dp.toPx(),
                ),
            )
        }
    }
}

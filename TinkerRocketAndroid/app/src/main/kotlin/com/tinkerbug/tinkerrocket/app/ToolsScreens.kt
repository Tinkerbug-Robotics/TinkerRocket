package com.tinkerbug.tinkerrocket.app

import android.content.Context
import androidx.activity.compose.BackHandler
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.MaterialTheme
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
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.protocol.Commands
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.KnownDeviceStore
import com.tinkerbug.tinkerrocket.session.RocketProfileStore
import com.tinkerbug.tinkerrocket.session.StartRefusal
import com.tinkerbug.tinkerrocket.session.SimBanner
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import kotlinx.coroutines.launch
import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.pow
import java.util.Locale

/**
 * Phase 7 utility tools — ports of iOS ServoTestView and SimulationView,
 * reached from the Dashboard's Tools card.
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

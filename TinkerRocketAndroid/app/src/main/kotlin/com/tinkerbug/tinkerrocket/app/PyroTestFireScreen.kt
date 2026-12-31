package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.content.pm.PackageManager
import android.hardware.display.DisplayManager
import android.os.Handler
import android.os.Looper
import androidx.activity.compose.BackHandler
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.camera.view.PreviewView
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.ColumnScope
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.Close
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.Icon
import androidx.compose.material3.IconButton
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableLongStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalView
import androidx.compose.ui.platform.LocalWindowInfo
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.Dp
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.tinkerbug.tinkerrocket.app.theme.TrPyroContinuityBadge
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.PyroContinuity
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.HapticTap
import com.tinkerbug.tinkerrocket.session.PyroDirectResult
import com.tinkerbug.tinkerrocket.session.PyroTestBlock
import com.tinkerbug.tinkerrocket.session.PyroTestFire
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Phase
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Verdict
import com.tinkerbug.tinkerrocket.session.PyroTestFire.Video
import com.tinkerbug.tinkerrocket.session.PyroTestTarget
import com.tinkerbug.tinkerrocket.session.PyroTestText
import com.tinkerbug.tinkerrocket.session.pyroTestBlockFlow
import kotlinx.coroutines.delay

/**
 * Test-fire one pyro channel (#1650; iOS `PyroTestView`, with its video
 * from #1673).  A direct link fires over Bluetooth; a base-station link
 * fires the followed rocket over LoRa, from a distance, and tests
 * continuity again afterwards for the stand-back verdict.
 *
 * The flow and every guard live in [PyroTestFire]; this draws it, with the
 * back camera's preview behind it and the clip from T-5 to T+5
 * ([CameraXPyroRecorder]).  Camera access is asked for when the screen
 * opens; without it the test runs with no video.  Leaving the screen
 * (close, back, or the top bar) stops the countdown, the clip, and any
 * logging the test started.  Anything over it stops the countdown, too.
 * A turned phone does neither: the screen stays, laid out anew
 * ([PyroTestLayout]).
 */
@Composable
internal fun PyroTestFireScreen(session: DeviceSession, target: PyroTestTarget, onClose: () -> Unit) {
    val channel = target.channel
    val tr = TrTheme.colors
    val scope = rememberCoroutineScope()
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current
    val camera = remember(session, channel) { CameraXPyroRecorder(context.applicationContext, channel) }
    val test = remember(session, target) { PyroTestFire(session, target, scope, camera) }
    LaunchedEffect(test) { test.open() }
    // The test stops its clip first, then the camera goes.
    DisposableEffect(test) {
        onDispose {
            test.close()
            camera.unbind()
        }
    }
    BackHandler { onClose() }
    // The lock screen, a call and another app pause the activity.  The
    // notification shade does not, it only takes the window's focus.
    DisposableEffect(lifecycleOwner, test) {
        val observer = LifecycleEventObserver { _, event -> if (event == Lifecycle.Event.ON_PAUSE) test.covered() }
        lifecycleOwner.lifecycle.addObserver(observer)
        onDispose { lifecycleOwner.lifecycle.removeObserver(observer) }
    }
    val inFront = LocalWindowInfo.current.isWindowFocused
    LaunchedEffect(inFront, test) { if (!inFront) test.covered() }
    // The clip is written the way up that the picture is on the screen.  The
    // camera asks that once, as it is bound, and a turned phone no longer
    // binds it anew.  A display listener, as turning the phone right over
    // changes nothing else.
    val view = LocalView.current
    DisposableEffect(camera, view) {
        val displays = context.getSystemService(DisplayManager::class.java)
        fun tell() {
            view.display?.rotation?.let(camera::pictureIs)
        }
        val listener = object : DisplayManager.DisplayListener {
            override fun onDisplayAdded(displayId: Int) = Unit
            override fun onDisplayRemoved(displayId: Int) = Unit
            override fun onDisplayChanged(displayId: Int) = tell()
        }
        tell()
        displays.registerDisplayListener(listener, Handler(Looper.getMainLooper()))
        onDispose { displays.unregisterDisplayListener(listener) }
    }

    var cameraAllowed by remember {
        mutableStateOf(
            ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                PackageManager.PERMISSION_GRANTED,
        )
    }
    var cameraAnswered by remember { mutableStateOf(cameraAllowed) }
    val askCamera = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) {
        cameraAllowed = it
        cameraAnswered = true
    }
    LaunchedEffect(Unit) { if (!cameraAllowed) askCamera.launch(Manifest.permission.CAMERA) }
    var previewView by remember { mutableStateOf<PreviewView?>(null) }
    var cameraMode by remember { mutableStateOf<CameraXPyroRecorder.Mode?>(null) }
    var cameraFailed by remember { mutableStateOf(false) }
    LaunchedEffect(camera, cameraAllowed, previewView) {
        val view = previewView
        if (cameraAllowed && view != null) {
            camera.onBound = { mode ->
                cameraMode = mode
                cameraFailed = mode == null
            }
            camera.bind(lifecycleOwner, view)
        }
    }
    val cameraNote = when {
        !cameraAnswered -> null
        !cameraAllowed -> "No camera access — this test runs without video"
        cameraFailed -> "Camera unavailable — this test runs without video"
        else -> cameraMode?.let { if (it.slowMotion) "Video: ${it.fps} fps slow motion" else "Video: ${it.fps} fps" }
    }

    // Read here, where the verdict and the result are worked out: both go by
    // the run's state as well as by the readings, and where it is only drawn
    // ([PyroTestLayout]) a new state would leave them as they were.
    val state = test.state.collectAsState().value
    val connected by session.isConnected.collectAsState()
    val telemetry by session.telemetry.collectAsState()
    val continuity by remember(session, channel) { session.pyroContinuityFlow(channel) }
        .collectAsState(initial = PyroContinuity.NO_DATA)
    val pendingUntil by session.contTestPendingUntil.collectAsState()
    // TESTING ends on a clock edge, not a state change: tick while a window is open.
    var nowMs by remember { mutableLongStateOf(System.currentTimeMillis()) }
    LaunchedEffect(pendingUntil) {
        while (true) {
            nowMs = System.currentTimeMillis()
            if (pendingUntil.values.none { it > nowMs }) break
            delay(150)
        }
    }
    val testing = (pendingUntil[channel] ?: 0L) > nowMs
    val relay = session.isBaseStation
    val focus by session.focusRocketId.collectAsState()
    val dataStatus by session.effectiveDataStatus.collectAsState()
    val block by remember(session, target) { session.pyroTestBlockFlow(target.boardId) }
        .collectAsState(initial = session.pyroTestBlock(target.boardId))
    val identity by session.identity.collectAsState()
    val verdict = test.verdict(testing, connected, dataStatus, focus, continuity)
    val direct = test.directResult(telemetry.pyroFired(channel), continuity)
        ?: test.relayedResult(verdict, telemetry.radioPyro, continuity)
    val unknownBoard by remember(session) { session.followsUnknownBoardFlow() }.collectAsState(initial = false)

    Box(
        Modifier
            .fillMaxSize()
            .background(Color.Black),
    ) {
        // The back camera behind everything, dimmed so the countdown reads.
        if (cameraAllowed) {
            AndroidView(
                factory = { ctx ->
                    PreviewView(ctx).apply { scaleType = PreviewView.ScaleType.FILL_CENTER }
                        .also { previewView = it }
                },
                modifier = Modifier.fillMaxSize(),
            )
            Box(Modifier.fillMaxSize().background(Color.Black.copy(alpha = 0.35f)))
        }
        PyroTestLayout(
            // Rocket and channel, what it is set to, path, continuity, close.
            heading = {
                Row(Modifier.fillMaxWidth()) {
                    Column(Modifier.weight(1f), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                        Text(
                            target.heading, color = Color.White,
                            style = MaterialTheme.typography.titleMedium, fontWeight = FontWeight.Bold,
                        )
                        PyroTestText.board(relay, followed = target.boardId, own = identity.rocketId)?.let {
                            Text(it, color = Color.White, style = MaterialTheme.typography.bodyMedium)
                        }
                        if (unknownBoard && focus == target.boardId) {
                            Text(
                                PyroTestText.UNKNOWN_BOARD, color = tr.statusWarn,
                                style = MaterialTheme.typography.bodyMedium, fontWeight = FontWeight.SemiBold,
                            )
                        }
                        Text(target.setting, color = Color.White, style = MaterialTheme.typography.bodyMedium)
                        FlowRow(
                            horizontalArrangement = Arrangement.spacedBy(8.dp), itemVerticalAlignment = Alignment.CenterVertically,
                        ) {
                            if (relay) {
                                // This test goes base station → LoRa → rocket: no
                                // Bluetooth range to the rocket is needed.
                                Text(
                                    "VIA LoRa",
                                    color = Color.White,
                                    style = MaterialTheme.typography.labelSmall,
                                    fontWeight = FontWeight.Bold,
                                    modifier = Modifier
                                        .background(tr.accent, RoundedCornerShape(4.dp))
                                        .padding(horizontal = 6.dp, vertical = 2.dp),
                                )
                            }
                            if (testing) {
                                Row(
                                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                                    verticalAlignment = Alignment.CenterVertically,
                                ) {
                                    CircularProgressIndicator(Modifier.size(12.dp), color = Color.White, strokeWidth = 1.5.dp)
                                    Text("TESTING", color = Color.White, style = MaterialTheme.typography.labelMedium)
                                }
                            } else {
                                // Of the rocket the test is for, not of one followed since.
                                TrPyroContinuityBadge(
                                    state = if (session.reaches(target.boardId)) continuity else PyroContinuity.NO_DATA,
                                    dotSize = 10.dp,
                                )
                            }
                        }
                    }
                    IconButton(onClick = onClose) {
                        Icon(Icons.Filled.Close, "Close", tint = Color.White.copy(alpha = 0.8f))
                    }
                }
            },
            display = { CenterDisplay(state, channel, direct, relay, verdict, cameraNote) },
            controls = { below -> BottomControls(test, state, block, below) },
        )
    }
}

/**
 * The three parts of the test, with FIRE and STOP whole on every screen
 * (#2157 GAP-E4).  The button is given its room first, and what does not fit
 * with it scrolls.  On a low screen, a turned phone or half of a split screen,
 * it stands at the side: under the rest it was squeezed to a strip there.
 *
 * [controls] takes the room to leave under the button.
 */
@Composable
private fun PyroTestLayout(
    heading: @Composable () -> Unit,
    display: @Composable () -> Unit,
    controls: @Composable (below: Dp) -> Unit,
) = BoxWithConstraints(Modifier.fillMaxSize().padding(16.dp)) {
    val beside = Arrangement.spacedBy(16.dp)
    when {
        maxHeight >= LOW_SCREEN -> Column {
            Scrolling(Modifier.weight(1f)) {
                heading()
                Spacer(Modifier.weight(1f))
                display()
                Spacer(Modifier.weight(1f))
            }
            controls(30.dp)
        }
        // Wide enough for the countdown to have a third of its own.
        maxWidth >= WIDE_SCREEN -> Row(horizontalArrangement = beside) {
            Scrolling(Modifier.weight(1f)) { heading() }
            Scrolling(Modifier.weight(1f)) { Centered { display() } }
            Scrolling(Modifier.width(200.dp)) { Centered { controls(0.dp) } }
        }
        else -> Row(horizontalArrangement = beside) {
            Scrolling(Modifier.weight(1f)) {
                heading()
                Centered { display() }
            }
            Scrolling(Modifier.width(156.dp)) { Centered { controls(0.dp) } }
        }
    }
}

/** Under this height the button stands beside the rest: a phone on its side has about 300 dp. */
private val LOW_SCREEN = 400.dp
private val WIDE_SCREEN = 560.dp

/** As tall as its place at least, so that its parts can be spread over it, and scrolling when they are taller. */
@Composable
private fun Scrolling(modifier: Modifier, content: @Composable ColumnScope.() -> Unit) = BoxWithConstraints(modifier) {
    Column(
        Modifier.fillMaxWidth().verticalScroll(rememberScrollState()).heightIn(min = maxHeight),
        horizontalAlignment = Alignment.CenterHorizontally,
        content = content,
    )
}

/** In the middle of the room that is left in a [Scrolling]. */
@Composable
private fun ColumnScope.Centered(content: @Composable () -> Unit) {
    Spacer(Modifier.weight(1f))
    content()
    Spacer(Modifier.weight(1f))
}

@Composable
private fun CenterDisplay(
    state: PyroTestFire.State, channel: Int, direct: PyroDirectResult?, relay: Boolean, verdict: Verdict?, cameraNote: String?,
) {
    val tr = TrTheme.colors
    Column(
        Modifier.fillMaxWidth(),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        when (state.phase) {
            Phase.IDLE -> {
                state.error?.let { ErrorLine(it) }
                // After STOP: what became of the part recorded.
                VideoLine(state)
                if (state.video == Video.NONE) {
                    cameraNote?.let {
                        Text(it, color = Color.White.copy(alpha = 0.75f), style = MaterialTheme.typography.bodyMedium)
                    }
                }
            }
            Phase.COUNTDOWN -> {
                Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                    if (state.video == Video.RECORDING) RecBadge()
                    if (state.startedLogging) {
                        Text("LOGGING", color = tr.logging, style = MaterialTheme.typography.labelLarge)
                    }
                }
                Text(
                    "FIRING IN",
                    color = Color.White.copy(alpha = 0.7f),
                    style = MaterialTheme.typography.titleMedium,
                    fontWeight = FontWeight.Bold,
                )
                Text(
                    "${state.secondsRemaining}",
                    color = Color.White,
                    fontSize = 120.sp,
                    fontWeight = FontWeight.Bold,
                )
            }
            Phase.AFTER_FIRE -> {
                when (state.video) {
                    Video.RECORDING -> RecBadge()
                    Video.NOT_RECORDED, Video.FAILED -> Text(
                        "NO VIDEO",
                        color = Color.White.copy(alpha = 0.7f),
                        style = MaterialTheme.typography.labelLarge,
                        fontWeight = FontWeight.Bold,
                    )
                    else -> Unit
                }
                Text(
                    "FIRE SENT",
                    color = tr.statusBad,
                    style = MaterialTheme.typography.titleLarge,
                    fontWeight = FontWeight.Bold,
                )
                Text(
                    "${state.afterFireRemaining}s",
                    color = Color.White,
                    fontSize = 80.sp,
                    fontWeight = FontWeight.Bold,
                )
                Text(
                    "Stay back.",
                    color = Color.White.copy(alpha = 0.7f),
                    style = MaterialTheme.typography.bodyLarge,
                )
            }
            Phase.DONE -> {
                Text(
                    if (state.fired) "Fire command sent" else "No fire command sent",
                    color = Color.White,
                    style = MaterialTheme.typography.headlineSmall,
                    fontWeight = FontWeight.Bold,
                )
                state.error?.let { ErrorLine(it) }
                // The rocket's own word whether it fired, on either link.
                direct?.let {
                    VerdictLine(it.text(channel), if (it == PyroDirectResult.FIRED) tr.statusOk else tr.statusWarn)
                }
                // The stand-back answer, LoRa path only. Green needs positive
                // evidence: present before the fire, open after it. Everything
                // else says to treat the charge as live. Where the rocket says
                // itself that it fired, the line above has both.
                if (relay && state.fired && direct == null) {
                    when (verdict) {
                        Verdict.RETESTING -> Row(
                            horizontalArrangement = Arrangement.spacedBy(6.dp),
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            CircularProgressIndicator(
                                Modifier.size(14.dp), color = Color.White, strokeWidth = 1.5.dp,
                            )
                            Text(
                                "Re-testing continuity…",
                                color = Color.White.copy(alpha = 0.8f),
                                style = MaterialTheme.typography.bodyMedium,
                            )
                        }
                        Verdict.FIRED -> VerdictLine("Continuity gone — charge fired", tr.statusOk, bold = false)
                        Verdict.MAYBE_OPEN_BEFORE -> VerdictLine(
                            "COULD NOT CONFIRM — the channel may have been open before the fire. " +
                                "Treat the charge as LIVE; do not approach.",
                            tr.statusWarn,
                        )
                        Verdict.STILL_PRESENT -> VerdictLine(
                            "CONTINUITY STILL PRESENT — charge may not have fired. Treat it as LIVE.",
                            tr.statusWarn,
                        )
                        Verdict.LINK_LOST -> VerdictLine(
                            "COULD NOT CONFIRM — rocket link lost. Treat the charge as LIVE; do not approach.",
                            tr.statusWarn,
                        )
                        Verdict.NO_READING -> VerdictLine(
                            "COULD NOT CONFIRM — no fresh continuity reading. Treat the charge as LIVE; do not approach.",
                            tr.statusWarn,
                        )
                        null -> Unit
                    }
                }
                VideoLine(state)
            }
        }
    }
}

/** The red REC dot while the clip records (iOS). */
@Composable
private fun RecBadge() {
    val red = TrTheme.colors.statusBad
    Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically) {
        Box(Modifier.size(10.dp).clip(CircleShape).background(red))
        Text("REC", color = red, style = MaterialTheme.typography.labelLarge, fontWeight = FontWeight.Bold)
    }
}

/** What became of this run's clip (iOS `VideoOutcome.headline`); nothing before T-5 or while recording. */
@Composable
private fun VideoLine(state: PyroTestFire.State) {
    val tr = TrTheme.colors
    when (state.video) {
        Video.NONE, Video.RECORDING -> Unit
        Video.SAVING -> Row(horizontalArrangement = Arrangement.spacedBy(6.dp), verticalAlignment = Alignment.CenterVertically) {
            CircularProgressIndicator(Modifier.size(14.dp), color = Color.White, strokeWidth = 1.5.dp)
            Text("Saving video…", color = Color.White.copy(alpha = 0.8f), style = MaterialTheme.typography.bodyMedium)
        }
        Video.SAVED -> Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text("Video saved", color = tr.statusOk, style = MaterialTheme.typography.titleMedium, fontWeight = FontWeight.SemiBold)
            Text(
                "Movies/TinkerRocket/${state.videoName.orEmpty()}",
                color = Color.White.copy(alpha = 0.7f),
                style = MaterialTheme.typography.bodySmall,
                textAlign = TextAlign.Center,
            )
        }
        Video.FAILED -> Column(horizontalAlignment = Alignment.CenterHorizontally) {
            Text("Video save failed", color = tr.statusWarn, style = MaterialTheme.typography.titleMedium, fontWeight = FontWeight.SemiBold)
            state.videoError?.let {
                Text(it, color = Color.White.copy(alpha = 0.7f), style = MaterialTheme.typography.bodySmall, textAlign = TextAlign.Center)
            }
        }
        Video.NOT_RECORDED -> Text(
            "No video — camera unavailable",
            color = Color.White.copy(alpha = 0.75f),
            style = MaterialTheme.typography.bodyMedium,
        )
    }
}

@Composable
private fun ErrorLine(text: String) {
    Text(
        text,
        color = TrTheme.colors.statusBad,
        style = MaterialTheme.typography.titleMedium,
        textAlign = TextAlign.Center,
    )
}

@Composable
private fun VerdictLine(text: String, color: Color, bold: Boolean = true) {
    Text(
        text,
        color = color,
        style = MaterialTheme.typography.bodyLarge,
        fontWeight = if (bold) FontWeight.Bold else FontWeight.SemiBold,
        textAlign = TextAlign.Center,
    )
}

@Composable
private fun BottomControls(test: PyroTestFire, state: PyroTestFire.State, block: PyroTestBlock?, below: Dp) {
    val tr = TrTheme.colors
    val vibrate = rememberHaptics()
    Column(
        Modifier.fillMaxWidth().padding(bottom = below),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.spacedBy(16.dp),
    ) {
        when (state.phase) {
            Phase.IDLE, Phase.DONE -> {
                val canFire = block == null
                BigRoundButton(
                    "FIRE",
                    if (canFire) tr.statusBad else tr.statusIdle,
                    enabled = canFire,
                    onClick = { vibrate(HapticTap.FIRE); test.fire() },
                )
                if (block != null) {
                    Text(
                        block.text,
                        color = if (block == PyroTestBlock.SHARED_ID) tr.statusBad else tr.statusWarn,
                        style = MaterialTheme.typography.titleMedium,
                        textAlign = TextAlign.Center,
                    )
                }
            }
            Phase.COUNTDOWN -> BigRoundButton(
                "STOP", tr.statusOk, enabled = true, onClick = { vibrate(HapticTap.STOP_FIRE); test.safe() },
            )
            Phase.AFTER_FIRE -> Text(
                "Waiting for the charge…",
                color = Color.White.copy(alpha = 0.7f),
                style = MaterialTheme.typography.titleMedium,
            )
        }
    }
}

@Composable
private fun BigRoundButton(label: String, color: Color, enabled: Boolean, onClick: () -> Unit) {
    Box(
        Modifier
            .size(140.dp)
            .clip(CircleShape)
            .background(color)
            .clickable(enabled = enabled, onClick = onClick),
        contentAlignment = Alignment.Center,
    ) {
        Text(label, color = Color.White, fontSize = 26.sp, fontWeight = FontWeight.ExtraBold)
    }
}

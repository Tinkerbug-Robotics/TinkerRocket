package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.animation.core.Animatable
import androidx.compose.animation.core.LinearEasing
import androidx.compose.animation.core.tween
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.Image
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.clickable
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.CheckCircle
import androidx.compose.material.icons.filled.RadioButtonUnchecked
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.Icon
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableIntStateOf
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.rememberCoroutineScope
import androidx.compose.runtime.setValue
import androidx.compose.runtime.withFrameNanos
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.layout.ContentScale
import androidx.compose.ui.layout.onGloballyPositioned
import androidx.compose.ui.layout.positionInParent
import androidx.compose.ui.res.painterResource
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.onClick
import androidx.compose.ui.semantics.role
import androidx.compose.ui.semantics.selected
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.semantics.stateDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.R
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.AccelCalStatus
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.SdrAlignCommand
import com.tinkerbug.tinkerrocket.protocol.SdrAlignHave
import com.tinkerbug.tinkerrocket.protocol.SdrAlignSaved
import com.tinkerbug.tinkerrocket.protocol.SdrAlignStatus
import com.tinkerbug.tinkerrocket.session.AccelCalReadout
import com.tinkerbug.tinkerrocket.session.AccelSixFace
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Face
import com.tinkerbug.tinkerrocket.session.AccelSixFace.HighGWrite
import com.tinkerbug.tinkerrocket.session.AccelSixFace.Pose
import com.tinkerbug.tinkerrocket.session.ActiveRocketSyncer
import com.tinkerbug.tinkerrocket.session.BoardAlign
import com.tinkerbug.tinkerrocket.session.DeviceSession
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.distinctUntilChanged
import kotlinx.coroutines.flow.map
import kotlinx.coroutines.launch

/**
 * The six-face accelerometer calibration (#1629) — the port of iOS
 * AccelCalibrationView, section for section and word for word
 * ([AccelCalReadout] holds the words).  A dashboard tool beside the mag and
 * pad calibrations, also opened from Settings → Calibration as on iOS.
 *
 * tools/accel_cal_six_face.py's flow: read the stored offset (77), measure
 * the faces in any order (78: a 3 s window each, the face told from the
 * reading), solve, save (76) and read it back (77); the save goes out by
 * itself after the sixth face, and Save Again resends it.  The rules and the
 * numbers are [AccelSixFace]'s; the round trips are [DeviceSession]'s
 * readAccelCal / measureAccelFace / applyAccelCal.  This screen is the
 * checklist, the buttons and the report.
 *
 * The offset is a property of the board, stored on it.  The app keeps no copy
 * of it, and nothing pushes it on connect: this screen is the one place that
 * writes it.
 *
 * The same windows carry the high-g's reading (a flight and out computer that
 * send it): the screen fits it to the low-g ([AccelSixFace.solveHighG]), shows
 * its scale, offset, cross-axis, fit and its own gravity fit's agreement, and
 * saves it after the offset (80, read back with 77).  The pad calibration
 * then keeps the alignment and re-measures only the high-g's bias; the sensor
 * cal the app saved for this board gets the new bias ([syncer]'s
 * adoptHighGBias), so its connect-time push does not put the old one back.
 *
 * With a gnss-sdr-dev board on J1 the same faces calibrate its IMU too: the
 * board pairs each still second the flight computer sends it with its own
 * reading, which gives its mounting and its accelerometer's scale and offset
 * ([BoardAlign.Flow]; its report comes behind 0xD2, command 83 drives it).
 * The first face starts the board afresh; each row says whether the board
 * holds that face; after the flight computer's save the board's mounting is
 * saved too, or the faces are asked for once more when the flight computer's
 * offset moved under the board's calibration.
 */
@Composable
fun AccelCalScreen(
    session: DeviceSession,
    deviceKey: String,
    syncer: ActiveRocketSyncer? = null,
    onBack: () -> Unit,
) {
    val tr = TrTheme.colors
    val scope = rememberCoroutineScope()
    val connected by session.isConnected.collectAsState()
    val status by session.accelCalStatus.collectAsState()
    val simLaunched by session.simLaunched.collectAsState()
    // The GNSS board, where this build shows it (AppFeatures.gnssBoard)
    val features = rememberFeatures(session)
    val gnssBoard = features.gnssBoard
    // The gate's telemetry inputs at the rate they change, not at frame rate.
    val gate by remember(session) {
        session.telemetry.map { AccelCalGate(it.pwrPinOn, it.state, it.fcBootStepRaw != null) }
            .distinctUntilChanged()
    }.collectAsState(
        initial = session.telemetry.value.let { AccelCalGate(it.pwrPinOn, it.state, it.fcBootStepRaw != null) },
    )
    val access = AccelSixFace.access(
        connected, session.isBaseStation, gate.pwrPinOn, gate.state, gate.booting, simLaunched,
    )
    val canRun = access == AccelSixFace.Access.READY
    // Which face the board is on now, from each telemetry frame — mapped to
    // what the screen shows of it, so it recomposes when that changes (the
    // tilt in whole degrees), not at frame rate.
    val liveBoth by remember(session) {
        session.accelLiveFace.map { AccelLiveBoth.of(it) }.distinctUntilChanged()
    }.collectAsState(initial = AccelLiveBoth.of(AccelSixFace.LiveFace.Waiting))
    // The pose gauge's bars, in whole degrees, so it recomposes as they move
    // a degree, not at frame rate.
    val gauge by remember(session) {
        session.accelLivePose
            .map { r -> r?.gaugeRows()?.map { it.copy(deg = kotlin.math.round(it.deg)) } }
            .distinctUntilChanged()
    }.collectAsState(initial = null)

    // The checklist is the board's, so it survives a reconnect (a new session
    // for the same device) but not a different rocket.
    var faces by remember(deviceKey) { mutableStateOf<Map<Face, AccelCalStatus>>(emptyMap()) }
    // The three 45° poses, which take the axes' cross-talk out of the offset.
    var poses by remember(deviceKey) { mutableStateOf<Map<Pose, AccelCalStatus>>(emptyMap()) }
    var lastFace by remember(deviceKey) { mutableStateOf<AccelFaceReport?>(null) }
    var lastWrite by remember(deviceKey) { mutableStateOf<AccelSixFace.WriteReport?>(null) }
    // The high-g's part of the last save or clear; null when it had none.
    var lastHighGWrite by remember(deviceKey) { mutableStateOf<AccelSixFace.HighGWriteReport?>(null) }
    // The row last tapped: its placement line shows under the checklist.
    var placementFace by remember(deviceKey) { mutableStateOf<Face?>(null) }
    var placementPose by remember(deviceKey) { mutableStateOf<Pose?>(null) }
    // One round trip at a time: the answers carry no request id.
    var op by remember { mutableStateOf<AccelCalOp?>(null) }
    var readUnanswered by remember { mutableStateOf(false) }
    var windowOpen by remember { mutableStateOf(false) }
    var confirmClear by remember { mutableStateOf(false) }
    // What leaving would lose (iOS: AccelCalFlow.leaveGuard), and the close
    // waiting on the ask when there is any.
    var leaveGuard by remember(deviceKey) { mutableStateOf(AccelSixFace.LeaveGuard()) }
    var pendingLeave by remember { mutableStateOf<(() -> Unit)?>(null) }
    var opened by remember { mutableStateOf(false) }

    // The gnss-sdr-dev board's part, when the rocket has one. The flow is a
    // plain class: boardRev moves on each of its changes, so what reads it
    // recomposes.
    val board = remember(deviceKey) { BoardAlign.Flow() }
    var boardRev by remember { mutableIntStateOf(0) }
    var confirmBoardClear by remember { mutableStateOf(false) }

    /** Send the board's command and arm its timeout. */
    fun runBoard(c: BoardAlign.Command?) {
        boardRev++
        // never a word to a GNSS board this build does not show
        if (c == null || !gnssBoard) return
        val gen = board.generation
        session.sendSdrAlign(c.op, c.id)
        scope.launch {
            delay(BoardAlign.TIMEOUT_MS)
            board.timedOut(gen)
            boardRev++
        }
    }

    // The board's reports; its save once the flight computer's offset is in.
    LaunchedEffect(session, board) {
        session.sdrAlignStatus.value?.let { runBoard(board.take(it)) }
        session.sdrAlignFrames.collect { runBoard(board.take(it)) }
    }

    /** The flight computer's offset saved and read back: the board's save, or the faces again. */
    fun offsetWritten(w: AccelSixFace.WriteReport) {
        leaveGuard = leaveGuard.writeAnswered(save = !w.isClear, confirmed = w.confirmed)
        if (!w.isClear && w.confirmed) runBoard(board.flightComputerSaved(w.sent))
    }

    fun read() {
        if (op != null) return
        op = AccelCalOp.READING
        readUnanswered = false
        scope.launch {
            try {
                readUnanswered = session.readAccelCal() == null
            } finally {
                op = null
            }
        }
    }

    // iOS: the read goes out on opening when the gate is open, and again when
    // the gate opens later with nothing read yet (the rocket came up, or it
    // reconnected, with the screen open).
    LaunchedEffect(session, canRun) {
        if (canRun && (!opened || session.accelCalStatus.value == null)) read()
        opened = true
    }

    val solution = remember(faces, poses) { solveFaces(faces, poses) }
    // The three 45° poses are offered once the six faces are in and their
    // save was read back (iOS: AccelCalFlow.posesOpen). Before that no
    // window and no live reading is a pose: a board tipped between two faces
    // reads as a face askew.
    val posesOpen = faces.size == Face.entries.size && leaveGuard.savedThisVisit
    val live = if (posesOpen) liveBoth.poses else liveBoth.faces

    // The high-g's alignment to the low-g, once all six are in.
    val highGFit = remember(faces, solution) { solution?.let { AccelSixFace.solveHighG(faces, it) } }

    // A high-g alignment is stored on the board.
    val highGStored = status?.highG?.stored == true

    /**
     * A confirmed high-g save: the board's saved sensor cal takes the new
     * bias, so the connect-time push keeps it.
     */
    fun highGWritten(r: AccelSixFace.HighGWriteReport) {
        val w = r.write as? HighGWrite.Save ?: return
        if (r.confirmed) syncer?.adoptHighGBias(session.identity.value.unitId, w.bias)
    }

    /**
     * A save ([clear] false, [sent] the offset) or a clear: 76, then the
     * read-back; and with [highG], 80 and its read-back after it.
     */
    fun write(clear: Boolean, sent: List<Float>, highG: HighGWrite?) {
        if (op != null) return
        op = if (clear) AccelCalOp.CLEARING else AccelCalOp.SAVING
        if (!clear) leaveGuard = leaveGuard.saveSent()
        lastWrite = null
        lastHighGWrite = null
        scope.launch {
            try {
                val w = session.writeAccelCal(clear, sent, highG) { offset ->
                    lastWrite = offset
                    offsetWritten(offset)
                    if (highG != null && !clear) op = AccelCalOp.SAVING_HIGH_G
                }
                w.highG?.let {
                    lastHighGWrite = it
                    highGWritten(it)
                }
            } finally {
                op = null
            }
        }
    }

    /**
     * Save the offset the six faces solve to (with the three poses, the nine
     * windows), and the high-g's alignment when it passed: by itself after
     * the sixth face or the third pose, or from Save Again.  Nothing short of
     * six or past the flight computer's limit.
     */
    fun save() {
        val s = solveFaces(faces, poses)?.takeIf { it.saveAllowed } ?: return
        val highG = AccelSixFace.highGAfterSave(AccelSixFace.solveHighG(faces, s))
        write(clear = false, sent = s.wireOffset, highG = highG)
    }

    fun measure() {
        if (op != null) return
        // The first face of a set starts the GNSS board afresh.
        val inUse = status?.takeIf { it.applied }?.offset ?: listOf(0f, 0f, 0f)
        runBoard(board.faceStarting(fresh = faces.isEmpty(), offsetInUse = inUse))
        op = AccelCalOp.MEASURING
        windowOpen = false
        placementFace = null
        placementPose = null
        lastWrite = null   // the faces are changing under it
        lastHighGWrite = null
        scope.launch {
            var captured = false
            try {
                val m = session.measureAccelFace(onWindowOpen = { windowOpen = true })
                lastFace = if (m is AccelSixFace.Measurement.Finished) {
                    val v = AccelSixFace.judge(m.window, faces.keys, poses.keys, poses = posesOpen)
                    when (v) {
                        is AccelSixFace.Verdict.Accepted -> {
                            faces = faces + (v.face to m.window)
                            leaveGuard = leaveGuard.captured()
                            captured = true
                        }
                        // A pose saves once it makes the third.
                        is AccelSixFace.Verdict.PoseAccepted -> {
                            poses = poses + (v.reading.pose to m.window)
                            leaveGuard = leaveGuard.captured()
                            captured = poses.size == Pose.entries.size
                        }
                        else -> {}
                    }
                    AccelFaceReport(AccelCalReadout.verdict(v), AccelCalReadout.detail(m.window))
                } else {
                    AccelCalReadout.notMeasured(m)?.let { AccelFaceReport(it, detail = null) }
                }
            } finally {
                op = null
                windowOpen = false
            }
            // A face that completes the six (or replaces one of them), or the
            // third pose: save at once.
            if (captured) save()
        }
    }

    /** After a write that got no answer: read it back again. */
    fun readItBack(w: AccelSixFace.WriteReport) {
        if (op != null) return
        op = if (w.isClear) AccelCalOp.CLEARING else AccelCalOp.SAVING
        lastWrite = null
        scope.launch {
            try {
                lastWrite = w.copy(readBack = session.readAccelCal()).also { offsetWritten(it) }
            } finally {
                op = null
            }
        }
    }

    /** After a high-g write that got no answer: read it back again. */
    fun readHighGBack(w: AccelSixFace.HighGWriteReport) {
        if (op != null) return
        op = if (w.write == HighGWrite.Clear) AccelCalOp.CLEARING else AccelCalOp.SAVING_HIGH_G
        lastHighGWrite = null
        scope.launch {
            try {
                val r = w.copy(readBack = session.readAccelCal())
                lastHighGWrite = r
                highGWritten(r)
            } finally {
                op = null
            }
        }
    }

    fun startOver() {
        if (op != null) return
        faces = emptyMap()
        poses = emptyMap()
        leaveGuard = leaveGuard.startedOver()
        lastFace = null
        lastWrite = null
        lastHighGWrite = null
    }

    // The 3 s the board must be held still, from the window's MEASURING frame.
    val hold = remember { Animatable(0f) }
    LaunchedEffect(windowOpen) {
        hold.snapTo(0f)
        if (windowOpen) {
            hold.animateTo(1f, tween(AccelSixFace.FACE_WINDOW_MS.toInt(), easing = LinearEasing))
        }
    }

    /**
     * Close the screen with [close], asking first when that would lose faces
     * or poses not yet saved, or a window being measured: the back gesture
     * closed it too easily and the faces had to be measured again.
     */
    fun leave(close: () -> Unit) {
        val losing = leaveGuard.loses(
            measuring = op == AccelCalOp.MEASURING,
            hasCaptures = faces.isNotEmpty() || poses.isNotEmpty(),
        )
        if (losing) pendingLeave = close else close()
    }

    // The top bar's chevron and tabs close the tool past this screen: they
    // ask through the guard too.
    val toolLeave = LocalToolLeaveGuard.current
    DisposableEffect(toolLeave) {
        toolLeave?.ask = { close -> leave(close) }
        onDispose { toolLeave?.ask = null }
    }

    BackHandler { leave(onBack) }

    // The Measure button and what the last window came to: under the faces,
    // then under the poses once they open.
    val measureBlock: @Composable () -> Unit = {
        if (op == AccelCalOp.MEASURING) {
            if (windowOpen) {
                Text(
                    if (hold.value < 1f) AccelCalReadout.HOLD_STILL else AccelCalReadout.FINISHING,
                    style = MaterialTheme.typography.bodyMedium,
                )
                LinearProgressIndicator(progress = { hold.value }, modifier = Modifier.fillMaxWidth())
            } else {
                Busy(AccelCalReadout.STARTING)
            }
        } else {
            // Dark blue: the button to press at each face, set apart from Save.
            Button(
                onClick = ::measure,
                enabled = canRun && op == null,
                modifier = Modifier.fillMaxWidth(),
                colors = ButtonDefaults.buttonColors(containerColor = tr.nextStep, contentColor = Color.White),
            ) {
                Text(
                    AccelCalReadout.measureLabel(
                        live.onFace, allCaptured = faces.size == Face.entries.size, onPose = live.onPose,
                        posesComplete = poses.size == Pose.entries.size, exact = live.exact,
                        posesOpen = posesOpen,
                    ),
                )
            }
            lastFace?.let { r ->
                ReadoutText(r.line)
                r.detail?.let { MonoCaption(it) }
            }
        }
    }

    // The poses open under the faces, and take the Measure button with them:
    // bring them on screen (iOS: the page's onChange of posesOpen).
    val page = rememberScrollState()
    var posesTop by remember { mutableIntStateOf(0) }
    LaunchedEffect(posesOpen) {
        if (posesOpen) {
            withFrameNanos { }   // the section is laid out in this frame
            page.animateScrollTo(posesTop)
        }
    }

    Column(
        Modifier.fillMaxSize().verticalScroll(page).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = { leave(onBack) }) { Text("← Dashboard") }
            Text(AccelCalReadout.TITLE, style = MaterialTheme.typography.titleLarge)
        }

        // ── Why ─────────────────────────────────────────────────────────
        Section(AccelCalReadout.WHY_TITLE) {
            Caption(AccelCalReadout.WHY_TILT)
        }

        // ── Stored Offset ───────────────────────────────────────────────
        Section(AccelCalReadout.STORED_TITLE) {
            val s = status
            when {
                s != null -> {
                    if (s.stored) {
                        for (i in 0..2) ValueRow(AXIS_NAMES[i], AccelCalReadout.mg(s.offset[i].toDouble()))
                    }
                    Text(
                        AccelCalReadout.use(s),
                        style = MaterialTheme.typography.bodyMedium,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    val h = s.highG
                    if (h != null) {
                        Text(
                            AccelCalReadout.hgAlignment(h),
                            style = MaterialTheme.typography.bodyMedium,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        if (h.hasBias) {
                            MonoCaption(AccelCalReadout.hgBiasRow(h))
                            Caption(AccelCalReadout.hgSourceRow(h))
                        }
                    } else {
                        Caption(AccelCalReadout.HG_NOT_SENT)
                    }
                }
                op == AccelCalOp.READING -> Busy(AccelCalReadout.READING)
                readUnanswered -> {
                    ReadoutText(AccelCalReadout.Line(AccelCalReadout.NO_READ, AccelCalReadout.Tone.WARN))
                    TextButton(onClick = ::read, enabled = canRun && op == null) {
                        Text(AccelCalReadout.READ_AGAIN)
                    }
                }
                else -> Text(
                    AccelCalReadout.NOT_READ,
                    style = MaterialTheme.typography.bodyMedium,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
            AccelCalReadout.blocked(access)?.let {
                Text(it, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
            }
        }

        // ── Six Faces ───────────────────────────────────────────────────
        Section(AccelCalReadout.FACES_TITLE) {
            BoardAxes(features)
            Caption(AccelCalReadout.FACES_HOW)
            // boardRev: the board's flow changed (its status, its restart)
            val boardFaces = boardRev.let { board.status?.takeIf { s -> gnssBoard && s.boardPresent } }
                ?.let { s -> if (board.started) BoardAlign.pairsByFace(s) else emptyMap() }
            Face.entries.forEach { face ->
                FaceRow(
                    face, faces[face], isLive = live.face == face, boardPairs = boardFaces?.let { it[face] ?: 0 },
                    onTap = {
                        placementFace = face
                        placementPose = null
                    },
                )
            }
            // The live line under the last face row (iOS: liveRow), just
            // above the Measure button it leads to.
            ReadoutText(live.line)
            placementFace?.let {
                Text(AccelCalReadout.placement(it), style = MaterialTheme.typography.bodyMedium)
            }
            // Once the poses are open the button and its report move under
            // them, the step the screen is on.
            if (!posesOpen) measureBlock()
            boardRev.let { board.again }?.takeIf { gnssBoard && board.boardPresent }?.let {
                Text(BoardAlign.again(it), style = MaterialTheme.typography.bodyMedium, color = tr.statusWarn)
            }
            if (faces.isNotEmpty() || poses.isNotEmpty()) {
                TextButton(onClick = ::startOver, enabled = op == null) { Text(AccelCalReadout.START_OVER) }
            }
        }

        // ── The three 45° poses, once the six faces are saved ───────────
        // A picture of each (of a Beetle, as the axes picture over the faces
        // is), the live gauge (each named axis's angle up against the 25° floor,
        // the third against 10° of level, all green exactly when the
        // measurement would keep it), a row per pose, and the Measure button.
        if (posesOpen) {
            @Composable
            fun Placement() = placementPose?.let {
                Text(AccelCalReadout.placement(it), style = MaterialTheme.typography.bodyMedium)
            }
            Section(
                AccelCalReadout.POSES_TITLE,
                Modifier.onGloballyPositioned { posesTop = it.positionInParent().y.toInt() },
            ) {
                if (features.beetleAxesDiagram) {
                    PosePictures(
                        captured = poses.keys, live = live.onPose,
                        onTap = {
                            placementPose = it
                            placementFace = null
                        },
                    )
                    // Under the picture that was tapped; the rows may end off screen.
                    Placement()
                }
                Caption(AccelCalReadout.POSES_HOW)
                if (live.exact) Caption(AccelCalReadout.POSES_AUTO) else PoseGauge(liveBoth.gauge, gauge)
                Pose.entries.forEach { pose ->
                    PoseRow(
                        pose, poses[pose], isOn = live.onPose == pose,
                        onTap = {
                            placementPose = pose
                            placementFace = null
                        },
                    )
                }
                // Three poses the nine-window fit could barely solve: the
                // six faces' fit stands, and this names the pose to redo.
                solution?.let { AccelCalReadout.redoPose(it) }?.let { Caption(it) }
                if (!features.beetleAxesDiagram) Placement()
                measureBlock()
            }
        }

        // ── Offset, once all six are in ─────────────────────────────────
        solution?.let { s ->
            Section(AccelCalReadout.RESULT_TITLE) {
                for (i in 0..2) {
                    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
                        Text(AXIS_NAMES[i], style = MaterialTheme.typography.bodyLarge, modifier = Modifier.weight(1f))
                        Column(horizontalAlignment = Alignment.End) {
                            Text(
                                AccelCalReadout.mg(s.offset[i]),
                                style = MaterialTheme.typography.bodyLarge,
                                fontFamily = FontFamily.Monospace,
                            )
                            MonoCaption(AccelCalReadout.scale(s, i))
                        }
                    }
                }
                Caption(AccelCalReadout.solvedTogether(s))
                AccelCalReadout.posesMoved(s)?.let { MonoCaption(it) }
                AccelCalReadout.cannotSave(s)?.let { ReadoutText(it) }
                if (op == AccelCalOp.SAVING) {
                    Busy(AccelCalReadout.SAVING)
                } else {
                    // The sixth face sends the save by itself; this sends it again.
                    Button(
                        onClick = ::save,
                        enabled = canRun && op == null && s.saveAllowed,
                        modifier = Modifier.fillMaxWidth(),
                    ) { Text(AccelCalReadout.saveLabel(lastWrite)) }
                }
                lastWrite?.takeIf { !it.isClear }?.let { w ->
                    WriteReportRows(w, canReadBack = canRun && op == null) { readItBack(w) }
                }
                Caption(AccelCalReadout.RESULT_FOOTER)
            }
        }

        // ── The high-g, aligned to the low-g ────────────────────────────
        highGFit?.let { r ->
            Section(AccelCalReadout.HG_TITLE) {
                if (r is AccelSixFace.HighGResult.Solved) {
                    val h = r.solution
                    for (i in 0..2) {
                        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
                            Text(AXIS_NAMES[i], style = MaterialTheme.typography.bodyLarge, modifier = Modifier.weight(1f))
                            Column(horizontalAlignment = Alignment.End) {
                                Text(
                                    AccelCalReadout.hgScale(h, i),
                                    style = MaterialTheme.typography.bodyLarge,
                                    fontFamily = FontFamily.Monospace,
                                )
                                MonoCaption(AccelCalReadout.hgOffset(h, i))
                            }
                        }
                    }
                    MonoCaption(AccelCalReadout.hgCross(h))
                    MonoCaption(AccelCalReadout.hgResidual(h))
                    // The two fits' cross-check, said quietly either way, as
                    // iOS's secondary caption: what is saved is the alignment
                    // to the low-g, so a difference changes nothing.
                    Caption(AccelCalReadout.hgAgreement(h).text)
                    ReadoutText(AccelCalReadout.hgVerdict(h))
                } else {
                    ReadoutText(AccelCalReadout.Line(AccelCalReadout.hgUnavailable(r) ?: "", AccelCalReadout.Tone.WARN))
                }
                if (op == AccelCalOp.SAVING_HIGH_G) Busy(AccelCalReadout.HG_SAVING)
                lastHighGWrite?.takeIf { it.write != HighGWrite.Clear }?.let { w ->
                    HighGWriteReportRows(w, canReadBack = canRun && op == null) { readHighGBack(w) }
                }
                Caption(AccelCalReadout.HG_FOOTER)
            }
        }

        // ── The GNSS board's IMU ────────────────────────────────────────
        boardRev.let { board.status }?.takeIf { gnssBoard && it.boardPresent }?.let { b ->
            Section(BoardAlign.HEADER) {
                BoardSection(
                    b, busy = board.isBusy, outcome = board.lastOutcome, canRun = canRun,
                    onSave = { runBoard(board.request(SdrAlignCommand.OP_SAVE)) },
                    onClear = { confirmBoardClear = true },
                )
                Caption(BoardAlign.FOOTER)
            }
        }

        // ── Clear: out of the way, and behind a confirmation ────────────
        Section(title = null) {
            if (op == AccelCalOp.CLEARING) {
                Busy(AccelCalReadout.CLEARING)
            } else {
                TextButton(
                    onClick = { confirmClear = true },
                    enabled = canRun && op == null && (status?.stored == true || highGStored),
                    colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
                ) { Text(if (highGStored) AccelCalReadout.CLEAR_ALL else AccelCalReadout.CLEAR) }
            }
            lastWrite?.takeIf { it.isClear }?.let { w ->
                WriteReportRows(w, canReadBack = canRun && op == null) { readItBack(w) }
            }
            lastHighGWrite?.takeIf { it.write == HighGWrite.Clear }?.let { w ->
                HighGWriteReportRows(w, canReadBack = canRun && op == null) { readHighGBack(w) }
            }
            Caption(if (highGStored) AccelCalReadout.CLEAR_ALL_FOOTER else AccelCalReadout.CLEAR_FOOTER)
        }
    }

    if (confirmBoardClear) {
        AlertDialog(
            onDismissRequest = { confirmBoardClear = false },
            title = { Text(BoardAlign.CLEAR_TITLE) },
            text = { Text(BoardAlign.CLEAR_MESSAGE) },
            confirmButton = {
                TextButton(
                    onClick = {
                        confirmBoardClear = false
                        runBoard(board.request(SdrAlignCommand.OP_CLEAR))
                    },
                    colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
                ) { Text(BoardAlign.CLEAR_CONFIRM) }
            },
            dismissButton = {
                TextButton(onClick = { confirmBoardClear = false }) { Text(AccelCalReadout.CANCEL) }
            },
        )
    }

    pendingLeave?.let { close ->
        AlertDialog(
            onDismissRequest = { pendingLeave = null },
            title = { Text(AccelSixFace.LeaveGuard.TITLE) },
            text = { Text(leaveGuard.text(faces = faces.size, poses = poses.size)) },
            confirmButton = {
                TextButton(
                    onClick = {
                        pendingLeave = null
                        close()
                    },
                    colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
                ) { Text(AccelSixFace.LeaveGuard.LEAVE) }
            },
            dismissButton = {
                TextButton(onClick = { pendingLeave = null }) { Text(AccelSixFace.LeaveGuard.STAY) }
            },
        )
    }

    if (confirmClear) {
        AlertDialog(
            onDismissRequest = { confirmClear = false },
            title = {
                Text(if (highGStored) AccelCalReadout.CLEAR_ALL_CONFIRM_TITLE else AccelCalReadout.CLEAR_CONFIRM_TITLE)
            },
            text = {
                Text(if (highGStored) AccelCalReadout.CLEAR_ALL_CONFIRM_TEXT else AccelCalReadout.CLEAR_CONFIRM_TEXT)
            },
            confirmButton = {
                TextButton(
                    onClick = {
                        confirmClear = false
                        write(clear = true, sent = listOf(0f, 0f, 0f), highG = AccelSixFace.highGAfterClear(status))
                    },
                    colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
                ) { Text(if (highGStored) AccelCalReadout.CLEAR_ALL_CONFIRM else AccelCalReadout.CLEAR_CONFIRM) }
            },
            dismissButton = {
                TextButton(onClick = { confirmClear = false }) { Text(AccelCalReadout.CANCEL) }
            },
        )
    }
}

private val AXIS_NAMES = listOf("X", "Y", "Z")

/**
 * The round trip in flight; the screen runs one at a time.  A clear is
 * CLEARING through its high-g part too; a save's high-g part is its own, as
 * on iOS, where the offset's Save button comes back (disabled) while the
 * high-g section says it is saving.
 */
private enum class AccelCalOp { READING, MEASURING, SAVING, SAVING_HIGH_G, CLEARING }

/** The gate's telemetry inputs: power, state, and whether a boot step is still reported. */
private data class AccelCalGate(val pwrPinOn: Boolean, val state: String, val booting: Boolean)

/** The solve, once all six faces are in: with the three poses, the nine windows. */
private fun solveFaces(faces: Map<Face, AccelCalStatus>, poses: Map<Pose, AccelCalStatus>): AccelSixFace.Solution? =
    if (faces.size == Face.entries.size) {
        AccelSixFace.solve(
            faces.mapValues { (_, w) -> w.faceMean.map { it.toDouble() } },
            poses.mapValues { (_, w) -> w.faceMean.map { it.toDouble() } },
        )
    } else {
        null
    }

/** The last face measurement: its result line, and the window's numbers when there was one. */
private data class AccelFaceReport(val line: AccelCalReadout.Line, val detail: String?)

/** One of the screen's cards, its title inside like Settings' sections. */
@Composable
private fun Section(title: String?, modifier: Modifier = Modifier, content: @Composable () -> Unit) {
    Card(modifier) {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
            title?.let { Text(it, style = MaterialTheme.typography.titleMedium) }
            content()
        }
    }
}

/** What the screen shows of the live face: its line, its row, and the face to name on Measure. */
private data class AccelLive(
    val line: AccelCalReadout.Line,
    /** The row to highlight: the live face, square or askew. */
    val face: Face?,
    /** The face to name on the Measure button: only while on it (square, or under an exact mounting). */
    val onFace: Face?,
    /** The pose to name on the Measure button, and whose row to tag: only while on its target. */
    val onPose: Pose? = null,
    /** An auto-exact mounting: no angles to show. */
    val exact: Boolean = false,
) {
    companion object {
        fun of(l: AccelSixFace.LiveFace): AccelLive = AccelLive(
            AccelCalReadout.live(l),
            l.face,
            when (l) {
                is AccelSixFace.LiveFace.On -> l.face
                is AccelSixFace.LiveFace.OnNoTilt -> l.face
                else -> null
            },
            onPose = (l as? AccelSixFace.LiveFace.OnPose)?.pose,
            exact = l is AccelSixFace.LiveFace.OnNoTilt,
        )
    }
}

/**
 * The live face both ways the screen reads it: as the faces see it before
 * the poses open ([faces]: a pose is a face askew), as it is once they are
 * open ([poses]), and the pose gauge's line.
 */
private data class AccelLiveBoth(val faces: AccelLive, val poses: AccelLive, val gauge: AccelCalReadout.Line) {
    companion object {
        fun of(l: AccelSixFace.LiveFace): AccelLiveBoth =
            AccelLiveBoth(AccelLive.of(l.facesOnly), AccelLive.of(l), AccelCalReadout.gauge(l))
    }
}

/**
 * The live pose gauge, under the poses once the six faces are saved: a line
 * naming the nearest pose and what to change, then a bar per axis — each of
 * the pose's two axes against the 25° floor (0-90° up; the tick at 45°),
 * the third against 10° of level (±45°).  A bar is green on its own limit,
 * orange off it; all three green is exactly the live line on the pose's
 * target, the measurement's own test with a degree to spare.  [rows] null
 * while the board moves or the reading waits.
 */
@Composable
private fun PoseGauge(line: AccelCalReadout.Line, rows: List<AccelSixFace.PoseGaugeRow>?) {
    val tr = TrTheme.colors
    Column(Modifier.fillMaxWidth().padding(vertical = 4.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Text(
            line.text,
            style = MaterialTheme.typography.bodyMedium,
            fontWeight = FontWeight.SemiBold,
            color = when {
                rows == null -> MaterialTheme.colorScheme.onSurfaceVariant
                line.tone == AccelCalReadout.Tone.OK -> tr.statusOk
                else -> tr.statusWarn
            },
        )
        rows?.forEach { row -> GaugeBar(row) }
    }
}

@Composable
private fun GaugeBar(row: AccelSixFace.PoseGaugeRow) {
    val tr = TrTheme.colors
    val tint = if (row.ok) tr.statusOk else tr.statusWarn
    val track = MaterialTheme.colorScheme.onSurfaceVariant
    val ring = MaterialTheme.colorScheme.surface
    val value = AccelCalReadout.gaugeValue(row)
    val lo = if (row.isLevel) -45.0 else 0.0
    val hi = if (row.isLevel) 45.0 else 90.0
    val bandLo = if (row.isLevel) -AccelSixFace.POSE_LEVEL_MAX_DEG else AccelSixFace.POSE_MIN_UP_DEG
    val bandHi = if (row.isLevel) AccelSixFace.POSE_LEVEL_MAX_DEG else 90.0
    val tick = if (row.isLevel) 0.0 else 45.0
    Row(
        Modifier.fillMaxWidth().semantics(mergeDescendants = true) {
            contentDescription = "${row.axis} $value" + if (row.ok) "" else ", not yet"
        },
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text(
            row.axis,
            style = MaterialTheme.typography.labelMedium,
            fontFamily = FontFamily.Monospace,
            fontWeight = FontWeight.SemiBold,
            modifier = Modifier.width(28.dp),
        )
        Canvas(Modifier.weight(1f).height(16.dp)) {
            val r = size.height / 2
            val x = { d: Double -> ((d.coerceIn(lo, hi) - lo) / (hi - lo)).toFloat() * size.width }
            val bar = 8.dp.toPx()
            val top = (size.height - bar) / 2
            drawRoundRect(
                track.copy(alpha = 0.18f), topLeft = Offset(0f, top), size = Size(size.width, bar),
                cornerRadius = CornerRadius(bar / 2),
            )
            drawRoundRect(
                tr.statusOk.copy(alpha = 0.35f), topLeft = Offset(x(bandLo), top),
                size = Size(x(bandHi) - x(bandLo), bar), cornerRadius = CornerRadius(bar / 2),
            )
            drawRect(
                track.copy(alpha = 0.6f), topLeft = Offset(x(tick) - 0.75.dp.toPx(), top - 2.dp.toPx()),
                size = Size(1.5.dp.toPx(), bar + 4.dp.toPx()),
            )
            val cx = x(row.deg).coerceIn(r, size.width - r)
            drawCircle(ring, radius = r, center = Offset(cx, size.height / 2))
            drawCircle(tint, radius = r - 2.dp.toPx(), center = Offset(cx, size.height / 2))
        }
        Text(
            value,
            style = MaterialTheme.typography.bodySmall,
            fontFamily = FontFamily.Monospace,
            color = tint,
            textAlign = TextAlign.End,
            modifier = Modifier.width(96.dp),
        )
    }
}

/**
 * One pose row: the pose, how to hold it, its two angles once captured,
 * and the tint and "Now" tag while the board is on its target (the gauge
 * above shows the live angles).  A tap shows how to place the board for it.
 */
@Composable
private fun PoseRow(pose: Pose, window: AccelCalStatus?, isOn: Boolean, onTap: () -> Unit) {
    val tr = TrTheme.colors
    val accent = MaterialTheme.colorScheme.primary
    val shape = RoundedCornerShape(8.dp)
    val done = window != null
    Row(
        Modifier
            .fillMaxWidth()
            .clip(shape)
            .then(
                if (isOn) Modifier.background(accent.copy(alpha = 0.12f)).border(1.dp, accent, shape)
                else Modifier,
            )
            .semantics { selected = isOn }
            .clickable(onClickLabel = AccelCalReadout.POSE_ROW_ACTION, role = Role.Button, onClick = onTap)
            .padding(horizontal = 6.dp, vertical = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(
            if (done) Icons.Filled.CheckCircle else Icons.Filled.RadioButtonUnchecked,
            contentDescription = if (done) "Measured" else "Not measured",
            tint = if (done) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
        )
        Column(Modifier.padding(start = 12.dp).weight(1f)) {
            Text(pose.label, style = MaterialTheme.typography.bodyMedium)
            Caption(AccelCalReadout.howTo(pose))
        }
        window?.let { w ->
            MonoCaption(AccelCalReadout.captured(AccelSixFace.readPose(w.faceMean.map { it.toDouble() })))
        }
        if (isOn) {
            Text(
                AccelCalReadout.NOW,
                style = MaterialTheme.typography.labelMedium,
                color = accent,
                modifier = Modifier
                    .padding(start = 8.dp)
                    .background(accent.copy(alpha = 0.15f), RoundedCornerShape(12.dp))
                    .padding(horizontal = 8.dp, vertical = 2.dp),
            )
        }
    }
}

/**
 * One checklist row: the face, what it means on the board, its tilt once
 * captured, and — while the board is on it — the app's selection tint and a
 * "Now" tag.  A tap shows how to place the board for it.
 */
@Composable
private fun FaceRow(face: Face, window: AccelCalStatus?, isLive: Boolean, boardPairs: Int?, onTap: () -> Unit) {
    val tr = TrTheme.colors
    val accent = MaterialTheme.colorScheme.primary
    val shape = RoundedCornerShape(8.dp)
    val done = window != null
    Row(
        Modifier
            .fillMaxWidth()
            .clip(shape)
            .then(
                if (isLive) Modifier.background(accent.copy(alpha = 0.12f)).border(1.dp, accent, shape)
                else Modifier,
            )
            .semantics { selected = isLive }
            .clickable(onClickLabel = AccelCalReadout.ROW_ACTION, role = Role.Button, onClick = onTap)
            .padding(horizontal = 6.dp, vertical = 4.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Icon(
            if (done) Icons.Filled.CheckCircle else Icons.Filled.RadioButtonUnchecked,
            contentDescription = if (done) "Measured" else "Not measured",
            tint = if (done) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
        )
        Column(Modifier.padding(start = 12.dp).weight(1f)) {
            Text(face.label, style = MaterialTheme.typography.bodyMedium)
            Caption(AccelCalReadout.howTo(face))
        }
        window?.let { w ->
            MonoCaption(AccelCalReadout.captured(AccelSixFace.identify(w.faceMean.map { it.toDouble() }).tiltDeg))
        }
        // The GNSS board's readings on this face (iOS's antenna mark and count).
        boardPairs?.let { n ->
            Text(
                if (n > 0) "◉ $n" else "○ –",
                style = MaterialTheme.typography.bodySmall,
                fontFamily = FontFamily.Monospace,
                color = if (n > 0) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
                modifier = Modifier
                    .padding(start = 8.dp)
                    .semantics { contentDescription = if (n > 0) "GNSS board: $n readings" else "GNSS board: not yet" },
            )
        }
        if (isLive) {
            Text(
                AccelCalReadout.NOW,
                style = MaterialTheme.typography.labelMedium,
                color = accent,
                modifier = Modifier
                    .padding(start = 8.dp)
                    .background(accent.copy(alpha = 0.15f), RoundedCornerShape(12.dp))
                    .padding(horizontal = 8.dp, vertical = 2.dp),
            )
        }
    }
}

/** The GNSS board's IMU: its mounting, each axis's calibration, what is saved, why a face is not counting, its buttons. */
@Composable
private fun BoardSection(
    b: SdrAlignStatus,
    busy: Boolean,
    outcome: BoardAlign.Outcome?,
    canRun: Boolean,
    onSave: () -> Unit,
    onClear: () -> Unit,
) {
    val tr = TrTheme.colors
    Text(
        BoardAlign.mounting(b),
        style = MaterialTheme.typography.bodyMedium,
        color = if (b.have == SdrAlignHave.WHOLE) tr.statusOk else MaterialTheme.colorScheme.onSurface,
    )
    if (b.have != SdrAlignHave.NONE) MonoCaption(BoardAlign.rotation(b))
    for (j in 0..2) ValueRow(BoardAlign.axisLabel(j), BoardAlign.axis(b, j))
    Text(
        BoardAlign.saved(b),
        style = MaterialTheme.typography.bodyMedium,
        color = if (b.saved == SdrAlignSaved.SAME) tr.statusOk else MaterialTheme.colorScheme.onSurfaceVariant,
    )
    BoardAlign.moved(b)?.let {
        Text(
            it,
            style = MaterialTheme.typography.bodyMedium,
            color = if (BoardAlign.movedWarns(b)) tr.statusWarn else MaterialTheme.colorScheme.onSurfaceVariant,
        )
    }
    BoardAlign.poorFit(b)?.let { Text(it, style = MaterialTheme.typography.bodyMedium, color = tr.statusWarn) }
    (BoardAlign.blocked(b) ?: BoardAlign.lastRest(b))?.let {
        Text(it, style = MaterialTheme.typography.bodyMedium, color = tr.statusWarn)
    }
    if (busy) {
        Busy(BoardAlign.BUSY)
    } else {
        Button(
            onClick = onSave,
            enabled = canRun && b.have == SdrAlignHave.WHOLE,
            modifier = Modifier.fillMaxWidth(),
        ) { Text(BoardAlign.SAVE) }
        TextButton(
            onClick = onClear,
            enabled = canRun,
            colors = ButtonDefaults.textButtonColors(contentColor = tr.statusBad),
        ) { Text(BoardAlign.CLEAR) }
    }
    outcome?.let { o ->
        Text(
            BoardAlign.outcome(o),
            style = MaterialTheme.typography.bodyMedium,
            color = if (BoardAlign.isGood(o)) tr.statusOk else tr.statusWarn,
        )
    }
}

/** A label and its value, the value at the end: iOS's LabeledContent. */
@Composable
private fun ValueRow(label: String, value: String) {
    Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
        Text(label, style = MaterialTheme.typography.bodyLarge, modifier = Modifier.weight(1f))
        Text(value, style = MaterialTheme.typography.bodyLarge, fontFamily = FontFamily.Monospace)
    }
}

/** A save's or a clear's outcome; with no answer, a way to read it back. */
@Composable
private fun WriteReportRows(w: AccelSixFace.WriteReport, canReadBack: Boolean, onReadBack: () -> Unit) {
    ReadoutText(AccelCalReadout.write(w))
    AccelCalReadout.readBack(w)?.let { MonoCaption(it) }
    if (w.readBack == null) {
        TextButton(onClick = onReadBack, enabled = canReadBack) { Text(AccelCalReadout.READ_IT_BACK) }
    }
}

/** A high-g save's or clear's outcome; with no answer, a way to read it back. */
@Composable
private fun HighGWriteReportRows(w: AccelSixFace.HighGWriteReport, canReadBack: Boolean, onReadBack: () -> Unit) {
    ReadoutText(AccelCalReadout.hgWrite(w))
    if (w.readBack == null) {
        TextButton(onClick = onReadBack, enabled = canReadBack) { Text(AccelCalReadout.READ_IT_BACK) }
    }
}

@Composable
private fun ReadoutText(line: AccelCalReadout.Line, small: Boolean = false) {
    val tr = TrTheme.colors
    Text(
        line.text,
        style = if (small) MaterialTheme.typography.bodySmall else MaterialTheme.typography.bodyMedium,
        color = when (line.tone) {
            AccelCalReadout.Tone.OK -> tr.statusOk
            AccelCalReadout.Tone.WARN -> tr.statusWarn
            AccelCalReadout.Tone.BAD -> tr.statusBad
            AccelCalReadout.Tone.NORMAL -> MaterialTheme.colorScheme.onSurface
        },
    )
}

/**
 * The three 45° poses side by side, each drawn on the table with its two axes
 * at 45° (rendered from the Beetle V3's board file, in the colours of the axes
 * picture).  A measured one is ticked, and the one the board is on now is
 * outlined.  A tap shows how to set the board, as on the pose's row.  The names
 * are text, so they grow with the phone's text size.  iOS twin: PosePictures.
 */
@Composable
internal fun PosePictures(captured: Set<Pose>, live: Pose?, onTap: (Pose) -> Unit) {
    val tr = TrTheme.colors
    val shape = RoundedCornerShape(8.dp)
    Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(8.dp)) {
        Pose.entries.forEach { pose ->
            Column(
                Modifier
                    .weight(1f)
                    .clip(shape)
                    .clickable(onClickLabel = AccelCalReadout.POSE_ROW_ACTION, role = Role.Button) { onTap(pose) }
                    .clearAndSetSemantics {
                        contentDescription = "${pose.label}. ${AccelCalReadout.picture(pose)}"
                        if (pose in captured) stateDescription = "Measured"
                        else if (pose == live) stateDescription = AccelCalReadout.NOW
                        role = Role.Button
                        onClick(AccelCalReadout.POSE_ROW_ACTION) {
                            onTap(pose)
                            true
                        }
                    },
                horizontalAlignment = Alignment.CenterHorizontally,
                verticalArrangement = Arrangement.spacedBy(4.dp),
            ) {
                Box {
                    Image(
                        painterResource(
                            when (pose) {
                                Pose.XY -> R.drawable.beetle_pose_xy
                                Pose.XZ -> R.drawable.beetle_pose_xz
                                Pose.YZ -> R.drawable.beetle_pose_yz
                            },
                        ),
                        contentDescription = null,
                        contentScale = ContentScale.FillWidth,
                        modifier = Modifier.fillMaxWidth().clip(shape).border(
                            if (pose == live) 3.dp else 0.5.dp,
                            if (pose == live) MaterialTheme.colorScheme.primary else MaterialTheme.colorScheme.outlineVariant,
                            shape,
                        ),
                    )
                    if (pose in captured) {
                        Icon(
                            Icons.Filled.CheckCircle, contentDescription = null, tint = tr.statusOk,
                            // The corner no axis letter is in.
                            modifier = Modifier.align(Alignment.BottomStart)
                                .padding(4.dp).size(20.dp).background(Color.White, CircleShape),
                        )
                    }
                }
                Text(
                    pose.label,
                    style = MaterialTheme.typography.labelMedium,
                    textAlign = TextAlign.Center,
                )
            }
        }
    }
}

/**
 * The board's axes: the Beetle's, drawn; any other board's, in a line
 * ([AppFeatures.beetleAxesDiagram]).  On the six-face screen, and in a board's
 * settings beside IMU Mounting's nose axis.  iOS twin: BoardAxesView.
 */
@Composable
internal fun BoardAxes(features: AppFeatures) {
    if (features.beetleAxesDiagram) {
        Image(
            painterResource(R.drawable.beetle_board_axes),
            contentDescription = AccelCalReadout.BEETLE_AXES_DESCRIPTION,
            contentScale = ContentScale.FillWidth,
            modifier = Modifier.fillMaxWidth().clip(RoundedCornerShape(8.dp)),
        )
    } else {
        Caption(AccelCalReadout.BOARD_AXES)
    }
}

@Composable
private fun Caption(text: String) {
    Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant)
}

@Composable
private fun MonoCaption(text: String) {
    Text(
        text,
        style = MaterialTheme.typography.bodySmall,
        fontFamily = FontFamily.Monospace,
        color = MaterialTheme.colorScheme.onSurfaceVariant,
    )
}

@Composable
private fun Busy(text: String) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        CircularProgressIndicator(Modifier.size(16.dp), strokeWidth = 2.dp)
        Spacer(Modifier.width(10.dp))
        Text(text, style = MaterialTheme.typography.bodyMedium)
    }
}

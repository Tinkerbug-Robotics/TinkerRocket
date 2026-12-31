package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.content.Context
import android.content.pm.PackageManager
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import androidx.camera.core.Preview
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.selection.selectable
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardActions
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material.icons.Icons
import androidx.compose.material.icons.filled.QrCodeScanner
import androidx.compose.material3.Button
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.Icon
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.RadioButton
import androidx.compose.material3.Surface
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
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.semantics.Role
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.TextRange
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.input.ImeAction
import androidx.compose.ui.text.input.KeyboardCapitalization
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.input.TextFieldValue
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.tinkerbug.tinkerrocket.app.theme.TrShape
import com.tinkerbug.tinkerrocket.protocol.OwnerCode
import com.tinkerbug.tinkerrocket.session.FleetOwner
import com.tinkerbug.tinkerrocket.session.OwnerCodeRequest
import com.tinkerbug.tinkerrocket.session.OwnerCodeUse
import com.tinkerbug.tinkerrocket.session.OwnerCopy
import kotlinx.coroutines.launch
import java.util.concurrent.Executors

/**
 * Where an owner code goes in: typed, pasted or scanned, for a board that
 * "Needs a Code" ([request]) or for later (docs/plans/2157-owner-code.md).  And
 * the way back to a board whose code is lost.  iOS twin: EnterOwnerCodeView.swift.
 * Words: [OwnerCopy].
 */
@Composable
internal fun EnterOwnerCodeDialog(owner: FleetOwner, request: OwnerCodeRequest?, onClose: () -> Unit) {
    var page by rememberSaveable { mutableStateOf(CodePage.ENTER) }
    var typed by rememberSaveable(stateSaver = TextFieldValue.Saver) { mutableStateOf(TextFieldValue()) }
    var from by rememberSaveable { mutableStateOf("") }
    // The board says whose code it has while the page is up: the one it had when
    // the page opened may be old.
    if (request != null) {
        DisposableEffect(request.deviceId) {
            owner.watch(request.deviceId)
            onDispose { owner.stopWatching() }
        }
    }
    FullPage(onClose = { if (page == CodePage.ENTER) onClose() else page = CodePage.ENTER }) {
        when (page) {
            CodePage.ENTER -> EnterPage(
                owner, request, typed, from,
                onTyped = { typed = it }, onFrom = { from = it },
                onScan = { page = CodePage.SCAN }, onLost = { page = CodePage.LOST }, onClose = onClose,
            )
            CodePage.SCAN -> ScanPage(
                onFound = { found ->
                    typed = atEnd(OwnerCode.shown(found.code))
                    found.from?.let { from = it }
                    page = CodePage.ENTER
                },
                onBack = { page = CodePage.ENTER },
            )
            CodePage.LOST -> if (request != null) LostCodePage(owner, request, onBack = { page = CodePage.ENTER })
        }
    }
}

private enum class CodePage { ENTER, SCAN, LOST }

private fun atEnd(text: String) = TextFieldValue(text, TextRange(text.length))

@Composable
private fun EnterPage(
    owner: FleetOwner,
    request: OwnerCodeRequest?,
    typed: TextFieldValue,
    from: String,
    onTyped: (TextFieldValue) -> Unit,
    onFrom: (String) -> Unit,
    onScan: () -> Unit,
    onLost: () -> Unit,
    onClose: () -> Unit,
) {
    var use by rememberSaveable { mutableStateOf(OwnerCodeUse.TODAY) }
    var problem by rememberSaveable { mutableStateOf<String?>(null) }
    var isWorking by remember { mutableStateOf(false) }
    val scope = rememberCoroutineScope()

    fun enter() {
        val code = OwnerCode.parse(typed.text)
        if (code == null) {
            problem = OwnerCopy.INCOMPLETE
            return
        }
        isWorking = true
        scope.launch {
            problem = owner.enterCode(code, use, from, request)
            isWorking = false
            if (problem == null) onClose()
        }
    }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        PageTitle(OwnerCopy.OWNER_CODE, "Cancel", onClose)
        PageCard {
            OutlinedTextField(
                value = typed,
                onValueChange = { new ->
                    // A message that was pasted brings the name of who sent it.
                    OwnerCode.find(new.text)?.from?.let(onFrom)
                    val shown = OwnerCode.typed(new.text)
                    // The dash comes by itself: whoever types goes on behind it.
                    onTyped(
                        if (shown == new.text) new
                        else if (new.selection.end >= new.text.length) atEnd(shown)
                        else new.copy(shown, TextRange(minOf(new.selection.end, shown.length))),
                    )
                    if (new.text != typed.text) problem = null
                },
                modifier = Modifier.fillMaxWidth(),
                label = { Text(OwnerCopy.OWNER_CODE) },
                placeholder = { Text("XXXX-XXXX", fontFamily = FontFamily.Monospace) },
                supportingText = { Text(problem ?: intro(request)) },
                isError = problem != null,
                singleLine = true,
                textStyle = MaterialTheme.typography.titleLarge.copy(fontFamily = FontFamily.Monospace),
                keyboardOptions = KeyboardOptions(
                    capitalization = KeyboardCapitalization.Characters, autoCorrectEnabled = false,
                    keyboardType = KeyboardType.Ascii, imeAction = ImeAction.Done,
                ),
                keyboardActions = KeyboardActions(onDone = { enter() }),
            )
            TextButton(onClick = onScan) {
                Icon(Icons.Filled.QrCodeScanner, contentDescription = null, Modifier.padding(end = 8.dp).size(20.dp))
                Text(OwnerCopy.SCAN_QR)
            }
        }
        PageCard(OwnerCopy.KEEP_HEADER) {
            UseRow(OwnerCopy.TODAY, OwnerCopy.TODAY_NOTE, use == OwnerCodeUse.TODAY) { use = OwnerCodeUse.TODAY }
            UseRow(OwnerCopy.ALWAYS, null, use == OwnerCodeUse.ALWAYS) { use = OwnerCodeUse.ALWAYS }
            UseRow(OwnerCopy.MINE, OwnerCopy.MINE_NOTE, use == OwnerCodeUse.MINE) { use = OwnerCodeUse.MINE }
            if (use != OwnerCodeUse.MINE) {
                OutlinedTextField(
                    value = from,
                    onValueChange = onFrom,
                    modifier = Modifier.fillMaxWidth(),
                    label = { Text(OwnerCopy.FROM_LABEL) },
                    placeholder = { Text(OwnerCopy.FROM_PLACEHOLDER) },
                    singleLine = true,
                )
            }
        }
        Button(
            onClick = ::enter, enabled = typed.text.isNotEmpty() && !isWorking, modifier = Modifier.fillMaxWidth(),
        ) { Text(if (request == null) OwnerCopy.SAVE else OwnerCopy.CONNECT) }
        if (request != null) TextButton(onClick = onLost) { Text(OwnerCopy.LOST_CODE) }
    }
}

private fun intro(request: OwnerCodeRequest?): String =
    if (request?.changed == true) OwnerCopy.changedIntro(request.name) else OwnerCopy.enterIntro(request?.name)

@Composable
private fun PageTitle(title: String, back: String, onBack: () -> Unit) {
    Row(verticalAlignment = Alignment.CenterVertically) {
        TextButton(onClick = onBack) { Text(back) }
        Text(title, style = MaterialTheme.typography.titleLarge)
    }
}

@Composable
private fun UseRow(title: String, note: String?, isPicked: Boolean, onPick: () -> Unit) {
    Row(
        Modifier.fillMaxWidth().selectable(isPicked, role = Role.RadioButton, onClick = onPick)
            .padding(vertical = 6.dp),
        horizontalArrangement = Arrangement.spacedBy(12.dp),
        verticalAlignment = Alignment.CenterVertically,
    ) {
        RadioButton(isPicked, onClick = null)
        TwoLines(title, note)
    }
}

// ── A lost code ──────────────────────────────────────────────────────────

/**
 * A board whose code nobody has: reconnected to its battery, it takes a new
 * owner for two minutes.  The page closes when it has: [FleetOwner] takes the
 * request away.
 */
@Composable
private fun LostCodePage(owner: FleetOwner, request: OwnerCodeRequest, onBack: () -> Unit) {
    DisposableEffect(Unit) {
        owner.resetTakeBack()
        onDispose { owner.resetTakeBack() }
    }
    val seen by owner.watched.collectAsState()
    val takeBack by owner.takeBack.collectAsState()
    val isReady = seen?.let { it.canTakeBack || !it.hasOwner } ?: false
    val isConnecting = takeBack?.state == FleetOwner.TakeBack.State.CONNECTING

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp),
    ) {
        PageTitle(OwnerCopy.LOST_TITLE, "← Back", onBack)
        PageCard {
            Text(OwnerCopy.LOST_INTRO)
            OwnerCopy.lostSteps(request.isBaseStation).forEachIndexed { i, step ->
                Row(
                    Modifier.semantics(mergeDescendants = true) {},
                    horizontalArrangement = Arrangement.spacedBy(8.dp),
                ) {
                    Text("${i + 1}.")
                    Text(step)
                }
            }
            Note(OwnerCopy.LOST_FOOTER)
        }
        Button(
            onClick = { owner.takeBack(request) }, enabled = isReady && !isConnecting,
            modifier = Modifier.fillMaxWidth(),
        ) { Text(OwnerCopy.MAKE_IT_MINE) }
        Row(
            Modifier.semantics(mergeDescendants = true) {},
            horizontalArrangement = Arrangement.spacedBy(8.dp),
            verticalAlignment = Alignment.CenterVertically,
        ) {
            if (!isReady || isConnecting) CircularProgressIndicator(Modifier.size(16.dp), strokeWidth = 2.dp)
            Text(
                when {
                    isConnecting -> OwnerCopy.LOST_CONNECTING
                    isReady -> OwnerCopy.LOST_READY
                    takeBack?.state == FleetOwner.TakeBack.State.TOO_LATE -> OwnerCopy.LOST_TOO_LATE
                    else -> OwnerCopy.LOST_WAITING
                },
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
        }
    }
}

// ── The camera ───────────────────────────────────────────────────────────

/** The camera, until it sees an owner code. */
@Composable
private fun ScanPage(onFound: (OwnerCode.Found) -> Unit, onBack: () -> Unit) {
    val context = LocalContext.current
    var isAllowed by remember {
        mutableStateOf(
            true.takeIf {
                ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) ==
                    PackageManager.PERMISSION_GRANTED
            },
        )
    }
    val ask = rememberLauncherForActivityResult(ActivityResultContracts.RequestPermission()) { isAllowed = it }
    LaunchedEffect(Unit) { if (isAllowed == null) ask.launch(Manifest.permission.CAMERA) }
    var sawOther by remember { mutableStateOf(false) }

    Column(Modifier.fillMaxSize()) {
        Box(Modifier.padding(16.dp)) { PageTitle(OwnerCopy.SCAN_QR, "Cancel", onBack) }
        Box(Modifier.fillMaxSize(), contentAlignment = Alignment.Center) {
            when (isAllowed) {
                null -> Unit   // the phone is asking
                false -> Text(
                    OwnerCopy.CAMERA_OFF, Modifier.padding(16.dp),
                    color = MaterialTheme.colorScheme.onSurfaceVariant, textAlign = TextAlign.Center,
                )
                true -> {
                    QrCamera(
                        onText = { text -> OwnerCode.find(text)?.let(onFound) ?: run { sawOther = true } },
                        onNoCamera = { isAllowed = false },
                    )
                    if (sawOther) {
                        Surface(
                            Modifier.align(Alignment.BottomCenter).padding(16.dp),
                            shape = RoundedCornerShape(TrShape.radiusButton),
                        ) { Text(OwnerCopy.NO_CODE, Modifier.padding(12.dp)) }
                    }
                }
            }
        }
    }
}

@Composable
private fun QrCamera(onText: (String) -> Unit, onNoCamera: () -> Unit) {
    val context = LocalContext.current
    val lifecycle = LocalLifecycleOwner.current
    val camera = remember { QrCameraLink(context, onText, onNoCamera) }
    DisposableEffect(camera) { onDispose { camera.close() } }
    AndroidView(
        factory = { PreviewView(it).also { view -> camera.open(lifecycle, view) } },
        modifier = Modifier.fillMaxSize(),
    )
}

/** The back camera, read for a QR code.  Used on the main thread; the frames are read on one of its own. */
private class QrCameraLink(
    private val context: Context, private val onText: (String) -> Unit, private val onNoCamera: () -> Unit,
) {
    private val main = ContextCompat.getMainExecutor(context)
    private val reader = Executors.newSingleThreadExecutor()
    private val preview = Preview.Builder().build()
    private val frames = ImageAnalysis.Builder().build()
    private var provider: ProcessCameraProvider? = null
    private var isClosed = false

    fun open(lifecycle: LifecycleOwner, view: PreviewView) {
        preview.surfaceProvider = view.surfaceProvider
        frames.setAnalyzer(reader) { frame ->
            val text = frame.use(::read) ?: return@setAnalyzer
            main.execute { if (!isClosed) onText(text) }
        }
        val asked = ProcessCameraProvider.getInstance(context)
        asked.addListener({
            if (isClosed) return@addListener
            try {
                provider = asked.get().also {
                    it.bindToLifecycle(lifecycle, CameraSelector.DEFAULT_BACK_CAMERA, preview, frames)
                }
            } catch (_: Exception) {
                onNoCamera()
            }
        }, main)
    }

    private fun read(frame: ImageProxy): String? {
        val light = frame.planes[0]
        val bytes = ByteArray(light.buffer.remaining()).also(light.buffer::get)
        return QrCode.read(bytes, light.rowStride, frame.width, frame.height)
    }

    fun close() {
        isClosed = true
        provider?.unbind(preview, frames)
        frames.clearAnalyzer()
        reader.shutdown()
    }
}

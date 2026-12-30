package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Button
import androidx.compose.material3.Card
import androidx.compose.material3.DropdownMenu
import androidx.compose.material3.DropdownMenuItem
import androidx.compose.material3.LinearProgressIndicator
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.saveable.rememberSaveable
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.TrTheme
import com.tinkerbug.tinkerrocket.protocol.FrequencyScanSample
import com.tinkerbug.tinkerrocket.session.DeviceSession
import com.tinkerbug.tinkerrocket.session.ScanAnswer
import com.tinkerbug.tinkerrocket.session.ScanChannelPick
import com.tinkerbug.tinkerrocket.session.ScanRange
import com.tinkerbug.tinkerrocket.session.ScanStart
import java.util.Locale

/**
 * Which channels are noisy here, and what to do about it (#2157 `GAP-U21`):
 * the base station goes over its band, and the page leads with the answer
 * ([ScanAnswer]). On a Fixed Channel it offers the quietest one, or another by
 * a tap on its bar or from the list; the base station moves both boards, or
 * neither. The range is filled in from the region ([ScanRange]) and waits under
 * Advanced. iOS twin: `FrequencyScanView`.
 */
@Composable
fun FreqScanScreen(session: DeviceSession, onBack: () -> Unit) {
    val samples by session.scanSamples.collectAsState()
    val scanning by session.isScanning.collectAsState()
    val config by session.rocketConfig.collectAsState()
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()
    val telemetry by session.telemetry.collectAsState()
    // The base station refused the last scan, or nothing came back.
    val problem by session.scanProblem.collectAsState()

    // #150: hopping is what the base station reports; null is not hopping.
    val hopping = config?.loraHopDisabled == false
    val bw = config?.loraBwKHz
    val region = config?.loraRegion
    val current = config?.loraFreqMHz

    // What was typed under Advanced; blank: the region's own.
    var typed by rememberSaveable { mutableStateOf("") }
    var advanced by rememberSaveable { mutableStateOf(false) }
    val usual = ScanRange.of(region, bw, hopping)
    val range = RangeText.parse(typed)?.range ?: usual

    if (advanced) {
        ScanRangePage(
            text = RangeText.parse(typed) ?: RangeText.of(usual),
            isUsual = typed.isEmpty(),
            note = if (hopping || bw == null) null else ScanChannelPick.bandNote(bw, region ?: 0),
            onChange = { typed = it?.packed ?: "" },
            onBack = { advanced = false },
        )
        return
    }

    // The base station hears no rocket while it scans, and refuses a scan
    // during a flight itself (GAP-U18). Asked again with every frame of a
    // heard rocket.
    val startRefusal = remember(connected, rockets) {
        ScanStart.refusal(isConnected = connected, heardInFlight = session.hearsRocketInFlight())
    }
    fun start() = session.startFrequencyScan(
        startMHz = range.startMHz.toFloat(), stopMHz = range.stopMHz.toFloat(),
        // #1054: both are u16 on the wire; clamp here so the frame carries what
        // the field shows.
        stepKHz = range.stepKHz.toInt().coerceIn(0, 65535),
        dwellMs = range.dwellMs.toInt().coerceIn(0, 65535),
    )
    val startOn = range.problem == null && startRefusal == null

    @Composable
    fun WhyNot() {
        (startRefusal?.message ?: range.problem)?.let { ScanProblem(it) }
        problem?.let { ScanProblem(it) }
    }

    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Frequency Scan", style = MaterialTheme.typography.titleLarge)
        }
        val answer = ScanAnswer.of(
            samples, hopping, bw, region, current,
            othersHeard = current != null && ScanChannelPick.sameChannel(current, session.scanOthersOnMHz),
        )
        when {
            scanning -> Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(ScanStart.RUNNING_TITLE, style = MaterialTheme.typography.titleMedium)
                    Text(ScanStart.running(telemetry.bsScanS), style = MaterialTheme.typography.bodyMedium)
                    val done = ScanStart.done(telemetry.bsScanS, range.channels, range.dwellMs)
                    if (done != null) LinearProgressIndicator({ done.toFloat() }, Modifier.fillMaxWidth())
                    else LinearProgressIndicator(Modifier.fillMaxWidth())
                }
            }
            answer == null -> Card {
                Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                    Text(ScanStart.INTRO_TITLE, style = MaterialTheme.typography.titleMedium)
                    Text(
                        ScanStart.intro(range.channels, range.dwellMs),
                        style = MaterialTheme.typography.bodyMedium,
                    )
                    Button(onClick = ::start, enabled = startOn, modifier = Modifier.fillMaxWidth()) { Text("Start Scan") }
                    WhyNot()
                }
            }
            else -> {
                ScanResult(session, answer, samples, hopping, bw, region ?: 0, current)
                OutlinedButton(onClick = ::start, enabled = startOn, modifier = Modifier.fillMaxWidth()) {
                    Text("Scan Again")
                }
                WhyNot()
            }
        }
        Card {
            Box(Modifier.padding(horizontal = 12.dp)) {
                ValueRow("Advanced", range.text, enabled = !scanning) { advanced = true }
            }
        }
    }
}

/** The answer, the chart under it and, on a Fixed Channel, the channels to choose from. */
@Composable
private fun ScanResult(
    session: DeviceSession,
    answer: ScanAnswer,
    samples: List<FrequencyScanSample>,
    hopping: Boolean,
    bw: Float?,
    region: Int,
    current: Float?,
) {
    val tr = TrTheme.colors
    val connected by session.isConnected.collectAsState()
    val rockets by session.remoteRockets.collectAsState()
    val config by session.rocketConfig.collectAsState()
    // Recomputed whenever an input to the decision changes; the roster and
    // readback arrive at ~1 Hz on a live link, which keeps the beacon age fresh.
    val refusal = remember(config, connected, rockets) { session.loraApplyRefusal() }
    // What became of the last change: the base station's readback says.
    val move by session.frequencyMove.collectAsState()
    // The channel the user picked from this scan; null means the one that the
    // answer offers. Keyed on the samples, so every new scan shows its own.
    var pickMHz by remember(samples) { mutableStateOf<Float?>(null) }
    // The frequency the question is about (null = closed), so its text and the
    // command sent cannot disagree.
    var confirmMHz by remember { mutableStateOf<Float?>(null) }

    val offer = if (!hopping && bw != null) ScanChannelPick.choices(samples, bw, region) else emptyList()
    val quietest = if (!hopping && bw != null) ScanChannelPick.recommended(samples, bw, region)?.freqMhz else null
    val picked = if (offer.isEmpty()) null else pickMHz ?: answer.moveToMHz ?: current
    fun isNow(mhz: Float) = ScanChannelPick.sameChannel(mhz, current)

    StatusCard(answer.warns, answer.title, answer.detail) {
        if (picked != null && !isNow(picked)) {
            Button(
                onClick = { confirmMHz = picked },
                enabled = refusal == null && move?.failed != false,
                modifier = Modifier.fillMaxWidth(),
            ) { Text(ScanChannelPick.changeLabel(picked)) }
        }
        val change = move
        when {
            change?.failed == false -> Text(change.text(null), style = MaterialTheme.typography.bodySmall)
            picked == null || isNow(picked) -> Unit
            refusal != null -> Text(refusal.message, style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
            change != null ->
                Text(change.text(current), style = MaterialTheme.typography.bodySmall, color = tr.statusWarn)
        }
    }

    Card {
        Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text(
                "taller = noisier", style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
            )
            ScanChart(
                answer = answer,
                picked = picked?.takeUnless(::isNow),
                now = current.takeIf { !hopping },
                onTapMHz = if (offer.isNotEmpty()) { mhz ->
                    ScanChannelPick.nearest(mhz, offer)?.let { pickMHz = it.freqMhz }
                } else null,
            )
            Row(horizontalArrangement = Arrangement.spacedBy(16.dp)) {
                if (picked != null && !isNow(picked)) Legend(tr.accent, "picked")
                Legend(tr.statusOk, if (hopping) "used" else "quiet")
                Legend(tr.statusWarn, if (hopping) "noisy, skipped" else "noisy")
            }
            if (picked != null) {
                ChannelPicker(
                    channels = (
                        offer.map { it.freqMhz } +
                            listOfNotNull(current).filter { offer.none { s -> isNow(s.freqMhz) } }
                        ).sorted(),
                    picked = picked,
                    row = { mhz ->
                        ScanChannelPick.rowText(
                            mhz, isQuietest = ScanChannelPick.sameChannel(mhz, quietest), isNow = isNow(mhz),
                            isNoisy = offer.any { ScanChannelPick.sameChannel(it.freqMhz, mhz) && answer.isNoisy(it.rssiDbm) },
                        )
                    },
                    onPick = { pickMHz = it },
                )
            }
        }
    }

    confirmMHz?.let { f ->
        AlertDialog(
            onDismissRequest = { confirmMHz = null },
            title = { Text(ScanChannelPick.confirmTitle(f)) },
            text = { Text(ScanChannelPick.CONFIRM_MESSAGE) },
            confirmButton = {
                TextButton(onClick = {
                    confirmMHz = null
                    session.autoApplyFrequency(f)
                }) { Text("Change") }
            },
            dismissButton = { TextButton(onClick = { confirmMHz = null }) { Text("Cancel") } },
        )
    }
}

@Composable
private fun ScanProblem(text: String) =
    Text(text, style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.error)

@Composable
private fun Legend(color: Color, text: String) {
    Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(4.dp)) {
        Box(Modifier.size(10.dp).background(color))
        Text(text, style = MaterialTheme.typography.bodySmall)
    }
}

/** The channels on offer, and the one in use. iOS shows the same rows in a list. */
@Composable
private fun ChannelPicker(channels: List<Float>, picked: Float, row: (Float) -> String, onPick: (Float) -> Unit) {
    var open by remember { mutableStateOf(false) }
    Row(
        Modifier.fillMaxWidth(),
        horizontalArrangement = Arrangement.SpaceBetween,
        verticalAlignment = Alignment.CenterVertically,
    ) {
        Text("Channel")
        Box {
            OutlinedButton(onClick = { open = true }) { Text("${row(picked)} ▾") }
            DropdownMenu(expanded = open, onDismissRequest = { open = false }) {
                channels.forEach { mhz ->
                    DropdownMenuItem(
                        text = { Text((if (ScanChannelPick.sameChannel(mhz, picked)) "✓ " else "   ") + row(mhz)) },
                        onClick = {
                            onPick(mhz)
                            open = false
                        },
                    )
                }
            }
        }
    }
}

/**
 * A bar for each channel, taller where it is noisier: orange is noisy, the
 * picked one is in the accent colour, and "now" stands over the one in use. A
 * tap picks the nearest channel on offer: a bar is 6 dp wide at most, so a
 * direct hit is not required.
 */
@Composable
private fun ScanChart(answer: ScanAnswer, picked: Float?, now: Float?, onTapMHz: ((Double) -> Unit)?) {
    val tr = TrTheme.colors
    val textMeasurer = rememberTextMeasurer()
    val labelColor = MaterialTheme.colorScheme.onSurfaceVariant
    val samples = answer.shown
    if (samples.isEmpty()) return
    val freqLo = samples.first().freqMhz.toDouble()
    val freqHi = samples.last().freqMhz.toDouble()
    val step = if (samples.size > 1) (freqHi - freqLo) / (samples.size - 1) else 1.0
    val lo = freqLo - step / 2
    val span = freqHi - freqLo + step
    val tap = if (onTapMHz != null) {
        Modifier.pointerInput(lo, span, onTapMHz) {
            detectTapGestures { pos -> onTapMHz(lo + pos.x / size.width * span) }
        }
    } else {
        Modifier
    }
    val noisy = samples.count { answer.isNoisy(it.rssiDbm) }
    Canvas(
        Modifier.fillMaxWidth().height(200.dp).then(tap)
            .semantics { contentDescription = "Chart: $noisy of ${samples.size} bars are noisy" },
    ) {
        val top = 16.dp.toPx()
        val plotH = size.height - 32.dp.toPx() - top
        val style = TextStyle(fontSize = 10.sp, color = labelColor)
        fun x(mhz: Double) = ((mhz - lo) / span * size.width).toFloat()
        val barW = minOf(6.dp.toPx(), (step / span * size.width * 0.8).toFloat())
        val nowBar = now?.let { n ->
            samples.minByOrNull { kotlin.math.abs(it.freqMhz - n) }
                ?.takeIf { kotlin.math.abs(it.freqMhz - n) <= step / 2 + 0.0001 }
        }
        for (s in samples) {
            val h = ScanAnswer.barHeight(s.rssiDbm).toFloat() / ScanAnswer.CHART_TOP * plotH
            val left = x(s.freqMhz.toDouble()) - barW / 2
            drawRect(
                color = when {
                    picked != null && ScanChannelPick.sameChannel(s.freqMhz, picked) -> tr.accent
                    answer.isNoisy(s.rssiDbm) -> tr.statusWarn
                    else -> tr.statusOk
                },
                topLeft = Offset(left, top + plotH - h),
                size = Size(barW, h),
            )
        }
        nowBar?.let { bar ->
            // Over the bars beside it too, which may be taller.
            val label = textMeasurer.measure("now", style)
            val left = (x(bar.freqMhz.toDouble()) - label.size.width / 2).coerceIn(0f, size.width - label.size.width)
            val tallest = samples.filter { x(it.freqMhz.toDouble()) in left - barW..left + label.size.width + barW }
                .maxOf { ScanAnswer.barHeight(it.rssiDbm) }
            drawText(
                label,
                topLeft = Offset(left, top + plotH - tallest.toFloat() / ScanAnswer.CHART_TOP * plotH - label.size.height),
            )
        }
        val every = listOf(5.0, 2.0, 1.0, 0.5, 0.2, 0.1, 0.05).firstOrNull { (freqHi - freqLo) / it >= 3 } ?: 0.02
        var tick = kotlin.math.ceil(freqLo / every - 1e-6)
        while (tick * every <= freqHi + 1e-6) {
            val f = tick++ * every
            val label = textMeasurer.measure(ScanRange.mhz(f).removeSuffix(".0"), style)
            drawText(
                label,
                topLeft = Offset(
                    (x(f) - label.size.width / 2).coerceIn(0f, size.width - label.size.width),
                    top + plotH + 2.dp.toPx(),
                ),
            )
        }
        val axis = textMeasurer.measure("Frequency (MHz)", style)
        drawText(axis, topLeft = Offset((size.width - axis.size.width) / 2, size.height - axis.size.height))
    }
}

/** The four fields as they are typed. */
private data class RangeText(val start: String, val stop: String, val step: String, val dwell: String) {
    val packed: String get() = listOf(start, stop, step, dwell).joinToString("|")

    val range: ScanRange
        get() {
            fun number(text: String) = text.trim().replace(',', '.').toDoubleOrNull() ?: 0.0
            return ScanRange(number(start), number(stop), number(step), number(dwell))
        }

    companion object {
        fun parse(packed: String): RangeText? =
            packed.split("|").takeIf { it.size == 4 }?.let { (a, b, c, d) -> RangeText(a, b, c, d) }

        fun of(r: ScanRange): RangeText {
            fun plain(v: Double) = if (v == Math.floor(v)) "%.0f".format(Locale.ROOT, v) else v.toString()
            return RangeText(ScanRange.mhz(r.startMHz), ScanRange.mhz(r.stopMHz), plain(r.stepKHz), plain(r.dwellMs))
        }
    }
}

/** What a scan covers, for who wants to change it: back to the region's own with one tap. */
@Composable
private fun ScanRangePage(
    text: RangeText,
    isUsual: Boolean,
    note: String?,
    onChange: (RangeText?) -> Unit,
    onBack: () -> Unit,
) {
    BackHandler(onBack = onBack)
    val range = text.range
    Column(
        Modifier.fillMaxSize().verticalScroll(rememberScrollState()).padding(16.dp),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text("Advanced", style = MaterialTheme.typography.titleLarge)
        }
        Card {
            Column(Modifier.fillMaxWidth().padding(12.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    RangeField("Start (MHz)", text.start, Modifier.weight(1f)) { onChange(text.copy(start = it)) }
                    RangeField("Stop (MHz)", text.stop, Modifier.weight(1f)) { onChange(text.copy(stop = it)) }
                }
                Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
                    RangeField("Step (kHz)", text.step, Modifier.weight(1f)) { onChange(text.copy(step = it)) }
                    RangeField("Dwell (ms)", text.dwell, Modifier.weight(1f)) { onChange(text.copy(dwell = it)) }
                }
                SummaryRow("Channels", "${range.channels}")
                SummaryRow("Duration", ScanStart.duration(range.channels, range.dwellMs) ?: "—")
                range.problem?.let { ScanProblem(it) }
            }
        }
        note?.let {
            Text(
                it, style = MaterialTheme.typography.bodySmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
                modifier = Modifier.padding(horizontal = 12.dp),
            )
        }
        OutlinedButton(onClick = { onChange(null) }, enabled = !isUsual, modifier = Modifier.fillMaxWidth()) {
            Text(ScanRange.USE_REGIONS)
        }
    }
}

@Composable
private fun RangeField(label: String, value: String, modifier: Modifier, onChange: (String) -> Unit) {
    OutlinedTextField(
        value = value, onValueChange = { onChange(it.replace("|", "")) }, label = { Text(label) },
        singleLine = true, modifier = modifier,
        keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Decimal),
    )
}

package com.tinkerbug.tinkerrocket.app

import androidx.activity.compose.BackHandler
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.detectDragGesturesAfterLongPress
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.horizontalScroll
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.BoxWithConstraints
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.widthIn
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.foundation.layout.heightIn
import androidx.compose.foundation.background
import androidx.compose.foundation.clickable
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.AlertDialog
import androidx.compose.material3.Checkbox
import androidx.compose.material3.CircularProgressIndicator
import androidx.compose.material3.FilterChip
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.material3.TextButton
import androidx.compose.runtime.Composable
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.PathEffect
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.platform.LocalDensity
import androidx.compose.ui.platform.testTag
import androidx.compose.ui.text.TextMeasurer
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.app.theme.LocalUnitSystem
import com.tinkerbug.tinkerrocket.protocol.AppFeatures
import com.tinkerbug.tinkerrocket.protocol.ChartReading
import com.tinkerbug.tinkerrocket.protocol.ChartWindow
import com.tinkerbug.tinkerrocket.protocol.ChartWindow.Domain
import com.tinkerbug.tinkerrocket.protocol.CsvParser
import com.tinkerbug.tinkerrocket.protocol.FlightCsvData
import com.tinkerbug.tinkerrocket.protocol.FlightTimeline
import com.tinkerbug.tinkerrocket.protocol.LttbPoint
import com.tinkerbug.tinkerrocket.session.UnitFormatter
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.delay
import kotlinx.coroutines.withContext
import java.util.Locale
import kotlin.math.max

/**
 * Post-flight data chart — port of iOS FlightChartView on a custom Compose
 * Canvas (plan §1: no chart library — the LTTB/zoom windowing is app-owned
 * and a library's zoom model fights it).  All window math lives in
 * ChartWindow and what is marked in FlightTimeline (:core:protocol); this file
 * is drawing + gestures only.  Pinch zooms about the window center, drag pans,
 * double tap resets, press and hold reads the values under the finger;
 * re-decimation runs debounced after the window settles.
 */

/**
 * Sample-rate ceiling for the on-phone chart (#636).
 *
 * The FC logs the IMU at 1920-3840 Hz; the chart draws ~2000 LTTB points. At
 * 100 Hz a 96-second flight is ~9,600 rows instead of ~500,000 — a ~50x cut in
 * parse work for a preview whose visible output is identical, since LTTB was
 * discarding those samples anyway.
 *
 * Safe to decimate by time because every column in this CSV is forward-filled
 * and every event flag latches (Launch/Apogee/Landed/Pyro all hold once set),
 * so a stride cannot step over an event — it only quantises the transition to
 * 10 ms. The full-rate CSV on disk and in the share sheet is untouched.
 */
private const val PREVIEW_SAMPLE_HZ = 100.0

@Composable
internal fun FlightChartScreen(flight: FlightCache.SavedFlight, onBack: () -> Unit) {
    // To the list or the page it was opened from, wherever that is: from Saved
    // Flights the app was left, and from Files it went to the dashboard
    // (#2157 GAP-E6).
    BackHandler(onBack = onBack)
    // Opened from a flight that has one.
    val csvFile = flight.csv ?: return
    val units = LocalUnitSystem.current
    // The flight's own board decides, not the one connected now.
    val hidden = remember(flight) { AppFeatures(currentEdition, flight.boardFamily).hiddenChartColumns }
    var csvData by remember { mutableStateOf<FlightCsvData?>(null) }
    var error by remember { mutableStateOf<String?>(null) }
    var selected by remember { mutableStateOf<Set<String>>(emptySet()) }
    var showPicker by remember { mutableStateOf(false) }
    var showsEvents by remember { mutableStateOf(true) }
    var timeline by remember { mutableStateOf(FlightTimeline()) }

    // Full-resolution clean series (name → x/y), kept for re-decimation.
    var fullSeries by remember { mutableStateOf<List<FullCol>>(emptyList()) }
    var chartSeries by remember { mutableStateOf<List<Pair<String, List<LttbPoint>>>>(emptyList()) }
    var fullX by remember { mutableStateOf(Domain(0.0, 1.0)) }
    var visibleX by remember { mutableStateOf(Domain(0.0, 1.0)) }
    var showPath by remember { mutableStateOf(false) }

    LaunchedEffect(csvFile) {
        try {
            // #636: stream the file AND cap the sample rate.  readText()
            // materialised the whole CSV as a UTF-16 String — a 72 MB log
            // became a 134 MB allocation and OOM-killed the app before the
            // chart ever drew.
            //
            // Streaming alone fixed the crash but left it unusable: ~3.5
            // minutes to open that file, because the FC logs the IMU at
            // 1920-3840 Hz and every one of ~500k rows was parsed only for
            // LTTB to reduce it to ~2000 points.  This screen is a FIELD
            // PREVIEW — enough to see the shape of a flight on the drive home.
            // Detailed work happens on a PC against the full-rate CSV, which
            // is untouched on disk and in the share sheet.
            val parsed = withContext(Dispatchers.Default) {
                csvFile.useLines { lines ->
                    CsvParser.parse(lines, maxSampleHz = PREVIEW_SAMPLE_HZ)
                }
            }
            timeline = FlightTimeline.of(parsed, flight.figures.burnoutTimeS)
            csvData = parsed
            selected = when {
                parsed.columns.containsKey("Pressure Altitude (m)") -> setOf("Pressure Altitude (m)")
                parsed.columns.containsKey("pressure_alt") -> setOf("pressure_alt")
                else -> emptySet()
            }
        } catch (e: Exception) {
            error = e.message ?: "CSV parse failed"
        }
    }

    // Rebuild full + decimated series when the selection or the units change.
    LaunchedEffect(csvData, selected, units) {
        val data = csvData ?: return@LaunchedEffect
        val timeMs = data.columns["Time (ms)"] ?: data.columns["time_ms"] ?: return@LaunchedEffect
        val zero = timeline.launchS ?: 0.0
        val timeS = timeMs.map { it / 1000.0 - zero }
        val cols = selected.sorted().mapNotNull { name ->
            val values = data.columns[name] ?: return@mapNotNull null
            val x = mutableListOf<Double>()
            val y = mutableListOf<Double>()
            for (i in 0 until minOf(timeS.size, values.size)) {
                if (timeS[i].isFinite() && values[i].isFinite()) {
                    x += timeS[i]
                    y += values[i]
                }
            }
            if (x.isEmpty()) return@mapNotNull null
            // Logs are SI; the units change here, where they are drawn.
            val (label, converted) = UnitFormatter.convertSeries(name, y, units)
            FullCol(label, x, converted)
        }
        fullSeries = cols
        val allMin = cols.mapNotNull { it.x.firstOrNull() }.minOrNull()
        val allMax = cols.mapNotNull { it.x.lastOrNull() }.maxOrNull()
        fullX = if (allMin != null && allMax != null && allMin < allMax) {
            ChartWindow.safeDomain(allMin, allMax)
        } else {
            Domain(0.0, 1.0)
        }
        visibleX = fullX
        chartSeries = cols.map { it.name to ChartWindow.redecimate(it.x, it.y, fullX, MAX_POINTS) }
    }

    // Progressive-LOD re-decimation, debounced until the window settles.
    LaunchedEffect(visibleX) {
        delay(200)
        if (fullSeries.isNotEmpty()) {
            chartSeries = fullSeries.map {
                it.name to ChartWindow.redecimate(it.x, it.y, visibleX, MAX_POINTS)
            }
        }
    }

    Column(Modifier.fillMaxSize()) {
        Row(
            Modifier.fillMaxWidth().padding(horizontal = 8.dp),
            horizontalArrangement = Arrangement.SpaceBetween,
            verticalAlignment = Alignment.CenterVertically,
        ) {
            TextButton(onClick = onBack) { Text("← Back") }
            Text(
                flight.title, Modifier.weight(1f), style = MaterialTheme.typography.titleSmall,
                maxLines = 1, overflow = TextOverflow.Ellipsis,
            )
            Row {
                TextButton(onClick = { showPath = !showPath }) {
                    Text(if (showPath) "Chart" else "Path")
                }
                if (!showPath) {
                    TextButton(onClick = { showPicker = true }) { Text("Columns") }
                }
            }
        }

        if (showPath) {
            // 2D ground track / 3D orbit view (Phase 9). Defaults to 2D —
            // the glanceable answer; 3D is the explore mode.
            var threeD by remember { mutableStateOf(false) }
            Row(Modifier.padding(horizontal = 8.dp)) {
                TextButton(onClick = { threeD = false }) { Text(if (!threeD) "● 2D" else "2D") }
                TextButton(onClick = { threeD = true }) { Text(if (threeD) "● 3D" else "3D") }
            }
            csvData?.let {
                // Each fills what it is given.
                Box(Modifier.weight(1f)) { if (threeD) Trajectory3DCanvas(it) else TrajectoryCanvas(it) }
            }
            // A base station's log with one flight in it has that flight's.
            (flight.radioFlights?.singleOrNull() ?: flight.figures).landing?.let {
                Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(6.dp)) {
                    LandingPosition(it, byRadio = flight.isLoraLog)
                }
            }
            return@Column
        }

        when {
            error != null -> Text(
                error!!,
                color = MaterialTheme.colorScheme.error,
                modifier = Modifier.padding(16.dp),
            )
            csvData == null -> Row(
                Modifier.padding(16.dp),
                horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalAlignment = Alignment.CenterVertically,
            ) {
                CircularProgressIndicator(Modifier.size(22.dp))
                Text("Parsing flight data…")
            }
            chartSeries.isEmpty() -> Column(
                Modifier.fillMaxWidth().padding(24.dp),
                horizontalAlignment = Alignment.CenterHorizontally,
            ) {
                Text("Select a column to plot", style = MaterialTheme.typography.titleMedium)
                TextButton(onClick = { showPicker = true }) { Text("Choose Columns") }
            }
            else -> {
                // Zoom indicator (only when zoomed).
                if (ChartWindow.isZoomed(fullX, visibleX)) {
                    Row(
                        Modifier.fillMaxWidth().padding(horizontal = 12.dp),
                        horizontalArrangement = Arrangement.SpaceBetween,
                        verticalAlignment = Alignment.CenterVertically,
                    ) {
                        Text(
                            "🔍 ${timeline.time(visibleX.lower)} – ${timeline.time(visibleX.upper)}",
                            style = MaterialTheme.typography.labelSmall,
                            color = MaterialTheme.colorScheme.onSurfaceVariant,
                        )
                        TextButton(onClick = { visibleX = fullX }) { Text("Reset") }
                    }
                }
                Row(
                    Modifier.fillMaxWidth().padding(horizontal = 12.dp),
                    horizontalArrangement = Arrangement.SpaceBetween,
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    Text(
                        "Press and hold to read values.",
                        style = MaterialTheme.typography.bodySmall, color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                    if (timeline.events.isNotEmpty()) {
                        FilterChip(showsEvents, { showsEvents = !showsEvents }, { Text("Events") })
                    }
                }
                // Legend
                Row(
                    Modifier.fillMaxWidth().horizontalScroll(rememberScrollState())
                        .padding(horizontal = 12.dp),
                    horizontalArrangement = Arrangement.spacedBy(10.dp),
                    verticalAlignment = Alignment.CenterVertically,
                ) {
                    chartSeries.forEachIndexed { i, (name, _) ->
                        Row(verticalAlignment = Alignment.CenterVertically) {
                            Box(Modifier.size(10.dp).background(SERIES_COLORS[i % SERIES_COLORS.size], CircleShape))
                            Text(
                                " $name",
                                style = MaterialTheme.typography.labelSmall,
                            )
                        }
                    }
                }

                val textMeasurer = rememberTextMeasurer()
                val labelColor = MaterialTheme.colorScheme.onSurfaceVariant
                val gridColor = MaterialTheme.colorScheme.onSurfaceVariant.copy(alpha = 0.2f)
                val cursorColor = MaterialTheme.colorScheme.onSurface
                val density = LocalDensity.current
                val events = if (showsEvents) timeline.events.filter { visibleX.contains(it.timeS) } else emptyList()
                // The time under a held finger.
                var reading by remember { mutableStateOf<Double?>(null) }
                val read = reading?.let { readingAt(it, fullSeries) }

                BoxWithConstraints(Modifier.fillMaxSize().padding(start = 8.dp, end = 8.dp, bottom = 8.dp)) {
                    Canvas(
                        Modifier
                            .fillMaxSize()
                            .testTag("flightChart")
                            .pointerInputTransform(
                                onGesture = { pan, zoom, widthPx ->
                                    var window = visibleX
                                    if (zoom != 1.0f) {
                                        window = ChartWindow.zoomAround(window, fullX, zoom.toDouble())
                                    }
                                    if (pan != 0f && ChartWindow.isZoomed(fullX, window)) {
                                        val effectiveWidth = maxOf(widthPx - with(density) { LEFT_PAD.toPx() }, 1f)
                                        val dataPerPx = window.span / effectiveWidth
                                        window = ChartWindow.pan(window, fullX, -pan * dataPerPx)
                                    }
                                    visibleX = window
                                },
                                onDoubleTap = { visibleX = fullX },
                            )
                            // Last, so that a held finger reads values and doesn't also pan.
                            .pointerInput(Unit) {
                                fun timeAt(x: Float): Double {
                                    val left = LEFT_PAD.toPx()
                                    val fraction = ((x - left) / (size.width - left)).coerceIn(0f, 1f)
                                    return visibleX.lower + visibleX.span * fraction
                                }
                                detectDragGesturesAfterLongPress(
                                    onDragStart = { reading = timeAt(it.x) },
                                    onDragEnd = { reading = null },
                                    onDragCancel = { reading = null },
                                ) { change, _ ->
                                    change.consume()
                                    reading = timeAt(change.position.x)
                                }
                            },
                    ) {
                        val yDomain = ChartWindow.visibleYRange(chartSeries.map { it.second }, visibleX)
                        drawChart(
                            series = chartSeries,
                            xDomain = visibleX,
                            yDomain = yDomain,
                            textMeasurer = textMeasurer,
                            labelColor = labelColor,
                            gridColor = gridColor,
                            axisTitle = timeline.axisTitle,
                            events = events,
                            read = read,
                            cursorColor = cursorColor,
                        )
                    }
                    read?.let {
                        // On the side of the chart the finger isn't on.
                        val onRight = it.timeS > (visibleX.lower + visibleX.upper) / 2
                        ReadingCard(
                            timeline.time(it.timeS, decimals = if (visibleX.span < 5) 2 else 1), it, chartSeries.map { s -> s.first },
                            Modifier
                                .align(if (onRight) Alignment.TopStart else Alignment.TopEnd)
                                .padding(start = LEFT_PAD + 4.dp, top = 4.dp, end = 4.dp)
                                .widthIn(max = maxWidth * 0.7f),
                        )
                    }
                }
            }
        }
    }

    if (showPicker && csvData != null) {
        ColumnPickerDialog(
            data = csvData!!,
            hidden = hidden,
            selected = selected,
            onDismiss = { showPicker = false },
            onChange = { selected = it },
        )
    }
}

private const val MAX_POINTS = 2000

private val SERIES_COLORS = listOf(
    Color(0xFF1E88E5), Color(0xFFD32F2F), Color(0xFF43A047),
    Color(0xFFFB8C00), Color(0xFF8E24AA), Color(0xFF00ACC1),
)

private val LEFT_PAD = 48.dp

private class FullCol(val name: String, val x: List<Double>, val y: List<Double>)

/** What a held finger reads: a time, and the sample of each line closest to it. */
private class Reading(val timeS: Double, val points: List<LttbPoint>)

private fun readingAt(time: Double, series: List<FullCol>): Reading? {
    // The sample closest to the finger, so what it reads is in the log.
    val x = series.firstOrNull()?.x ?: return null
    val t = x[ChartReading.nearest(x, time)]
    return Reading(t, series.map { s -> ChartReading.nearest(s.x, t).let { LttbPoint(s.x[it], s.y[it]) } })
}

@Composable
private fun ReadingCard(time: String, read: Reading, names: List<String>, modifier: Modifier) = Column(
    modifier
        .background(MaterialTheme.colorScheme.surface.copy(alpha = 0.92f), RoundedCornerShape(8.dp))
        .border(1.dp, MaterialTheme.colorScheme.outlineVariant, RoundedCornerShape(8.dp))
        .padding(8.dp),
) {
    Text(time, style = MaterialTheme.typography.labelMedium)
    read.points.zip(names).forEachIndexed { i, (point, name) ->
        Row(verticalAlignment = Alignment.CenterVertically, horizontalArrangement = Arrangement.spacedBy(5.dp)) {
            Box(Modifier.size(7.dp).background(SERIES_COLORS[i % SERIES_COLORS.size], CircleShape))
            Text("${ChartReading.name(name)} ${ChartReading.text(point.y, name)}", style = MaterialTheme.typography.bodySmall)
        }
    }
}

/** Transform (pinch zoom + drag pan) and double-tap-reset gestures. */
private fun Modifier.pointerInputTransform(
    onGesture: (panX: Float, zoom: Float, widthPx: Float) -> Unit,
    onDoubleTap: () -> Unit,
): Modifier = this
    .pointerInput(Unit) {
        detectTapGestures(onDoubleTap = { onDoubleTap() })
    }
    .pointerInput(Unit) {
        detectTransformGestures { _, pan, zoom, _ ->
            onGesture(pan.x, zoom, size.width.toFloat())
        }
    }

// ── Drawing ─────────────────────────────────────────────────────────────

private fun androidx.compose.ui.graphics.drawscope.DrawScope.drawChart(
    series: List<Pair<String, List<LttbPoint>>>,
    xDomain: Domain,
    yDomain: Domain,
    textMeasurer: TextMeasurer,
    labelColor: Color,
    gridColor: Color,
    axisTitle: String,
    events: List<FlightTimeline.Event>,
    read: Reading?,
    cursorColor: Color,
) {
    val labelStyle = TextStyle(fontSize = 9.sp, color = labelColor)
    val leftPad = LEFT_PAD.toPx()
    val plotW = size.width - leftPad
    if (plotW <= 0) return
    fun px(x: Double): Float = leftPad + ((x - xDomain.lower) / xDomain.span * plotW).toFloat()

    // The events' labels stand above the plot, in as many rows as they need.
    val eventLabels = events.map { textMeasurer.measure(it.label, labelStyle) }
    val eventLefts = events.zip(eventLabels) { event, label ->
        (px(event.timeS) - label.size.width / 2).coerceIn(0f, max(size.width - label.size.width, 0f))
    }
    val eventRows = FlightTimeline.rows(
        eventLefts.zip(eventLabels) { left, label -> left.toDouble() to (left + label.size.width).toDouble() },
        gap = 6.dp.toPx().toDouble(),
    )
    val eventRowH = (eventLabels.maxOfOrNull { it.size.height } ?: 0) + 1.dp.toPx()
    val top = ((eventRows.maxOrNull() ?: -1) + 1) * eventRowH

    val title = textMeasurer.measure(axisTitle, labelStyle)
    val plotBottom = size.height - title.size.height * 2 - 6.dp.toPx()
    if (plotBottom <= top) return
    fun py(y: Double): Float = (plotBottom - (y - yDomain.lower) / yDomain.span * (plotBottom - top)).toFloat()
    drawText(title, topLeft = Offset(leftPad + (plotW - title.size.width) / 2, size.height - title.size.height))

    // Grid + labels: 5 x-ticks, 5 y-ticks.
    for (i in 0..4) {
        val xVal = xDomain.lower + xDomain.span * i / 4
        val xPx = px(xVal)
        drawLine(gridColor, Offset(xPx, top), Offset(xPx, plotBottom), strokeWidth = 1f)
        val label = textMeasurer.measure(String.format(Locale.ROOT, "%.1f", xVal), labelStyle)
        drawText(
            label,
            topLeft = Offset(
                (xPx - label.size.width / 2).coerceIn(0f, size.width - label.size.width),
                plotBottom + 4.dp.toPx(),
            ),
        )
        val yVal = yDomain.lower + yDomain.span * i / 4
        val yPx = py(yVal)
        drawLine(gridColor, Offset(leftPad, yPx), Offset(size.width, yPx), strokeWidth = 1f)
        val yLabel = textMeasurer.measure(ChartReading.number(yVal), labelStyle)
        drawText(
            yLabel,
            topLeft = Offset(
                leftPad - yLabel.size.width - 4.dp.toPx(),
                (yPx - yLabel.size.height / 2).coerceIn(0f, size.height - yLabel.size.height),
            ),
        )
    }

    events.forEachIndexed { i, event ->
        drawText(eventLabels[i], topLeft = Offset(eventLefts[i], top - (eventRows[i] + 1) * eventRowH))
        drawLine(
            labelColor, Offset(px(event.timeS), top), Offset(px(event.timeS), plotBottom), strokeWidth = 1.dp.toPx(),
            pathEffect = PathEffect.dashPathEffect(floatArrayOf(4.dp.toPx(), 3.dp.toPx())),
        )
    }

    series.forEachIndexed { idx, (_, points) ->
        if (points.isEmpty()) return@forEachIndexed
        val color = SERIES_COLORS[idx % SERIES_COLORS.size]
        val path = Path()
        var started = false
        for (p in points) {
            val xPx = px(p.x)
            val yPx = py(p.y)
            if (!started) {
                path.moveTo(xPx, yPx)
                started = true
            } else {
                path.lineTo(xPx, yPx)
            }
        }
        drawPath(path, color, style = Stroke(width = 2.dp.toPx()))
        // Point markers only when zoomed in enough that samples matter.
        if (points.size <= 500) {
            for (p in points) {
                drawCircle(color, radius = 2.5.dp.toPx() / 2, center = Offset(px(p.x), py(p.y)))
            }
        }
    }

    if (read != null) {
        drawLine(cursorColor, Offset(px(read.timeS), top), Offset(px(read.timeS), plotBottom), strokeWidth = 1.dp.toPx())
        read.points.forEachIndexed { i, p ->
            drawCircle(SERIES_COLORS[i % SERIES_COLORS.size], radius = 4.5.dp.toPx(), center = Offset(px(p.x), py(p.y)))
        }
    }
}

// ── Column picker ───────────────────────────────────────────────────────

@Composable
private fun ColumnPickerDialog(
    data: FlightCsvData,
    hidden: Set<String>,
    selected: Set<String>,
    onDismiss: () -> Unit,
    onChange: (Set<String>) -> Unit,
) {
    val groups = FlightCsvData.columnGroupsFor(data.headers)
    val plottable = data.headers.filter { it != "Time (ms)" && it != "time_ms" }.toSet() - hidden
    AlertDialog(
        onDismissRequest = onDismiss,
        title = { Text("Columns") },
        text = {
            Column(
                Modifier.fillMaxWidth()
                    .heightIn(max = 420.dp)
                    .verticalScroll(rememberScrollState()),
                verticalArrangement = Arrangement.spacedBy(2.dp),
            ) {
                groups.forEach { group ->
                    val inFile = group.columns.filter { it in plottable }
                    if (inFile.isEmpty()) return@forEach
                    Text(group.name, style = MaterialTheme.typography.titleSmall)
                    inFile.forEach { col ->
                        // Whole row toggles — a checkbox-only hit target is
                        // a thumb-miss on a phone.
                        Row(
                            Modifier.fillMaxWidth().clickable {
                                onChange(if (col in selected) selected - col else selected + col)
                            },
                            verticalAlignment = Alignment.CenterVertically,
                        ) {
                            Checkbox(
                                checked = col in selected,
                                onCheckedChange = { on ->
                                    onChange(if (on) selected + col else selected - col)
                                },
                            )
                            Text(ChartReading.name(col), style = MaterialTheme.typography.bodySmall)
                        }
                    }
                }
            }
        },
        confirmButton = { TextButton(onClick = onDismiss) { Text("Done") } },
    )
}

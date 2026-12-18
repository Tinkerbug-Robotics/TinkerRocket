package com.tinkerbug.tinkerrocket.app

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.isSystemInDarkTheme
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.FlowRow
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.background
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.CornerRadius
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.semantics.clearAndSetSemantics
import androidx.compose.ui.semantics.contentDescription
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.unit.dp
import com.tinkerbug.tinkerrocket.protocol.GnssConstellation
import com.tinkerbug.tinkerrocket.session.GnssSignalHistory

/**
 * The GNSS page's satellites: a row each, strongest first.  The bar, along
 * the row's foot, is its C/N0 now (dB-Hz, full at 55), coloured by
 * constellation; behind it, faint, its trace over the last 60 s (the row's
 * width is the minute, its height 15 to 55 dB-Hz).  The label and the number
 * say which satellite and how strong, so the colour is never the only cue.
 *
 * Colours: the data-viz reference categorical slots in their fixed order, one
 * a constellation ([GnssConstellation]'s order), light and dark each
 * validated against its surface.  Four light steps sit under 3:1 against
 * white, which the row's label and number relieve.
 *
 * iOS twin: GnssSignalBars.
 */
@OptIn(androidx.compose.foundation.layout.ExperimentalLayoutApi::class)
@Composable
fun GnssSignalBars(history: GnssSignalHistory, now: Double, modifier: Modifier = Modifier) {
    val dark = isSystemInDarkTheme()
    Column(modifier, verticalArrangement = Arrangement.spacedBy(6.dp)) {
        FlowRow(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
            history.constellations.forEach { c ->
                Row(verticalAlignment = Alignment.CenterVertically) {
                    Box(
                        Modifier.size(10.dp)
                            .background(GnssBars.color(c, dark), RoundedCornerShape(2.dp)),
                    )
                    Text(
                        " ${c.label}",
                        style = MaterialTheme.typography.labelSmall,
                        color = MaterialTheme.colorScheme.onSurfaceVariant,
                    )
                }
            }
        }
        history.rows.forEach { row ->
            val color = GnssBars.color(row.constellation, dark)
            Row(
                Modifier.fillMaxWidth().clearAndSetSemantics { contentDescription = GnssBars.spoken(row) },
                verticalAlignment = Alignment.CenterVertically,
            ) {
                Text(
                    row.label,
                    Modifier.width(40.dp),
                    style = MaterialTheme.typography.labelMedium,
                    fontFamily = FontFamily.Monospace,
                )
                Text(
                    GnssBars.elevationText(row.elevationDeg),
                    Modifier.width(34.dp).padding(end = 6.dp),
                    style = MaterialTheme.typography.labelSmall,
                    fontFamily = FontFamily.Monospace,
                    textAlign = TextAlign.End,
                    color = MaterialTheme.colorScheme.onSurfaceVariant,
                )
                Canvas(Modifier.weight(1f).height(24.dp)) {
                    val w = size.width
                    val h = size.height
                    val pts = row.trace.map {
                        Offset(
                            (w * GnssBars.traceX(it.t, now)).toFloat(),
                            (h * (1 - GnssBars.traceY(it.cno))).toFloat(),
                        )
                    }
                    if (pts.isNotEmpty()) {
                        val line = Path().apply {
                            moveTo(pts[0].x, pts[0].y)
                            pts.drop(1).forEach { lineTo(it.x, it.y) }
                        }
                        val area = Path().apply {
                            addPath(line)
                            lineTo(pts.last().x, h)
                            lineTo(pts[0].x, h)
                            close()
                        }
                        drawPath(area, color.copy(alpha = 0.14f))
                        drawPath(line, color.copy(alpha = 0.55f), style = Stroke(width = 1.5.dp.toPx()))
                    }
                    if (row.cno > 0) {
                        val bh = 6.dp.toPx()
                        drawRoundRect(
                            color,
                            topLeft = Offset(0f, h - bh),
                            size = Size(maxOf(4.dp.toPx(), (w * GnssBars.fraction(row.cno)).toFloat()), bh),
                            cornerRadius = CornerRadius(3.dp.toPx()),
                        )
                    }
                }
                Text(
                    if (row.cno > 0) "${row.cno}" else "–",
                    Modifier.width(28.dp),
                    style = MaterialTheme.typography.labelMedium,
                    fontFamily = FontFamily.Monospace,
                    textAlign = TextAlign.End,
                    color = if (row.cno > 0) Color.Unspecified else MaterialTheme.colorScheme.onSurfaceVariant,
                )
            }
        }
    }
}

/** The bars' geometry, words and colours, apart from the composable so they can be tested. */
object GnssBars {
    const val FULL_SCALE: Double = 55.0
    const val TRACE_FLOOR: Double = 15.0

    /** The bar's length, 0-1 of the track. */
    fun fraction(cno: Int): Double = (cno / FULL_SCALE).coerceIn(0.0, 1.0)

    /** A sample's place across the track: the window's start at 0, now at 1. */
    fun traceX(t: Double, now: Double): Double =
        (1 - (now - t) / GnssSignalHistory.WINDOW_S).coerceIn(0.0, 1.0)

    /** A sample's height in the track, 0 at TRACE_FLOOR (and below), 1 at FULL_SCALE. */
    fun traceY(cno: Int): Double = ((cno - TRACE_FLOOR) / (FULL_SCALE - TRACE_FLOOR)).coerceIn(0.0, 1.0)

    /** Its angle above the horizon: "67°", "-3°" below it, "–" not yet known. */
    fun elevationText(deg: Int?): String = if (deg == null) "–" else "$deg°"

    fun spoken(row: GnssSignalHistory.Row): String {
        val who = "${row.constellation?.label ?: "Satellite"} ${row.label.drop(1)}"
        val strength = if (row.cno > 0) "$who, ${row.cno} dB-Hz" else "$who, no signal now"
        val deg = row.elevationDeg ?: return strength
        return "$strength, $deg degrees above the horizon"
    }

    /** The constellation's colour, light or dark with the screen. */
    fun color(c: GnssConstellation?, dark: Boolean): Color {
        val (light, darkV) = when (c) {
            GnssConstellation.GPS -> 0x257DE0 to 0x338CED
            GnssConstellation.GALILEO -> 0xF47230 to 0xE76624
            GnssConstellation.BEIDOU -> 0x00B894 to 0x00A888
            GnssConstellation.GLONASS -> 0xF2A600 to 0xD28E05
            GnssConstellation.QZSS -> 0xEE7FAC to 0xE24D8B
            GnssConstellation.SBAS -> 0x008A17 to 0x0AAC23
            GnssConstellation.NAVIC -> 0x6A4CE2 to 0x9887EF
            null -> return Color(0xFF8E8E93)
        }
        return Color(0xFF000000 or (if (dark) darkV else light).toLong())
    }
}

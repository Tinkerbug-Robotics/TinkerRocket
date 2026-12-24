package com.tinkerbug.tinkerrocket.app

import android.graphics.BitmapFactory
import androidx.compose.foundation.Canvas
import androidx.compose.foundation.gestures.detectTapGestures
import androidx.compose.foundation.gestures.detectTransformGestures
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.material3.MaterialTheme
import androidx.compose.runtime.Composable
import androidx.compose.runtime.compositionLocalOf
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableDoubleStateOf
import androidx.compose.runtime.produceState
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.geometry.Rect
import androidx.compose.ui.geometry.Size
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.ImageBitmap
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.asAndroidBitmap
import androidx.compose.ui.graphics.asImageBitmap
import androidx.compose.ui.graphics.drawscope.drawIntoCanvas
import androidx.compose.ui.graphics.nativeCanvas
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.TextStyle
import androidx.compose.ui.text.drawText
import androidx.compose.ui.text.rememberTextMeasurer
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.tinkerbug.tinkerrocket.maps.OfflineTileCache
import com.tinkerbug.tinkerrocket.maps.SceneGroundTexture
import com.tinkerbug.tinkerrocket.protocol.FlightCsvData
import com.tinkerbug.tinkerrocket.protocol.Trajectory3D
import com.tinkerbug.tinkerrocket.protocol.Trajectory3D.V3
import com.tinkerbug.tinkerrocket.protocol.firstGnssFix
import com.tinkerbug.tinkerrocket.session.FlightStabilizationResult
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.floor
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.withContext
import com.tinkerbug.tinkerrocket.protocol.flightTracks
import java.util.Locale

/**
 * The offline tile cache the 3D scenes read their ground texture through
 * (#1092 item 1).  Provided at the app root; null (previews, tests) simply
 * leaves the wireframe grid.
 */
val LocalOfflineTileCache = compositionLocalOf<OfflineTileCache?> { null }

/**
 * Satellite imagery under a scene's ground plane: the decoded USGS export and
 * the square it covers, `halfM` metres either side of `centre` (E/N; U is the
 * scene's ground level).  The image's top row is the north edge.
 */
internal class GroundTexture(val bitmap: ImageBitmap, val centre: V3, val halfM: Double)

/**
 * The ground texture for a scene, cache-first then network, decoded off the
 * main thread — iOS `SceneGroundTexture.apply`.  Null until it arrives, and
 * null for good when there is no cache, no reference fix, or no imagery
 * (offline and never cached; outside USGS coverage), in which case the scene
 * keeps its grid.
 */
@Composable
internal fun rememberGroundTexture(
    cache: OfflineTileCache?,
    refLat: Double?,
    refLon: Double?,
    extent: Double,
    centre: V3?,
): GroundTexture? {
    if (cache == null || refLat == null || refLon == null || centre == null) return null
    val req = remember(refLat, refLon, extent) { SceneGroundTexture.request(refLat, refLon, extent) }
        ?: return null
    val bitmap by produceState<ImageBitmap?>(initialValue = null, key1 = req.cacheKey) {
        value = withContext(Dispatchers.IO) {
            SceneGroundTexture.load(cache, req)?.let { bytes ->
                BitmapFactory.decodeByteArray(bytes, 0, bytes.size)?.asImageBitmap()
            }
        }
    }
    return bitmap?.let { GroundTexture(it, centre, req.halfM) }
}

/** Mesh subdivisions per side for the textured ground: enough that the
 *  per-triangle affine fill reads as a perspective plane at any orbit. */
private const val GROUND_MESH_N = 12

/**
 * The ONE shared orbit-camera scene (plan §1: all SceneKit views project to
 * Compose Canvas through a single component).  Consumers: the 3D flight
 * trajectory (EKF track) and DriftCast 3D (planned descent).  All camera and
 * projection math is [Trajectory3D] in `:core:protocol`, where the axis
 * conventions are pinned by tests — a mirrored scene looks plausible, which
 * is exactly why the math doesn't live in this file.
 *
 * Gestures: one-finger drag orbits (pitch clamped 5°–85°), pinch zooms
 * (0.3×–8× extent), double-tap resets to the iOS-parity initial framing
 * (broadside to the main displacement, 1.8× extent, 15° elevation).
 */
internal data class SceneMarker(
    val pos: V3,
    val color: Color,
    val label: String,
    val sublabel: String? = null,
    val radiusDp: Double = 5.0,
)

internal data class SceneLine(
    val a: V3,
    val b: V3,
    val color: Color,
    val widthDp: Double = 1.5,
)

@Composable
internal fun OrbitSceneCanvas(
    track: List<V3>,
    trackColor: (Float) -> Color,
    markers: List<SceneMarker>,
    extraLines: List<SceneLine> = emptyList(),
    /** Included in framing (extent + camera) but NOT drawn as track — e.g.
     *  the launch pad when the drawn track is only the descent. */
    frameAlso: List<V3> = emptyList(),
    emptyMessage: String = "No track data",
    /** Satellite imagery under the scene; null keeps the wireframe grid (#1092 item 1). */
    ground: GroundTexture? = null,
) {
    val framing = remember(track, frameAlso) { track + frameAlso }
    val initial = remember(framing) { Trajectory3D.initialCamera(framing) }
    var yaw by remember(framing) { mutableDoubleStateOf(initial.yawRad) }
    var pitch by remember(framing) { mutableDoubleStateOf(initial.pitchRad) }
    var dist by remember(framing) { mutableDoubleStateOf(initial.distance) }

    val extent = remember(framing) { Trajectory3D.extent(framing) }
    val textMeasurer = rememberTextMeasurer()
    val labelColor = MaterialTheme.colorScheme.onSurfaceVariant
    val gridColor = MaterialTheme.colorScheme.onSurfaceVariant.copy(alpha = 0.25f)
    val meshPaint = remember { android.graphics.Paint().apply { isFilterBitmap = true } }

    Canvas(
        Modifier
            .fillMaxSize()
            .pointerInput(track) {
                detectTransformGestures { _, pan, zoom, _ ->
                    yaw -= pan.x * 0.006
                    pitch = (pitch + pan.y * 0.006)
                        .coerceIn(Math.toRadians(5.0), Math.toRadians(85.0))
                    if (zoom != 0f) {
                        dist = (dist / zoom).coerceIn(extent * 0.3, extent * 8.0)
                    }
                }
            }
            .pointerInput(track) {
                detectTapGestures(onDoubleTap = {
                    yaw = initial.yawRad
                    pitch = initial.pitchRad
                    dist = initial.distance
                })
            },
    ) {
        if (track.size < 2) {
            val msg = textMeasurer.measure(
                emptyMessage,
                TextStyle(fontSize = 12.sp, color = labelColor),
            )
            drawText(msg, topLeft = Offset((size.width - msg.size.width) / 2, size.height / 2))
            return@Canvas
        }

        val cam = initial.copy(yawRad = yaw, pitchRad = pitch, distance = dist)
        val w = size.width.toDouble()
        val h = size.height.toDouble()
        fun proj(p: V3): Trajectory3D.Projected? = Trajectory3D.project(p, cam, w, h)
        fun Trajectory3D.Projected.o() = Offset(x.toFloat(), y.toFloat())

        val groundU = framing.minOf { it.u }

        // ── Ground imagery (#1092 item 1) ────────────────────────────────
        // The export covers halfM either side of its reference point, so the
        // quad goes exactly there — not stretched over the grid's square,
        // which is centred on the camera target instead.  Drawn as an N×N
        // bitmap mesh whose vertices are the projected ENU grid: each
        // triangle is filled affinely, so with enough of them the plane reads
        // as perspective.  If any vertex projects behind the camera the whole
        // quad is skipped for that frame and the grid stands in; the same
        // culling the grid lines do per line.
        var imageryDrawn = false
        ground?.let { gt ->
            val n = GROUND_MESH_N
            val verts = FloatArray((n + 1) * (n + 1) * 2)
            var ok = true
            rows@ for (row in 0..n) {
                val north = gt.centre.n + gt.halfM - 2.0 * gt.halfM * row / n   // image row 0 = north
                for (col in 0..n) {
                    val east = gt.centre.e - gt.halfM + 2.0 * gt.halfM * col / n
                    val p = proj(V3(east, north, groundU))
                    if (p == null) { ok = false; break@rows }
                    val k = (row * (n + 1) + col) * 2
                    verts[k] = p.x.toFloat()
                    verts[k + 1] = p.y.toFloat()
                }
            }
            if (ok) {
                drawIntoCanvas { canvas ->
                    canvas.nativeCanvas.drawBitmapMesh(
                        gt.bitmap.asAndroidBitmap(), n, n, verts, 0, null, 0, meshPaint,
                    )
                }
                imageryDrawn = true
            }
        }

        // ── Ground grid ──────────────────────────────────────────────────
        // Only without imagery: iOS removes its grid node once the texture
        // is on, and lines over satellite imagery are clutter, not reference.
        val spacing = Trajectory3D.niceGridSpacing(extent)
        val half = extent * 1.5
        val c = cam.center
        val lines = mutableListOf<Pair<V3, V3>>()
        var g = floor((c.e - half) / spacing) * spacing
        while (g <= ceil((c.e + half) / spacing) * spacing) {
            lines.add(V3(g, c.n - half, groundU) to V3(g, c.n + half, groundU))
            g += spacing
        }
        g = floor((c.n - half) / spacing) * spacing
        while (g <= ceil((c.n + half) / spacing) * spacing) {
            lines.add(V3(c.e - half, g, groundU) to V3(c.e + half, g, groundU))
            g += spacing
        }
        if (!imageryDrawn) {
            for ((a, b) in lines) {
                val pa = proj(a) ?: continue
                val pb = proj(b) ?: continue
                drawLine(gridColor, pa.o(), pb.o(), strokeWidth = 1f)
            }
        }

        // ── Extra lines (boost/drop) under the track ─────────────────────
        for (l in extraLines) {
            val pa = proj(l.a) ?: continue
            val pb = proj(l.b) ?: continue
            drawLine(l.color, pa.o(), pb.o(), strokeWidth = l.widthDp.dp.toPx())
        }

        // ── Track, painter-sorted far→near ───────────────────────────────
        val minU = track.minOf { it.u }
        val maxU = track.maxOf { it.u }
        val uSpan = (maxU - minU).coerceAtLeast(1e-6)
        data class Seg(val a: Offset, val b: Offset, val t: Float, val depth: Double)
        val segs = mutableListOf<Seg>()
        var prev: Trajectory3D.Projected? = proj(track[0])
        for (i in 1 until track.size) {
            val cur = proj(track[i])
            val p0 = prev
            prev = cur
            if (p0 == null || cur == null) continue   // culled vertex splits the line
            val midU = (track[i - 1].u + track[i].u) / 2
            segs.add(Seg(
                p0.o(), cur.o(),
                ((midU - minU) / uSpan).toFloat().coerceIn(0f, 1f),
                (p0.depth + cur.depth) / 2,
            ))
        }
        segs.sortByDescending { it.depth }
        for (s in segs) {
            drawLine(
                trackColor(s.t), s.a, s.b,
                strokeWidth = 3.dp.toPx(), cap = StrokeCap.Round,
            )
        }

        // ── Markers + labels ─────────────────────────────────────────────
        // Labels stack instead of overprinting.  Two markers at the same spot
        // used to stamp their text at the same pixel, and "Launch Pad" over
        // "Landing" renders as unreadable mush.  That is not an edge case
        // here: a reverse drift cast lands you where you launched, so the two
        // coincide on every normal run, and a bench log or a pad abort does
        // the same to Apogee/Landing on the flight trajectory.
        val placed = mutableListOf<Rect>()
        fun place(candidate: Rect): Rect {
            var r = candidate
            val step = r.height + 2.dp.toPx()
            // Walk upward until clear.  Bounded: markers are few, and running
            // off the top is better than an illegible pile.
            var guard = 0
            while (placed.any { it.overlaps(r) } && guard++ < markers.size * 2) {
                r = r.translate(0f, -step)
            }
            placed += r
            return r
        }

        for (m in markers) {
            val pp = proj(m.pos) ?: continue
            val r = m.radiusDp.dp.toPx()
            drawCircle(m.color, r, pp.o())
            val t = textMeasurer.measure(m.label, TextStyle(fontSize = 11.sp, color = labelColor))
            val slot = place(
                Rect(
                    Offset(pp.x.toFloat() - t.size.width / 2, pp.y.toFloat() - r - t.size.height - 2),
                    Size(t.size.width.toFloat(), t.size.height.toFloat()),
                ),
            )
            drawText(t, topLeft = slot.topLeft)
            m.sublabel?.let { sub ->
                val st = textMeasurer.measure(sub, TextStyle(fontSize = 10.sp, color = labelColor))
                val subSlot = place(
                    Rect(
                        Offset(pp.x.toFloat() - st.size.width / 2, pp.y.toFloat() + 8.dp.toPx()),
                        Size(st.size.width.toFloat(), st.size.height.toFloat()),
                    ),
                )
                drawText(st, topLeft = subSlot.topLeft)
            }
        }

        // Hint + north cue.
        val hint = textMeasurer.measure(
            "drag to orbit · pinch to zoom · double-tap to reset",
            TextStyle(fontSize = 10.sp, color = labelColor),
        )
        drawText(hint, topLeft = Offset(8.dp.toPx(), size.height - hint.size.height - 6.dp.toPx()))
        val north = proj(V3(c.e, c.n + extent * 1.4, groundU))
        north?.let {
            val nl = textMeasurer.measure("N", TextStyle(fontSize = 12.sp, color = labelColor))
            drawText(nl, topLeft = Offset(it.x.toFloat() - nl.size.width / 2, it.y.toFloat() - nl.size.height / 2))
        }
    }
}

// ── Flight-trajectory wrapper (EKF track from the CSV) ───────────────────

@Composable
fun Trajectory3DCanvas(data: FlightCsvData) {
    val tileCache = LocalOfflineTileCache.current
    val tracks = remember(data) { flightTracks(data) }
    val track = remember(tracks) {
        Trajectory3D.downsample(tracks.primary, 700)
    }
    // The other solution, drawn as a muted polyline beside the primary
    // (#838 item 3).  Downsampled harder than the primary: it is context, and
    // every point costs a SceneLine.  Empty on a base-station LoRa log, where
    // the GNSS track IS the primary — drawing it twice would just thicken it.
    val secondary = remember(tracks) {
        if (tracks.ekf.size >= 2 && tracks.gnss.size >= 2) {
            Trajectory3D.downsample(tracks.gnss, 250)
        } else {
            emptyList()
        }
    }
    val lm = remember(track) { Trajectory3D.landmarks(track) }
    val groundU = remember(track) { track.minOfOrNull { it.u } ?: 0.0 }

    val markers = lm?.let {
        listOf(
            SceneMarker(it.launch, Color(0xFFFF6B6B), "Launch"),
            SceneMarker(it.landing, Color(0xFF52CF66), "Landing"),
            SceneMarker(
                it.apogee, Color(0xFF4DABF7), "Apogee",
                sublabel = String.format(Locale.ROOT, "%.0f m AGL", it.apogee.u - groundU), radiusDp = 6.0,
            ),
        )
    } ?: emptyList()
    val extra = buildList {
        lm?.let {
            add(SceneLine(
                it.apogee, V3(it.apogee.e, it.apogee.n, groundU),
                Color(0xFF4DABF7).copy(alpha = 0.25f),
            ))
        }
        // The GNSS solution.  Grey and thin against the altitude-ramped
        // primary: present, clearly secondary, and impossible to mistake for
        // the same line.  #741 measured the two landing 81 m apart on the
        // CENJARS flight, and that was invisible until both were on one view.
        for (i in 1 until secondary.size) {
            add(SceneLine(
                secondary[i - 1], secondary[i],
                Color(0xFF8C8C8C).copy(alpha = 0.7f), widthDp = 1.5,
            ))
        }
    }
    val secondaryMarkers = if (secondary.isEmpty()) emptyList() else listOf(
        SceneMarker(secondary.last(), Color(0xFF8C8C8C), "GNSS landing", radiusDp = 5.0),
    )

    // #1092 item 1: the ground texture is centred on the log's first fix —
    // iOS `trackPoints.first` — whose ENU twin is the GNSS track's first
    // point (gnssTrack anchors it there).  The extent is the one the scene
    // frames with, so the export covers what the grid would have.
    val fix = remember(data) { firstGnssFix(data) }
    val fixEnu = remember(tracks) { tracks.gnss.firstOrNull() }
    val sceneExtent = remember(track, secondary) { Trajectory3D.extent(track + secondary) }
    val ground = rememberGroundTexture(tileCache, fix?.lat, fix?.lon, sceneExtent, fixEnu)

    OrbitSceneCanvas(
        track = track,
        trackColor = ::trajectoryAltitudeColor,
        markers = markers + secondaryMarkers,
        extraLines = extra,
        // Framing must cover both or the secondary runs off the edge.
        frameAlso = secondary,
        // Was "No EKF position data in this log" — true of every base-station
        // LoRa log, and useless: those carry a perfectly good lat/lon track.
        emptyMessage = "No position data in this log",
        ground = ground,
    )
}

// ── DriftCast wrapper (planned descent from the flight stabilization result) ─────────

/**
 * DriftCast 3D (Phase 9, iOS `Trajectory3DView` port): launch pad, the
 * apogee flight stabilization point with its AGL callout, the wind-driven descent track
 * (purple, constant color — altitude is not the story here, the wind path
 * is), the straight boost line, and the verified landing.  Coordinates are
 * local ENU meters around the launch pad, same earth model as the planner's
 * own forwardProject.
 */
@Composable
fun DriftCast3DCanvas(r: FlightStabilizationResult) {
    val apogeeM = r.apogeeFt * 0.3048
    fun enu(lat: Double, lon: Double, altM: Double): V3 {
        val rad = Math.PI / 180.0
        val earth = 6_371_000.0
        return V3(
            earth * cos(r.launchLat * rad) * (lon - r.launchLon) * rad,
            earth * (lat - r.launchLat) * rad,
            altM,
        )
    }

    val track = remember(r) {
        r.descentTrack.map { enu(it.lat, it.lon, it.altAglFt * 0.3048) }
    }
    val launch = V3(0.0, 0.0, 0.0)
    val flightStabilization = enu(r.flightStabilizationLat, r.flightStabilizationLon, apogeeM)
    val landing = enu(r.forwardLandingLat, r.forwardLandingLon, 0.0)

    // #1092 item 1: imagery centred on the pad, which is the ENU origin here.
    val tileCache = LocalOfflineTileCache.current
    val sceneExtent = remember(track) { Trajectory3D.extent(track + launch) }
    val ground = rememberGroundTexture(tileCache, r.launchLat, r.launchLon, sceneExtent, launch)

    OrbitSceneCanvas(
        track = track,                 // descent only — purple
        frameAlso = listOf(launch),    // pad frames the scene, boost is an extraLine
        trackColor = { Color(0xFF9775FA) },
        markers = listOf(
            SceneMarker(launch, Color(0xFFFF6B6B), "Launch Pad"),
            SceneMarker(landing, Color(0xFF52CF66), "Landing"),
            SceneMarker(
                flightStabilization, Color(0xFF4DABF7), "Flight Stabilization",
                sublabel = String.format(Locale.ROOT, "%.0f m AGL", apogeeM), radiusDp = 6.0,
            ),
        ),
        extraLines = listOf(
            SceneLine(launch, flightStabilization, Color(0xFF4DABF7).copy(alpha = 0.5f), widthDp = 2.0),
            SceneLine(flightStabilization, V3(flightStabilization.e, flightStabilization.n, 0.0),
                Color(0xFF4DABF7).copy(alpha = 0.25f), widthDp = 1.0),
        ),
        emptyMessage = "No descent track",
        ground = ground,
    )
}

/** Blue ground → red apogee, shared with the 2D track. */
internal fun trajectoryAltitudeColor(t: Float): Color = Color(
    red = 0.12f + (0.90f - 0.12f) * t,
    green = 0.53f + (0.22f - 0.53f) * t,
    blue = 0.90f + (0.21f - 0.90f) * t,
    alpha = 1f,
)


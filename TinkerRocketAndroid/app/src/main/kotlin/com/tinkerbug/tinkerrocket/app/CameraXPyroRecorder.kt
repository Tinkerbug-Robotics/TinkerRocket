package com.tinkerbug.tinkerrocket.app

import android.Manifest
import android.annotation.SuppressLint
import android.content.ContentValues
import android.content.Context
import android.content.pm.PackageManager
import android.net.Uri
import android.provider.MediaStore
import android.util.Log
import android.util.Range
import androidx.camera.core.CameraSelector
import androidx.camera.core.DynamicRange
import androidx.camera.core.ExperimentalSessionConfig
import androidx.camera.core.Preview
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.video.ExperimentalHighSpeedVideo
import androidx.camera.video.FallbackStrategy
import androidx.camera.video.HighSpeedVideoSessionConfig
import androidx.camera.video.MediaStoreOutputOptions
import androidx.camera.video.Quality
import androidx.camera.video.QualitySelector
import androidx.camera.video.Recorder
import androidx.camera.video.Recording
import androidx.camera.video.VideoCapture
import androidx.camera.video.VideoRecordEvent
import androidx.camera.view.PreviewView
import androidx.core.content.ContextCompat
import androidx.lifecycle.LifecycleOwner
import com.tinkerbug.tinkerrocket.session.PyroTestRecorder
import com.tinkerbug.tinkerrocket.session.RecordingEnd
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale

/**
 * The pyro test fire's camera (#1673; iOS `SlowMoCameraManager`): the back
 * camera's preview behind the countdown, and the clip [PyroTestFire] starts
 * at T-5, saved to Movies/TinkerRocket.
 *
 * Slow motion where the phone has a high-speed video mode: the fastest frame
 * rate it offers there (the Pixel 8: 240 fps), recorded to play back slowed
 * down.  Otherwise the best normal frame rate.  No audio: the clip needs only
 * the CAMERA permission, and a high-speed session records none anyway.
 *
 * Everything runs on the main thread.  [bind] after camera access is granted;
 * [unbind] when the screen goes away, after the test has stopped its clip.
 */
internal class CameraXPyroRecorder(
    private val context: Context,
    private val channel: Int,
) : PyroTestRecorder {

    /** How the bound camera records, for the screen's REC line; null before [bind] lands. */
    data class Mode(val fps: Int, val slowMotion: Boolean)

    /** Called on the main thread when the camera is bound (with its mode) or fails to bind (null). */
    var onBound: (Mode?) -> Unit = {}

    var mode: Mode? = null
        private set

    private var provider: ProcessCameraProvider? = null
    private var videoCapture: VideoCapture<Recorder>? = null
    private var recording: Recording? = null
    private var released = false

    /** How the picture is turned on the screen ([android.view.Display.getRotation]); null until the screen says. */
    private var pictureTurned: Int? = null
    private val main = ContextCompat.getMainExecutor(context)

    /** Bind the back camera to [owner] with its preview in [previewView]. */
    fun bind(owner: LifecycleOwner, previewView: PreviewView) {
        val future = ProcessCameraProvider.getInstance(context)
        future.addListener({
            if (released) return@addListener
            val p = try {
                future.get()
            } catch (e: Exception) {
                Log.w(TAG, "camera provider unavailable", e)
                onBound(null)
                return@addListener
            }
            provider = p
            mode = try {
                bindHighSpeed(p, owner, previewView) ?: bindNormal(p, owner, previewView)
            } catch (e: Exception) {
                Log.w(TAG, "camera bind failed", e)
                null
            }
            writeUpright()
            onBound(mode)
        }, main)
    }

    /**
     * How the picture is turned on the screen now ([android.view.Display.getRotation]).
     * The camera writes a clip for the way the phone was held when it was
     * bound, and a turned phone no longer builds the screen, and with it the
     * camera, anew (#2157 GAP-E4): the next clip is written for [rotation].
     * One that is running keeps the way it started with.
     */
    fun pictureIs(rotation: Int) {
        pictureTurned = rotation
        writeUpright()
    }

    private fun writeUpright() {
        val rotation = pictureTurned ?: return
        if (recording != null) return
        try {
            videoCapture?.targetRotation = rotation
        } catch (e: Exception) {
            Log.w(TAG, "the clip keeps the way up it had", e)
        }
    }

    /** Let the camera go; a clip still running ends here (stop it first). */
    fun unbind() {
        released = true
        provider?.unbindAll()
        provider = null
        videoCapture = null
        mode = null
    }

    @SuppressLint("MissingPermission")   // checked just above the recording
    override fun start(onEnd: (RecordingEnd) -> Unit): Boolean {
        val vc = videoCapture ?: return false
        if (recording != null) return false
        if (ContextCompat.checkSelfPermission(context, Manifest.permission.CAMERA) !=
            PackageManager.PERMISSION_GRANTED
        ) {
            return false
        }
        val stamp = SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(Date())
        val name = "TinkerRocket_pyro_CH${channel}_$stamp.mp4"
        val values = ContentValues().apply {
            put(MediaStore.Video.Media.DISPLAY_NAME, name)
            put(MediaStore.Video.Media.MIME_TYPE, "video/mp4")
            put(MediaStore.Video.Media.RELATIVE_PATH, MOVIES_DIR)
        }
        val output = MediaStoreOutputOptions.Builder(
            context.contentResolver,
            MediaStore.Video.Media.EXTERNAL_CONTENT_URI,
        ).setContentValues(values).build()
        recording = try {
            vc.output.prepareRecording(context, output).start(main) { event ->
                if (event !is VideoRecordEvent.Finalize) return@start
                recording = null
                writeUpright()   // the phone may have been turned meanwhile
                onEnd(endOf(event, name))
            }
        } catch (e: Exception) {
            Log.w(TAG, "recording did not start", e)
            return false
        }
        return true
    }

    override fun stop() {
        recording?.stop()
    }

    /**
     * High speed, if the phone has it: the fastest range its high-speed mode
     * offers with the preview, recorded slowed down.  Null when it has none
     * or the bind fails (then the normal mode is tried).
     */
    @OptIn(ExperimentalHighSpeedVideo::class, ExperimentalSessionConfig::class)
    private fun bindHighSpeed(p: ProcessCameraProvider, owner: LifecycleOwner, view: PreviewView): Mode? {
        val info = p.getCameraInfo(CameraSelector.DEFAULT_BACK_CAMERA)
        val caps = Recorder.getHighSpeedVideoCapabilities(info) ?: return null
        val qualities = caps.getSupportedQualities(DynamicRange.SDR)
        if (qualities.isEmpty()) return null
        // FHD where the mode has it: the test needs detail more than 4K's frame size.
        val quality = listOf(Quality.FHD, Quality.HD).firstOrNull { it in qualities } ?: qualities.first()
        val recorder = Recorder.Builder().setQualitySelector(QualitySelector.from(quality)).build()
        val vc = VideoCapture.withOutput(recorder)
        val preview = Preview.Builder().build().also { it.surfaceProvider = view.surfaceProvider }
        val ranges = info.getSupportedFrameRateRanges(HighSpeedVideoSessionConfig(vc, preview))
        val best = ranges.maxWithOrNull(compareBy<Range<Int>>({ it.upper }, { it.lower })) ?: return null
        return try {
            p.unbindAll()
            p.bindToLifecycle(
                owner,
                CameraSelector.DEFAULT_BACK_CAMERA,
                HighSpeedVideoSessionConfig(vc, preview, best, isSlowMotionEnabled = true),
            )
            videoCapture = vc
            Mode(best.upper, slowMotion = true)
        } catch (e: Exception) {
            Log.w(TAG, "high-speed bind failed; normal frame rate", e)
            p.unbindAll()
            null
        }
    }

    /** The normal mode: FHD (or the nearest) at the fastest fixed frame rate the camera offers. */
    private fun bindNormal(p: ProcessCameraProvider, owner: LifecycleOwner, view: PreviewView): Mode {
        val info = p.getCameraInfo(CameraSelector.DEFAULT_BACK_CAMERA)
        val fixed = info.supportedFrameRateRanges.filter { it.lower == it.upper }.maxByOrNull { it.upper }
        val selector = QualitySelector.from(Quality.FHD, FallbackStrategy.lowerQualityOrHigherThan(Quality.FHD))
        fun attempt(range: Range<Int>?): Mode {
            val recorder = Recorder.Builder().setQualitySelector(selector).build()
            val builder = VideoCapture.Builder(recorder)
            if (range != null) builder.setTargetFrameRate(range)
            val vc = builder.build()
            val preview = Preview.Builder().build().also { it.surfaceProvider = view.surfaceProvider }
            p.unbindAll()
            p.bindToLifecycle(owner, CameraSelector.DEFAULT_BACK_CAMERA, preview, vc)
            videoCapture = vc
            return Mode(range?.upper ?: 30, slowMotion = false)
        }
        return try {
            attempt(fixed)
        } catch (e: Exception) {
            Log.w(TAG, "bind at $fixed fps failed; the camera's default", e)
            attempt(null)
        }
    }

    private companion object {
        const val TAG = "PyroTestCamera"
        const val MOVIES_DIR = "Movies/TinkerRocket"

        /**
         * A finished clip: saved unless CameraX lost it.  A clip cut short
         * with the file kept (the camera taken away, storage or size limits)
         * still counts as saved: what was recorded is in Movies.
         */
        fun endOf(e: VideoRecordEvent.Finalize, name: String): RecordingEnd {
            if (!e.hasError()) return RecordingEnd.Saved(name)
            val kept = e.outputResults.outputUri != Uri.EMPTY && e.error in KEEPS_FILE
            if (kept) return RecordingEnd.Saved(name)
            return RecordingEnd.Failed(e.cause?.message ?: "camera error ${e.error}")
        }

        val KEEPS_FILE = setOf(
            VideoRecordEvent.Finalize.ERROR_SOURCE_INACTIVE,
            VideoRecordEvent.Finalize.ERROR_INSUFFICIENT_STORAGE,
            VideoRecordEvent.Finalize.ERROR_FILE_SIZE_LIMIT_REACHED,
            VideoRecordEvent.Finalize.ERROR_DURATION_LIMIT_REACHED,
        )
    }
}

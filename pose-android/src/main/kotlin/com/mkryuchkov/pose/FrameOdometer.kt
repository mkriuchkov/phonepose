package com.mkryuchkov.pose

import android.hardware.camera2.CameraCharacteristics
import android.media.Image
import android.os.Handler
import android.os.HandlerThread
import android.os.Looper
import android.os.SystemClock
import android.util.Log
import java.util.concurrent.atomic.AtomicBoolean

/**
 * Runs [FloorOdometry] on the camera's grey frames and hands what it measures to [tracker].
 *
 * Frames come in on the camera thread and are only copied there; the work is done on a thread of
 * its own, and a frame that arrives while the last is still being worked on is dropped rather
 * than queued — the next one measures across the gap just as well, and a queue would only add
 * lag. Each move is posted to the main thread, where [PoseTracker] keeps the camera's position.
 *
 * Each frame is matched to the phone's orientation at the moment it was exposed, not when it
 * arrived. Many cameras, the Tank 3's among them, stamp frames on the monotonic clock, which stops
 * while the phone sleeps, while the sensors use elapsedRealtime, which does not — the two were a
 * day apart on the Tank 3 — so the offset between them is read afresh for every frame.
 *
 * Give it the frames of a YUV_420_888 stream from the camera it should measure with — 640×480 is
 * plenty, at 30 fps — and the characteristics of that camera, from which [CameraIntrinsics] works
 * out the optics. Only the Y plane is read.
 */
class FrameOdometer(
    private val tracker: PoseTracker,
    /** The camera's characteristics, once it is open; null until then, and frames are skipped. */
    private val characteristics: () -> CameraCharacteristics?,
) {

    private val main = Handler(Looper.getMainLooper())
    private var thread: HandlerThread? = null
    private var handler: Handler? = null
    private var odometry: FloorOdometry? = null
    private var monotonic = true

    private val busy = AtomicBoolean(false)
    private var frame = ByteArray(0)
    private var frameAt = 0L
    private var lastAt = 0L
    private val rotation = FloatArray(9)

    // How it is keeping up, logged every [REPORT_FRAMES] frames worked on.
    private var reportMs = 0f
    private var reportOk = 0
    private var reportHeld = 0
    private var reportFrames = 0
    private var reportArrived = 0
    private val reportWhy = IntArray(FloorOdometry.Why.entries.size)

    fun start() {
        if (thread != null) return
        thread = HandlerThread("odometry").also { it.start() }
        handler = Handler(thread!!.looper)
        // Set up afresh on the first frame, with the calibration as it is now.
        odometry = null
        lastAt = 0L
    }

    fun stop() {
        thread?.quitSafely()
        thread = null
        handler = null
        busy.set(false)
    }

    /** From the camera thread. The image is closed as soon as this returns, so it is copied now. */
    fun onFrame(image: Image, arrivedAt: Long) {
        val work = handler ?: return
        reportArrived++
        if (!busy.compareAndSet(false, true)) return
        val w = image.width
        val h = image.height
        if (frame.size != w * h) frame = ByteArray(w * h)
        val plane = image.planes[0]
        val buffer = plane.buffer
        for (y in 0 until h) {
            buffer.position(y * plane.rowStride)
            buffer.get(frame, y * w, w)
        }
        frameAt = exposedAt(image.timestamp, arrivedAt)
        if (odometry == null && !configure(w, h)) {
            busy.set(false)
            return
        }
        work.post(::process)
    }

    private fun process() {
        try {
            val odometry = odometry ?: return
            val at = frameAt
            if (!tracker.history.matrixAt(at, rotation)) return
            val seconds = if (lastAt == 0L) FRAME_S else (at - lastAt) / 1e9f
            lastAt = at
            val began = SystemClock.elapsedRealtimeNanos()
            val step = odometry.next(frame, rotation, seconds, tracker.stillness.still, tracker.stillness.bounce)
            val took = (SystemClock.elapsedRealtimeNanos() - began) / 1e6f
            if (step.ok) main.post { tracker.move(step.dx, step.dy, step.points, step.floor, step.hits, step.drops) }
            if (VERBOSE) Log.d(TAG, "vo ok=${step.ok} pts=${step.points} d=${step.dx},${step.dy} ${took}ms")
            report(step, took)
        } finally {
            busy.set(false)
        }
    }

    private fun report(step: FloorOdometry.Step, took: Float) {
        reportFrames++
        reportMs += took
        if (step.ok) reportOk++
        if (step.why == FloorOdometry.Why.HELD) reportHeld++
        reportWhy[step.why.ordinal]++
        if (reportFrames < REPORT_FRAMES) return
        Log.i(TAG, String.format(
            java.util.Locale.US, "floor odometry: %.1f ms/frame, worked %d of %d frames, floor %d%% (held %d%%)",
            reportMs / reportFrames, reportFrames, reportArrived,
            reportOk * 100 / reportFrames, reportHeld * 100 / reportFrames,
        ) + FloorOdometry.Why.entries.filter { reportWhy[it.ordinal] > 0 }
            .joinToString(", ", " · ") { "${it.name.lowercase()} ${reportWhy[it.ordinal]}" } +
            brightness())
        reportWhy.fill(0)
        reportFrames = 0
        reportMs = 0f
        reportOk = 0
        reportHeld = 0
        reportArrived = 0
    }

    /** The last frame's mean brightness and contrast, for telling a blank stream from a bare floor. */
    private fun brightness(): String {
        var sum = 0L
        var squares = 0L
        var n = 0
        for (i in frame.indices step BRIGHTNESS_STRIDE) {
            val v = frame[i].toInt() and 0xFF
            sum += v
            squares += v * v
            n++
        }
        if (n == 0) return ""
        val mean = sum.toDouble() / n
        val sd = kotlin.math.sqrt((squares.toDouble() / n - mean * mean).coerceAtLeast(0.0))
        // The camera looks along the device's -z; how far below the horizon that points.
        val down = Math.toDegrees(kotlin.math.asin(rotation[8].toDouble().coerceIn(-1.0, 1.0)))
        return String.format(java.util.Locale.US, " · luma %.0f±%.0f · looking %.0f° down", mean, sd, down)
    }

    /**
     * When the middle of the frame was exposed, on the sensors' clock. The camera stamps the start
     * of exposure; [Calibration.frameDelayNs] covers half the exposure and half the rolling-shutter skew,
     * as measured by lining frames up with the gyro on recorded walks.
     */
    private fun exposedAt(stamp: Long, arrivedAt: Long): Long {
        val elapsed = if (monotonic) stamp + SystemClock.elapsedRealtimeNanos() - System.nanoTime() else stamp
        val at = elapsed + tracker.calibration.frameDelayNs
        // Neither clock where it was expected: fall back on when the frame arrived.
        return if (at > arrivedAt || arrivedAt - at > MAX_LAG_NS) arrivedAt - TYPICAL_LAG_NS else at
    }

    private fun configure(w: Int, h: Int): Boolean {
        val camera = CameraIntrinsics.of(characteristics() ?: return false, w, tracker.calibration) ?: return false
        monotonic = !camera.realtimeClock
        val height = tracker.calibration.cameraHeight
        odometry = FloorOdometry(w, h, camera.focal, camera.sensorOrientation, height)
        Log.i(TAG, "floor odometry: ${w}x$h f=${camera.focal}px (${camera.focalFrom}) " +
            "orientation=${camera.sensorOrientation} monotonic=$monotonic height=${height}m")
        return true
    }

    private companion object {
        const val TAG = "Pose"
        const val VERBOSE = false
        const val FRAME_S = 1f / 30f
        const val BRIGHTNESS_STRIDE = 97
        const val MAX_LAG_NS = 500_000_000L
        const val TYPICAL_LAG_NS = 40_000_000L
        const val REPORT_FRAMES = 90
    }
}
